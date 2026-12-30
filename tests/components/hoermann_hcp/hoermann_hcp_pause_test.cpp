#include <gtest/gtest.h>

#include "esphome/components/hoermann_hcp/hoermann_hcp.h"
#include "esphome/core/application.h"

#include "common.h"

namespace esphome::hoermann_hcp::testing {

namespace {

// Fires whatever the component scheduled within ms, the way the main loop would.
void run_timers_after(uint32_t ms) {
  delay(ms);
  App.scheduler.call(millis());
}

// A door whose bus pass stands in for the controller's next poll, so the shutdown wait ends on the acknowledgement
// instead of on the clock.
class PumpingHoermannHcp : public TestableHoermannHcp {
 public:
  size_t passes{0};
  bool answers_poll{false};
  // Once the pause is acknowledged the controller falls calm and stops polling, as on the wire; set this to
  // model the run-B pattern, where it keeps polling instead.
  bool keeps_polling_after_ack{false};

 protected:
  void service_bus_() override {
    this->passes++;
    if (this->answers_poll && (!this->pause_confirmed_ || this->keeps_polling_after_ack))
      this->on_write_registers(COMMAND_REG, pause_ack(0x01, this->get_address()));
  }
};

// A scripted bus controller for fault injection. It polls on a cadence, judges every status answer by its
// latency against the drive's acceptance deadline (a late answer is rejected with a byte-identical re-poll of
// the same counter, as the wire shows), acknowledges a pause announcement with a 0x04/0x19 transfer naming this
// address, and then either falls calm (no more polls) or keeps polling (the run-B pattern). All timing runs on
// the test clock inside service_bus_(), which the wait loops pump; a test simulates a main-loop block by
// advancing the clock without pumping.
class ScriptedDriveHoermannHcp : public TestableHoermannHcp {
 public:
  uint32_t poll_cadence_ms{70};
  uint32_t retry_delay_ms{5};
  uint32_t ack_delay_ms{10};
  // The drive's answer acceptance deadline, after the wire bracket (~12-16 ms from poll end); left some headroom
  // over the bracket because the test clock also advances with real time between bus passes.
  uint32_t answer_deadline_ms{20};
  bool calm_after_ack{true};
  uint32_t passes{0};
  uint32_t polls_serviced{0};
  uint32_t acks_sent{0};
  uint32_t rejections{0};
  uint32_t unanswered{0};
  uint32_t first_pause_answer_latency_ms{0};

  // Schedule the next poll this many ms from now.
  void arm_poll_in(uint32_t ms) {
    this->next_poll_at_ = millis() + ms;
    this->polling_ = true;
  }

  // One bus pass, as the main loop would make it.
  void pump() { this->service_bus_(); }

 protected:
  void service_bus_() override {
    this->passes++;
    const uint32_t now = millis();
    if (!this->polling_ || now < this->next_poll_at_)
      return;
    // Polls that came due while nobody serviced the bus (a simulated main-loop block) went unanswered.
    if (now > this->next_poll_at_ + this->poll_cadence_ms)
      this->unanswered += (now - this->next_poll_at_) / this->poll_cadence_ms;
    const uint32_t latency = now - this->next_poll_at_;
    this->polls_serviced++;
    if (this->ack_poll_pending_) {
      this->ack_poll_pending_ = false;
      this->acks_sent++;
      this->on_write_registers(COMMAND_REG, pause_ack(this->counter_, this->get_address()));
      RegisterValues answer;
      this->on_read_holding_registers(STATE_REG, 2, answer);
      // Acknowledged: either fall calm or keep polling the released address (the run-B pattern).
      if (this->calm_after_ack) {
        this->polling_ = false;
      } else {
        this->next_poll_at_ = now + this->poll_cadence_ms;
        this->ack_poll_pending_ = true;
      }
      return;
    }
    // A status poll: the write half carries the counter and the status command, the read half the answer.
    this->on_write_registers(COMMAND_REG,
                             make_registers({static_cast<uint16_t>((this->counter_ << 8) | 0x03), 0x0000}));
    RegisterValues answer;
    this->on_read_holding_registers(STATE_REG, 8, answer);
    const bool pause_answer = answer.size() > 1 && (answer[1] & 0x00FF) == 0x29;
    if (!pause_answer) {
      this->counter_++;
      this->next_poll_at_ = now + this->poll_cadence_ms;
      return;
    }
    if (!this->seen_pause_answer_) {
      this->seen_pause_answer_ = true;
      this->first_pause_answer_latency_ms = latency;
    }
    if (latency > this->answer_deadline_ms) {
      // Rejected: re-poll with the same counter, byte-identical, as the wire shows.
      this->rejections++;
      this->next_poll_at_ = now + this->retry_delay_ms;
    } else {
      // Accepted: the counter advances and the drive acknowledges the pause.
      this->counter_++;
      this->next_poll_at_ = now + this->ack_delay_ms;
      this->ack_poll_pending_ = true;
    }
  }

  uint32_t next_poll_at_{0};
  bool polling_{false};
  bool ack_poll_pending_{false};
  bool seen_pause_answer_{false};
  uint8_t counter_{1};
};

}  // namespace

// The pause answer stands in for the state and names this accessory's address, so the controller stops counting a
// silence it has been told about as a fault.
TEST(HoermannHcpPause, AnnounceAnswersTheStatusPollWithThePauseCode) {
  TestableHoermannHcp door;
  door.set_address(0x2A);
  connect_controller(door);
  ASSERT_TRUE(door.announce_pause());

  const RegisterValues response = status_answer(door);
  ASSERT_EQ(response.size(), 8u);
  EXPECT_EQ(response[1] & 0x00FF, 0x29);  // the pause code stands where 0x01 (normal) would be
  EXPECT_EQ(response[2], 0x2A);           // the address it applies to
}

// Nobody has been heard from, so there is nothing to announce and a restart must not wait for one.
TEST(HoermannHcpPause, AnnounceWithoutTrafficDoesNothing) {
  TestableHoermannHcp door;
  door.set_address(0x2A);

  EXPECT_FALSE(door.announce_pause());
  EXPECT_FALSE(door.pausing_);
}

// The controller's transfer naming this address is the confirmation, and it is acknowledged with its own counter.
TEST(HoermannHcpPause, AckNamingThisAddressConfirmsAndIsAnswered) {
  TestableHoermannHcp door;
  door.set_address(0x2A);
  connect_controller(door);
  ASSERT_TRUE(door.announce_pause());

  door.on_write_registers(COMMAND_REG, pause_ack(0x17, 0x2A));
  RegisterValues answer;
  door.on_read_holding_registers(STATE_REG, 8, answer);
  ASSERT_GE(answer.size(), 2u);
  EXPECT_EQ(answer[0] >> 8, 0x17);      // the counter echoed
  EXPECT_EQ(answer[1] & 0x00FF, 0xFD);  // acknowledged
  EXPECT_TRUE(door.pause_confirmed_);
}

// A transfer naming some other accessory is answered, but it does not stand in for the confirmation.
TEST(HoermannHcpPause, AckNamingAnotherAddressDoesNotConfirm) {
  TestableHoermannHcp door;
  door.set_address(0x2A);
  connect_controller(door);
  ASSERT_TRUE(door.announce_pause());

  door.on_write_registers(COMMAND_REG, pause_ack(0x18, 0x0A));
  RegisterValues answer;
  door.on_read_holding_registers(STATE_REG, 8, answer);
  ASSERT_GE(answer.size(), 2u);
  EXPECT_EQ(answer[1] & 0x00FF, 0xFD);  // still answered, or the controller would keep asking
  EXPECT_FALSE(door.pause_confirmed_);
}

// A transfer that is not the acknowledgement is refused while the pause stands, rather than left unanswered.
TEST(HoermannHcpPause, AnotherTransferWhilePausingIsRefused) {
  TestableHoermannHcp door;
  door.set_address(0x2A);
  connect_controller(door);
  ASSERT_TRUE(door.announce_pause());

  // The transfer the controller sends at boot, arriving while the pause is out.
  door.on_write_registers(COMMAND_REG, make_registers({0x1704, 0x0000}));
  RegisterValues answer;
  door.on_read_holding_registers(STATE_REG, 8, answer);
  ASSERT_GE(answer.size(), 2u);
  EXPECT_EQ(answer[0] >> 8, 0x17);      // the counter echoed
  EXPECT_EQ(answer[1] & 0x00FF, 0xFE);  // refused
  EXPECT_FALSE(door.pause_confirmed_);
}

// While the pause stands no command is taken: one taken now could only be presented after the restart.
TEST(HoermannHcpPause, CommandsAreRefusedWhilePaused) {
  TestableHoermannHcp door;
  door.set_address(0x2A);
  connect_controller(door);
  ASSERT_TRUE(door.announce_pause());

  EXPECT_FALSE(door.open_door());
  EXPECT_FALSE(door.stop_door());
  // Nothing was armed, so the answered poll still carries the pause rather than a command.
  const RegisterValues response = status_answer(door);
  ASSERT_EQ(response.size(), 8u);
  EXPECT_EQ(response[1] & 0x00FF, 0x29);
  EXPECT_EQ(response[2], 0x2A);
}

// A restart that never comes must not leave the accessory mute for good, so the pause lapses on its own.
TEST(HoermannHcpPause, ThePauseLapsesSoTheAccessoryDoesNotStayMute) {
  TestableHoermannHcp door;
  door.set_address(0x2A);
  door.pause_hold_ms_ = 20;
  connect_controller(door);
  ASSERT_TRUE(door.announce_pause());
  EXPECT_EQ(status_answer(door)[1] & 0x00FF, 0x29);

  run_timers_after(30);

  EXPECT_FALSE(door.pausing_);
  EXPECT_EQ(status_answer(door)[1] & 0x00FF, 0x01);  // answering normally again
}

// A second announcement would only restart the hold, so it is refused.
TEST(HoermannHcpPause, AnnouncingTwiceKeepsTheFirstPause) {
  TestableHoermannHcp door;
  door.set_address(0x2A);
  connect_controller(door);

  ASSERT_TRUE(door.announce_pause());
  EXPECT_FALSE(door.announce_pause());
}

// The answer that announces the pause would only go out on the next poll, and the main loop stops at shutdown, so
// the restart drives the bus itself until the controller takes it.
TEST(HoermannHcpPause, ShutdownDrivesTheBusUntilTheControllerTakesThePause) {
  PumpingHoermannHcp door;
  door.set_address(0x2A);
  door.answers_poll = true;
  connect_controller(door);
  // Long enough that a wait which did not end on the acknowledgement would stall the test.
  door.pause_wait_ms_ = 5000;

  door.on_shutdown();

  EXPECT_TRUE(door.pause_confirmed_);
  EXPECT_EQ(door.passes, 1u);
}

// A restart must not spend the grace window on nobody: without recent traffic there is nothing to announce.
TEST(HoermannHcpPause, ShutdownWithoutAControllerReturnsAtOnce) {
  PumpingHoermannHcp door;
  door.set_address(0x2A);
  door.pause_wait_ms_ = 5000;

  const uint32_t started = millis();
  door.on_shutdown();

  EXPECT_FALSE(door.pausing_);
  EXPECT_EQ(door.passes, 0u);
  EXPECT_LT(millis() - started, 1000u);
}

// A controller that never acknowledges must not hold the restart forever.
TEST(HoermannHcpPause, ShutdownGivesUpAfterTheGraceWindow) {
  PumpingHoermannHcp door;
  door.set_address(0x2A);
  door.answers_poll = false;
  connect_controller(door);
  door.pause_wait_ms_ = 30;

  door.on_shutdown();

  EXPECT_TRUE(door.pausing_);
  EXPECT_FALSE(door.pause_confirmed_);
  EXPECT_GE(door.passes, 1u);
}

// A pause already taken before the shutdown, as an update leaves it, costs the restart no time.
TEST(HoermannHcpPause, ShutdownDoesNotWaitAgainAfterThePauseWasTaken) {
  PumpingHoermannHcp door;
  door.set_address(0x2A);
  connect_controller(door);
  door.pause_wait_ms_ = 5000;
  ASSERT_TRUE(door.announce_pause());
  door.pause_confirmed_ = true;

  const uint32_t started = millis();
  door.on_shutdown();

  EXPECT_EQ(door.passes, 0u);
  EXPECT_LT(millis() - started, 1000u);
}

// A prepare whose drive acknowledges but keeps polling (the run-B pattern) must refuse: blocking the main loop
// then would cost answers. Every answer during the prepare itself was on time, and the failed prepare clears the
// pause again instead of muting the accessory until the lapse timer.
TEST(HoermannHcpPause, PrepareRefusesWhenTheDriveKeepsPolling) {
  ScriptedDriveHoermannHcp door;
  door.set_address(0x2A);
  door.calm_after_ack = false;
  connect_controller(door);
  door.pause_calm_ms_ = 200;
  door.pause_wait_ms_ = 500;
  door.arm_poll_in(10);

  EXPECT_FALSE(door.prepare_ota());

  EXPECT_GE(door.acks_sent, 1u);        // the drive acknowledged (and kept re-asking, the run-B pattern)
  EXPECT_FALSE(door.pause_confirmed_);  // ... but the failed prepare cleared the pause again
  EXPECT_FALSE(door.calm_verified_);    // and the drive never fell quiet
  EXPECT_FALSE(door.pausing_);
  EXPECT_EQ(door.rejections, 0u);                    // every answer during the prepare was on time
  EXPECT_EQ(status_answer(door)[1] & 0x00FF, 0x01);  // normal answering resumed
}

// The evidence buffer records the pause/OTA sequence, survives the update reboot, and is dumped and reset at the
// next boot, which counts the boots that found a preserved buffer.
TEST(HoermannHcpPause, EvidenceBufferRecordsAndResetsAcrossTheReboot) {
  TestableHoermannHcp door;
  door.set_address(0x2A);
  door.evidence_() = OtaEvidence{};  // a power-cut-clear buffer
  connect_controller(door);
  ASSERT_TRUE(door.announce_pause());
  door.on_write_registers(COMMAND_REG, pause_ack(0x17, 0x2A));
  EXPECT_TRUE(door.pause_confirmed_);

  EXPECT_EQ(door.evidence_().magic, OtaEvidence::MAGIC);
  EXPECT_EQ(door.evidence_().boot_count, 1u);
  EXPECT_GE(door.evidence_().count, 2u);  // announced + acknowledged

  // The update reboot preserves the buffer; the next boot dumps it and starts a fresh one.
  door.dump_and_reset_evidence_();
  EXPECT_EQ(door.evidence_().magic, OtaEvidence::MAGIC);
  EXPECT_EQ(door.evidence_().boot_count, 2u);
  EXPECT_EQ(door.evidence_().count, 0u);
}

// The evidence ring caps at its capacity, and the poll gaps while a pause stands feed the block evidence.
TEST(HoermannHcpPause, EvidenceRingWrapsAndKeepsTheLongestPollGap) {
  TestableHoermannHcp door;
  door.set_address(0x2A);
  door.evidence_() = OtaEvidence{};
  connect_controller(door);
  ASSERT_TRUE(door.announce_pause());
  for (uint8_t i = 0; i < OtaEvidence::CAPACITY + 5; i++)
    door.evidence_event_(EvidenceCode::EVIDENCE_CODE_PAUSE_ANSWER, i);
  EXPECT_EQ(door.evidence_().count, OtaEvidence::CAPACITY);

  delay(30);
  door.on_write_registers(COMMAND_REG, make_registers({0x0300, 0x0000}));
  delay(80);
  door.on_write_registers(COMMAND_REG, make_registers({0x0300, 0x0000}));
  // The 80 ms delay shows up as the longest gap; the test clock also advances with real time, so check a
  // range rather than an exact value.
  EXPECT_GE(door.evidence_().max_poll_gap_ms, 80u);
  EXPECT_LT(door.evidence_().max_poll_gap_ms, 500u);
}

// The dump of the previous boot's evidence is deferred to the first loop() with a connected API client:
// setup-time log lines predate the client's reconnect after an OTA reboot and never reach it. Until the dump
// runs, the buffer keeps the previous boot's sequence and new events are not recorded.
TEST(HoermannHcpPause, EvidenceDumpWaitsForAConnectedClient) {
  TestableHoermannHcp door;
  door.set_address(0x2A);
  door.evidence_() = OtaEvidence{};
  connect_controller(door);
  ASSERT_TRUE(door.announce_pause());  // records an event, so the next boot finds a preserved buffer

  // The next boot defers the dump to an API client.
  door.prepare_evidence_dump_(true);
  const uint8_t count_before = door.evidence_().count;
  ASSERT_GE(count_before, 1u);
  door.evidence_event_(EvidenceCode::EVIDENCE_CODE_PAUSE_CLEARED, 0);
  EXPECT_EQ(door.evidence_().count, count_before);  // recording is paused while the dump is pending

  // No client yet: nothing is dumped or reset.
  door.service_evidence_dump_(millis(), false);
  EXPECT_EQ(door.evidence_().count, count_before);

  // A connected client triggers the dump: the buffer is reset for the new boot and recording resumes.
  door.service_evidence_dump_(millis(), true);
  EXPECT_EQ(door.evidence_().count, 0u);
  EXPECT_EQ(door.evidence_().boot_count, 2u);
  door.evidence_event_(EvidenceCode::EVIDENCE_CODE_PAUSE_CLEARED, 0);
  EXPECT_EQ(door.evidence_().count, 1u);
}

// With no client ever connecting, the fallback timeout bounds the wait: the dump runs anyway so the buffer is
// reset and recording resumes.
TEST(HoermannHcpPause, EvidenceDumpFallbackFiresWithoutAnyClient) {
  TestableHoermannHcp door;
  door.set_address(0x2A);
  door.evidence_() = OtaEvidence{};
  connect_controller(door);
  ASSERT_TRUE(door.announce_pause());
  door.prepare_evidence_dump_(true);
  const uint8_t count_before = door.evidence_().count;
  ASSERT_GE(count_before, 1u);

  door.service_evidence_dump_(millis() + 60000, false);  // before the fallback: no dump
  EXPECT_EQ(door.evidence_().count, count_before);
  door.service_evidence_dump_(millis() + 120000, false);  // at the fallback: dump and reset
  EXPECT_EQ(door.evidence_().count, 0u);
}

#ifdef USE_OTA_STATE_LISTENER
// The OTA upload blocks the main loop for the whole transfer, so the pause must be announced and acknowledged
// synchronously at OTA_STARTED — not lazily on a poll the blocked loop would never service. The acknowledgement
// alone is not enough: the update may block only once the drive is verifiably calm, so the wait keeps pumping
// until the quiet window has passed.
TEST(HoermannHcpPause, OtaBeginDrivesTheBusUntilTheControllerTakesThePause) {
  PumpingHoermannHcp door;
  door.set_address(0x2A);
  door.answers_poll = true;
  connect_controller(door);
  door.pause_wait_ms_ = 5000;
  door.pause_calm_ms_ = 5;

  door.on_ota_global_state(ota::OTA_STARTED, 0.0f, 0, nullptr);

  EXPECT_TRUE(door.pausing_);
  EXPECT_TRUE(door.pause_confirmed_);
  EXPECT_TRUE(door.calm_verified_);
  // One pass for the acknowledgement, then at most one per ms of the quiet window: the test clock also advances
  // with real time, so the window can elapse in fewer passes, never more.
  EXPECT_GE(door.passes, 1u);
  EXPECT_LE(door.passes, 1u + door.pause_calm_ms_);
}

// Nobody has been heard from, so there is nothing to announce and the update must not wait for one.
TEST(HoermannHcpPause, OtaBeginWithoutAControllerReturnsAtOnce) {
  PumpingHoermannHcp door;
  door.set_address(0x2A);
  door.pause_wait_ms_ = 5000;

  const uint32_t started = millis();
  door.on_ota_global_state(ota::OTA_STARTED, 0.0f, 0, nullptr);

  EXPECT_FALSE(door.pausing_);
  EXPECT_EQ(door.passes, 0u);
  EXPECT_LT(millis() - started, 1000u);
}

// A controller that never acknowledges must not hold the update forever.
TEST(HoermannHcpPause, OtaBeginGivesUpAfterTheGraceWindow) {
  PumpingHoermannHcp door;
  door.set_address(0x2A);
  door.answers_poll = false;
  connect_controller(door);
  door.pause_wait_ms_ = 30;

  door.on_ota_global_state(ota::OTA_STARTED, 0.0f, 0, nullptr);

  EXPECT_TRUE(door.pausing_);
  EXPECT_FALSE(door.pause_confirmed_);
  EXPECT_GE(door.passes, 1u);
}

// A pause already taken and calm (an update prepared earlier, started inside the calm window) costs the OTA-begin
// path no wait at all: the quiet check sees the drive has been silent since long before.
TEST(HoermannHcpPause, OtaBeginDoesNotWaitAgainAfterThePauseWasTaken) {
  PumpingHoermannHcp door;
  door.set_address(0x2A);
  connect_controller(door);
  door.pause_wait_ms_ = 5000;
  door.pause_calm_ms_ = 5;
  ASSERT_TRUE(door.announce_pause());
  door.pause_confirmed_ = true;
  door.calm_verified_ = true;
  delay(10);  // the drive has been quiet past the quiet window since the pause was taken

  const uint32_t started = millis();
  door.on_ota_global_state(ota::OTA_STARTED, 0.0f, 0, nullptr);

  EXPECT_EQ(door.passes, 0u);
  EXPECT_LT(millis() - started, 1000u);
  EXPECT_TRUE(door.calm_verified_);
}

// The YAML on_begin action fires the same OTA_STARTED state and calls announce_pause() first. The state
// listener must still run the wait even when announce_pause() returns false because the pause already stands,
// and then verify the calm cycle before the upload blocks.
TEST(HoermannHcpPause, OtaBeginWaitsWhenYamlActionAlreadyAnnounced) {
  PumpingHoermannHcp door;
  door.set_address(0x2A);
  door.answers_poll = true;
  connect_controller(door);
  door.pause_wait_ms_ = 5000;
  door.pause_calm_ms_ = 5;
  // The YAML on_begin action fired first: the pause stands but is not yet acknowledged.
  ASSERT_TRUE(door.announce_pause());
  EXPECT_FALSE(door.pause_confirmed_);

  door.on_ota_global_state(ota::OTA_STARTED, 0.0f, 0, nullptr);

  EXPECT_TRUE(door.pause_confirmed_);
  EXPECT_TRUE(door.calm_verified_);
  EXPECT_GE(door.passes, 1u);
  EXPECT_LE(door.passes, 1u + door.pause_calm_ms_);
}

// An upload that does not go ahead must not leave the accessory mute: the abort clears the pause.
TEST(HoermannHcpPause, OtaAbortClearsThePause) {
  PumpingHoermannHcp door;
  door.set_address(0x2A);
  connect_controller(door);
  ASSERT_TRUE(door.announce_pause());
  EXPECT_TRUE(door.pausing_);

  door.on_ota_global_state(ota::OTA_ABORT, 0.0f, 0, nullptr);

  EXPECT_FALSE(door.pausing_);
  EXPECT_FALSE(door.pause_confirmed_);
  // Normal answering resumes: the status poll carries the ordinary code again.
  EXPECT_EQ(status_answer(door)[1] & 0x00FF, 0x01);
}

// Same for an upload that fails partway through.
TEST(HoermannHcpPause, OtaErrorClearsThePause) {
  PumpingHoermannHcp door;
  door.set_address(0x2A);
  connect_controller(door);
  ASSERT_TRUE(door.announce_pause());
  EXPECT_TRUE(door.pausing_);

  door.on_ota_global_state(ota::OTA_ERROR, 0.0f, 1, nullptr);

  EXPECT_FALSE(door.pausing_);
  EXPECT_EQ(status_answer(door)[1] & 0x00FF, 0x01);
}

// The wait budget is set once at announce time and shared by every wait path. When the OTA-begin wait
// times out, the shutdown after the upload does not spend a second full window — the deadline has long
// passed while the main loop was blocked.
TEST(HoermannHcpPause, ShutdownDoesNotWaitAgainAfterOtaBeginTimedOut) {
  PumpingHoermannHcp door;
  door.set_address(0x2A);
  door.answers_poll = false;  // the controller never acknowledges
  connect_controller(door);
  door.pause_wait_ms_ = 30;

  // OTA begin: the wait runs the full budget and times out.
  door.on_ota_global_state(ota::OTA_STARTED, 0.0f, 0, nullptr);
  EXPECT_TRUE(door.pausing_);
  EXPECT_FALSE(door.pause_confirmed_);
  const size_t passes_after_ota = door.passes;
  EXPECT_GE(passes_after_ota, 1u);

  // The upload blocks the main loop well past the deadline.
  delay(100);

  // Reboot: the shutdown wait sees the shared deadline has passed and returns at once.
  const uint32_t started = millis();
  door.on_safe_shutdown();
  EXPECT_EQ(door.passes, passes_after_ota);  // no additional bus pumping
  EXPECT_LT(millis() - started, 30u);        // no second wait window
}

// Fault injection, prepared path: the pause is announced while the main loop still runs, so the first pause
// answer goes out on time, the drive accepts it first try and falls calm. The update's blocks — the pre-block
// before OTA_STARTED and the whole upload — then cost no answer at all.
TEST(HoermannHcpPause, PrepareBeforeAnyBlockKeepsEveryAnswerOnTime) {
  ScriptedDriveHoermannHcp door;
  door.set_address(0x2A);
  connect_controller(door);
  door.pause_calm_ms_ = 200;
  door.pause_wait_ms_ = 5000;
  door.arm_poll_in(10);

  ASSERT_TRUE(door.prepare_ota());

  EXPECT_TRUE(door.pause_confirmed_);
  EXPECT_TRUE(door.calm_verified_);
  EXPECT_EQ(door.rejections, 0u);  // first-try acceptance
  EXPECT_LE(door.first_pause_answer_latency_ms, door.answer_deadline_ms);

  // The update session: the pre-block before OTA_STARTED, then the listener, then the whole upload block.
  delay(40);
  door.on_ota_global_state(ota::OTA_STARTED, 0.0f, 0, nullptr);
  delay(20000);
  door.pump();

  EXPECT_EQ(door.rejections, 0u);
  EXPECT_EQ(door.unanswered, 0u);  // the drive is calm: no poll ever came due during the blocks
  EXPECT_TRUE(door.calm_verified_);
}

// Fault injection, unprepared path: a pre-OTA_STARTED block longer than the drive's deadline makes the first
// pause answer late, so the drive rejects it (byte-identical re-poll). The handshake completes on the retry, but
// the drive keeps polling — the calm check detects this instead of assuming calm from the acknowledgement.
TEST(HoermannHcpPause, PreBlockLongerThanTheDeadlineIsRejectedAndDetected) {
  ScriptedDriveHoermannHcp door;
  door.set_address(0x2A);
  door.calm_after_ack = false;  // the run-B pattern: acknowledged but still polling
  connect_controller(door);
  door.pause_calm_ms_ = 200;
  door.pause_wait_ms_ = 500;
  door.arm_poll_in(10);
  delay(40);  // the pre-OTA_STARTED main-loop block: no bus service, the poll waits

  door.on_ota_global_state(ota::OTA_STARTED, 0.0f, 0, nullptr);

  EXPECT_GT(door.first_pause_answer_latency_ms, door.answer_deadline_ms);  // the block made it late
  EXPECT_EQ(door.rejections, 1u);      // exactly one late answer; the retry and all wait-pass answers were on time
  EXPECT_TRUE(door.pause_confirmed_);  // the handshake completed on the retry
  EXPECT_FALSE(door.calm_verified_);   // ... but the drive never fell calm, and the check says so

  // What the detection cannot prevent without a prepare: the upload block now costs the still-polling drive
  // its answers.
  delay(20000);
  door.pump();
  EXPECT_GT(door.unanswered, 0u);
}

// An update started inside the calm window a prepare opened costs no wait: the quiet check verifies calm from
// the silence that has already elapsed, without pumping the bus again.
TEST(HoermannHcpPause, UpdateStartedInsideTheCalmWindowCostsNoWait) {
  ScriptedDriveHoermannHcp door;
  door.set_address(0x2A);
  connect_controller(door);
  door.pause_calm_ms_ = 200;
  door.pause_wait_ms_ = 5000;
  door.arm_poll_in(10);
  ASSERT_TRUE(door.prepare_ota());
  EXPECT_TRUE(door.calm_verified_);
  const uint32_t passes_after_prepare = door.passes;

  delay(40);  // the pre-OTA_STARTED block; the drive is calm, nothing comes due
  door.on_ota_global_state(ota::OTA_STARTED, 0.0f, 0, nullptr);

  EXPECT_EQ(door.passes, passes_after_prepare);
  EXPECT_TRUE(door.calm_verified_);
}
#endif

}  // namespace esphome::hoermann_hcp::testing
