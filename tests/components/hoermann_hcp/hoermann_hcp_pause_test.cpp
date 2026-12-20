#include <gtest/gtest.h>

#include "esphome/components/hoermann_hcp/hoermann_hcp.h"
#include "esphome/core/application.h"

#include "common.h"

namespace esphome::hoermann_hcp::testing {

namespace {

// The controller's answer to a pause announcement: a payload transfer whose sub code and payload name the address
// the pause applies to. Real counters carry no half marker, which bit 0x80 would add.
RegisterValues pause_ack(uint8_t counter, uint8_t address, uint8_t sub_code = 0x19) {
  return make_registers({static_cast<uint16_t>((counter << 8) | TRANSFER_COMMAND),
                         static_cast<uint16_t>((sub_code << 8) | (address >> 8)),
                         static_cast<uint16_t>((address & 0x00FF) << 8)});
}

// A door whose bus pass stands in for the controller's next poll, so the shutdown wait ends on the acknowledgement
// instead of on the clock.
class PumpingHoermannHcp : public TestableHoermannHcp {
 public:
  size_t passes{0};
  bool answers_poll{false};

 protected:
  void service_bus_() override {
    this->passes++;
    if (this->answers_poll)
      this->on_write_registers(COMMAND_REG, pause_ack(0x01, this->get_address()));
  }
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
  connect_controller(door);
  ASSERT_TRUE(door.announce_pause());
  EXPECT_EQ(status_answer(door)[1] & 0x00FF, 0x29);

  // The hold is measured on the loop clock, so move that clock rather than sleeping on the wall one.
  {
    LoopBlockingGuard just_before(nullptr, nullptr, door.pause_started_at_ + door.pause_hold_ms_ - 1);
    door.loop();
  }
  EXPECT_TRUE(door.pausing_);
  {
    LoopBlockingGuard past_the_hold(nullptr, nullptr, door.pause_started_at_ + door.pause_hold_ms_ + 1);
    door.loop();
  }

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

}  // namespace esphome::hoermann_hcp::testing
