#pragma once

#include <utility>

#include "esphome/components/modbus/modbus.h"
#include "esphome/core/component.h"
#include "esphome/core/defines.h"
#include "esphome/core/helpers.h"
#ifdef USE_BINARY_SENSOR
#include "esphome/components/binary_sensor/binary_sensor.h"
#endif
#ifdef USE_HOERMANN_HCP_IDENTITY
#include "esphome/components/text_sensor/text_sensor.h"
#endif
#ifdef USE_OTA_STATE_LISTENER
#include "esphome/components/ota/ota_backend.h"
#endif

namespace esphome::hoermann_hcp {

// Door state as reported by the Hoermann bus controller.
enum class DoorState : uint8_t {
  OPEN,
  OPENING,
  CLOSED,
  CLOSING,
  HALF_OPEN,
  MOVE_VENTING,
  VENT,
  MOVE_HALF,
  STOPPED,
};

// Counter of the transfer the read half of the frame acknowledges. Real counters have the 0x80 half marker
// stripped, so this value never occurs.
static constexpr uint8_t NO_TRANSFER_ANSWER = 0xFF;
// A payload transfer names its kind in the high byte of the second command register and carries this command in
// the low byte of the first. The answer carries the same command with one of these codes.
static constexpr uint8_t TRANSFER_COMMAND = 0x04;
static constexpr uint8_t TRANSFER_ACK = 0xFD;
static constexpr uint8_t TRANSFER_NAK = 0xFE;
// How long a restart waits for the controller to take the pause announcement. The protocol's reference allows
// about three seconds between the acknowledgement and the reset it precedes.
static constexpr uint32_t PAUSE_WAIT_MS = 3500;
// Scheduler id of the timer that ends the pause when no restart follows it.
static constexpr uint32_t PAUSE_LAPSE_ID = 0;

#ifdef USE_HOERMANN_HCP_IDENTITY
// Payload registers of each value, two bytes each.
static constexpr size_t SERIAL_FIRST_HALF_REGS = 7;
static constexpr size_t SERIAL_SECOND_HALF_REGS = 6;
static constexpr size_t FIRMWARE_REGS = 6;

// Where the identity exchange stands. The low nibble is the code the motor is asked with, 0 while nothing is
// outstanding. Like Hoermann's own bus accessory, the first status answer stays ordinary. Older motors (index B1
// seen) send the whole serial number in one frame, without the half marker.
enum class IdentityPhase : uint8_t {
  IDENTITY_PHASE_IDLE = 0x00,
  IDENTITY_PHASE_DONE = 0x10,
  IDENTITY_PHASE_SERIAL = 0x05,              // A plain frame is the whole serial number.
  IDENTITY_PHASE_SERIAL_SPLIT = 0x15,        // A half marker was seen, so a plain frame can only be the second half.
  IDENTITY_PHASE_SERIAL_SECOND_HALF = 0x25,  // The first half is in.
  IDENTITY_PHASE_FIRMWARE = 0x06,
};
#endif

// What a wait path ended with, recorded as the aux byte of an EVIDENCE_CODE_WAIT_EXIT event.
enum class WaitResult : uint8_t {
  WAIT_RESULT_CONFIRMED = 0,  // the controller acknowledged the pause
  WAIT_RESULT_TIMEOUT = 1,    // the shared deadline passed first
  WAIT_RESULT_CALM = 2,       // the drive fell quiet (calm cycle verified)
  WAIT_RESULT_NOT_CALM = 3,   // no quiet window fit inside the wait budget
};

// Events of the pause/OTA sequence kept across the update reboot, so the log socket drop at upload start cannot
// hide them. Dumped as log lines at the next boot.
enum class EvidenceCode : uint8_t {
  EVIDENCE_CODE_OTA_STATE = 1,  // aux = ota::OTAState
  EVIDENCE_CODE_PAUSE_ANNOUNCED = 2,
  EVIDENCE_CODE_PAUSE_ANSWER = 3,  // aux = the answered poll's counter
  EVIDENCE_CODE_PAUSE_ACK = 4,     // aux = the acknowledgement's counter
  EVIDENCE_CODE_WAIT_EXIT = 5,     // aux = WaitResult
  EVIDENCE_CODE_PREPARE = 6,       // aux = 1 when the drive was verifiably calm, 0 otherwise
  EVIDENCE_CODE_PAUSE_CLEARED = 7,
};

struct OtaEvidenceEvent {
  uint32_t at_ms;
  uint8_t code;
  uint8_t aux;
  uint16_t spare;
};

// Plain data only: it lives in RTC memory on ESP32 (survives the update reboot, not a power cut) and must need
// no constructor there. A magic marks a preserved buffer; boot_count counts the boots that found one. Bump MAGIC
// whenever the layout changes, so a buffer written by an older firmware is not misread. The buffer is shared by
// all instances (MULTI_CONF): with several instances the boot dump and boot_count are per boot, not per instance,
// and events from different buses are not distinguished.
struct OtaEvidence {
  static constexpr uint32_t MAGIC = 0x48434550;  // "HCEP"
  static constexpr size_t CAPACITY = 16;
  uint32_t magic;
  uint32_t boot_count;
  // Largest gap between two serviced polls while a pause stands: the device-side evidence of a main-loop block
  // (the wire answer latency itself needs the analyzer, the UART gives no receive timestamps).
  uint32_t max_poll_gap_ms;
  uint8_t head;
  uint8_t count;
  OtaEvidenceEvent events[CAPACITY];
};

// Sent once, in a single status answer, as Hoermann's own bus accessory does.
struct HoermannHcpCommand {
  const char *name;
  uint16_t value;
  uint16_t value_2{0x0000};
};

class HoermannHcp : public PollingComponent,
#ifdef USE_OTA_STATE_LISTENER
                    public ota::OTAGlobalStateListener,
#endif
                    public modbus::ModbusServerDevice {
#ifdef USE_BINARY_SENSOR
  SUB_BINARY_SENSOR(actuator_error)
  // ON while the drive is verifiably in its calm pause cycle, so an update can be started without a main-loop
  // block ever delaying a bus answer.
  SUB_BINARY_SENSOR(ota_ready)
#endif
#ifdef USE_HOERMANN_HCP_IDENTITY
  // The motor is asked for these only when one of them is configured.
  SUB_TEXT_SENSOR(serial_number)
  SUB_TEXT_SENSOR(version)
#endif

 public:
  // Prepares the evidence dump (deferred to the first loop() with a connected API client when an API is
  // configured, because setup-time log lines predate the client's reconnect after an OTA reboot and never
  // reach it), publishes the initial ota_ready state, and registers the OTA state listener, so an update
  // announces the pause before its flash writes begin.
  void setup() override;
  void update() override;
  void loop() override;
  void dump_config() override;
  /** Announces the pause and waits for the controller to take it, so every restart path logs out first.
   *
   * Deliberate restarts (the restart button, a restart action, an update) all run this before the reset. The
   * answer that announces the pause goes out on the controller's next poll, which the main loop would no longer
   * run, so this drives the bus itself until the acknowledgement arrives or the grace window ends.
   *
   * Runs from the safe shutdown hook, before any component is torn down, because a log or a bus answer emitted
   * from on_shutdown() itself no longer reaches the network before the reset.
   */
  void on_safe_shutdown() override;
  void on_shutdown() override;
#ifdef USE_OTA_STATE_LISTENER
  /// Announces the pause when an update starts, before its flash writes begin.
  void on_ota_global_state(ota::OTAState state, float progress, uint8_t error, ota::OTAComponent *component) override;
#endif
  /// The bus this device answers on, so the shutdown wait can keep it running.
  void set_hub(modbus::ModbusServerHub *hub) { this->hub_ = hub; }

  /** Tells the bus controller this accessory is about to go quiet (the protocol's controlled shutdown).
   *
   * The controller learned this accessory during its bus scan, so a restart that simply stops answering leaves it
   * with a bound accessory that went silent — the same state a failed one would be in. This makes the absence
   * deliberate instead: the controller takes the announcement, answers with the address it is releasing, and keeps
   * polling that address every ~42 s while the channel stays bound, so nothing has to be re-learned afterwards.
   * While the pause stands, the status poll is answered with the pause code and this accessory's address instead
   * of the state.
   *
   * A restart never pays for the pause: it resets before an ordinary answer is due. Clearing a pause that never
   * ended in a restart does cost one rejected answer, because the controller expects the pause answer until an
   * ordinary one arrives.
   *
   * Returns false when nobody is listening, where there is nothing to announce.
   */
  bool announce_pause();

  /** Prepares an update so it can be started without ever delaying a bus answer (the two-step update).
   *
   * Announces the pause, drives the bus until the controller acknowledges it, and then keeps driving until no
   * poll has arrived for pause_calm_ms_ — the controller has left its ~65 ms polling cadence for its calm cycle,
   * in which an update's main-loop blocks cost no answer. Only then returns true, and ota_ready says the same,
   * so the upload can be started inside the calm window. On any failure the pause is cleared again: an
   * unacknowledged or un-calmed pause achieved nothing and must not mute the accessory until its lapse timer.
   *
   * Bounded by the same shared deadline as every other wait path (pause_wait_ms_ from the announcement), WDT-fed,
   * with the bus serviced throughout, so no poll goes unanswered while this runs.
   */
  bool prepare_ota();

  // Registered by child entities to be notified when the door state changes.
  template<typename F> void add_on_state_callback(F &&callback) {
    this->state_callback_.add(std::forward<F>(callback));
  }

  // Modbus server callbacks. The bus controller pushes commands and polls state with 0x17 (the hub runs the write
  // half first, storing the command register that the read half echoes back) and broadcasts status with 0x10.
  modbus::ResponseStatus on_write_registers(uint16_t start_address, const modbus::RegisterValues &registers) override;
  modbus::ResponseStatus on_read_holding_registers(uint16_t start_address, uint16_t number_of_registers,
                                                   modbus::RegisterValues &registers) override;

  // Positions follow the cover convention: 0.0 is fully closed, 1.0 fully open. These return false when the bus
  // controller cannot be asked right now, so the caller can react.
  bool open_door();
  bool close_door();
  bool impulse_door();
  // The door drives to these intermediate positions on its own, so neither takes a target to be stopped at.
  bool vent_door();
  bool half_open_door();
  bool stop_door();
  bool set_position(float position);
  // False while the door has not reported the lamp.
  bool set_light(bool on);

  DoorState get_door_state() const { return this->door_state_; }
  // False until a broadcast has carried a state the door is known to report. Bus traffic alone makes the
  // connection valid, so get_door_state() would still be its default.
  bool is_door_state_known() const { return this->door_state_seen_; }
  float get_current_position() const { return this->current_position_; }
  bool is_valid() const { return this->valid_; }
  bool is_light_on() const { return this->light_on_; }
  // False until a broadcast has actually carried the lamp register. Bus traffic alone makes the connection
  // valid without saying anything about the lamp, so is_light_on() would still be its default.
  bool is_light_known() const { return this->light_seen_; }
  // The requested state while switching, else the reported one.
  bool is_light_heading_on() const { return this->light_requested_ ? this->light_target_ : this->light_on_; }

 protected:
  void record_response_();
  // Every 0x17 write half is a poll (broadcasts never reach it): tracks the cadence the calm-cycle check and
  // the block evidence rely on.
  void note_poll_();
  // Lifts the pause together with the timer that would end it, so nothing fires for a pause that no longer stands.
  void clear_pause_();
  bool command_door_(const HoermannHcpCommand &command);
  // Returns false when the bus controller has not fetched the previous command yet.
  bool queue_command_(const HoermannHcpCommand &command);
  // True when the command cannot be taken because the pause stands, having said why: a command fetched now could
  // only be presented after the restart, to a door that has moved on.
  bool refuse_while_pausing_(const HoermannHcpCommand &command);
  void drop_command_();
  void clear_light_request_();
  void push_command_registers_(modbus::RegisterValues &registers);
  // Answers a block the controller asked for that we do not serve, in the shape it can accept: the echoed counter,
  // the ordinary status code, then zeros. Used for an unknown read address and for an unmodelled read length.
  void push_status_shape_(modbus::RegisterValues &registers, uint16_t counter, uint16_t command,
                          uint16_t number_of_registers);
  // Decide at the fetch what goes into a status answer, against the door as it stands then.
  const HoermannHcpCommand *take_command_();
  const HoermannHcpCommand *take_light_command_();
  void on_position_reg_(uint16_t value);
  void on_state_reg_(uint16_t value);
  void on_light_reg_(uint16_t value);
#ifdef USE_HOERMANN_HCP_IDENTITY
  // Puts a due request into a status answer.
  void add_identity_request_(modbus::RegisterValues &registers, uint16_t command);
  void arm_identity_request_(IdentityPhase phase);
  uint8_t identity_request_() const { return static_cast<uint8_t>(this->identity_phase_) & 0x0F; }
  // True when the request is due, counting the attempt. Gives up after the last one.
  bool take_identity_request_();
  // Takes a value the motor hands over as a payload transfer. Returns the counter to acknowledge it with, kept or
  // not, or NO_TRANSFER_ANSWER when the frame was something else.
  uint8_t take_identity_transfer_(const modbus::RegisterValues &registers);
  // Runs from update(), outside the bus callbacks.
  void publish_identity_();
#endif
  // Acknowledges the transfer taken by the write half of the same frame. Serves the identity exchange and the
  // pause announcement alike.
  void push_transfer_answer_(modbus::RegisterValues &registers, uint16_t number_of_registers);
  // Takes the controller's answer to a pause announcement, and arms the reply owed on the read half.
  void take_pause_transfer_(const modbus::RegisterValues &registers);
  // One pass of the bus, so the controller's next poll is answered. Separate so a test can drive the poll itself.
  virtual void service_bus_();
  // Drives the bus until the controller takes the pause announcement or the shared deadline (set at announce
  // time) passes, so the answer goes out before the main loop stops (restart) or blocks (OTA upload). Returns
  // true when the controller acknowledged the pause; a no-op returning the current state when no pause stands,
  // it is already taken, or the deadline has already passed.
  bool wait_for_pause_ack_();
  // Drives the bus until no poll has arrived for pause_calm_ms_ — the controller has left its fast polling
  // cadence for its calm cycle, so a main-loop block no longer costs an answer — or the shared deadline passes.
  // The quiet check runs first, so a drive that has been quiet since long before this call verifies at once.
  // Precondition: a pause stands and is acknowledged (every caller comes from a successful wait_for_pause_ack_()).
  // Returns true only when the drive is verifiably quiet; latches calm_verified_ and publishes ota_ready.
  bool wait_for_calm_();
#ifdef USE_BINARY_SENSOR
  // Publishes ota_ready from the pause state: ON only while the pause stands, is acknowledged and the drive is
  // verifiably calm.
  void publish_ota_ready_();
#endif
  // Evidence of the pause/OTA sequence, kept across the update reboot (RTC memory on ESP32) because the log
  // socket drops when the upload starts. Recorded with evidence_event_(), dumped and reset by
  // dump_and_reset_evidence_() at the next boot.
  void evidence_event_(EvidenceCode code, uint8_t aux);
  void dump_and_reset_evidence_();
  // Setup-time decision and loop-time service of the deferred evidence dump; separated so tests can drive
  // them without an API client. The dump fires on the first loop() with a connected client, or at the
  // fallback timeout, and recording is paused while it is pending.
  void prepare_evidence_dump_(bool defer_to_api_client);
  void service_evidence_dump_(uint32_t now, bool api_connected);

  void set_valid_(bool valid);
  void set_door_state_(DoorState state);
  // Recomputes the reported position from position_raw_ and the current door state.
  void update_current_position_();
  bool has_target_() const { return this->target_position_ != 0.0f; }
  bool is_moving_or_starting_() const;
  void clear_target_();
  void set_light_on_(bool on);
  void set_light_seen_(bool seen);

  CallbackManager<void()> state_callback_;

  float current_position_{0.0f};
  // Position the door was told to travel to; 0.0 means no target is armed.
  float target_position_{0.0f};

  const HoermannHcpCommand *next_command_{nullptr};
  const HoermannHcpCommand *start_command_{nullptr};
  uint32_t command_queued_at_{0};
  // Separate from command_queued_at_ so an unrelated command cannot extend the target's start deadline.
  uint32_t target_queued_at_{0};
  uint32_t last_response_{0};
  // Start of the wait for the fetch, then for the report.
  uint32_t light_since_{0};
  uint32_t last_stop_at_{0};
  uint32_t start_fetched_at_{0};
  bool stop_sent_{false};
  // A door command was fetched and the door has not answered it by moving or reaching its destination yet.
  bool starting_{false};

  // Drop the "connected" flag if the bus controller has not polled us for this long.
  uint16_t connection_timeout_ms_{2000};
  // A chosen margin for a door to report moving after a fetched command.
  uint16_t start_window_ms_{5000};
  // The state starts on a value the bus controller never reports, so the first broadcast is decoded even when
  // it reads 0x0000.
  uint16_t prev_state_reg_{0xFFFF};
  // 0x17 write half: command register last written to COMMAND_REG. The read half echoes its high-byte message
  // counter and low-byte command back from STATE_REG.
  uint16_t command_reg_value_{0};

  DoorState door_state_{DoorState::CLOSED};
  // Direction the door was started in for the current target, judged only once the door reports moving that way.
  DoorState target_direction_{DoorState::STOPPED};
  // Position as reported by the bus controller, 0..200 across the full travel.
  uint8_t position_raw_{0};
  bool target_started_{false};
  bool valid_{false};
  bool changed_{false};
  bool light_on_{false};
  bool light_seen_{false};
  bool light_requested_{false};
  bool light_command_sent_{false};
  bool light_target_{false};
  // Last reported, kept across a quiet bus so a reconnect logs only a real change.
  bool actuator_error_{false};
  bool door_state_seen_{false};
  bool short_broadcast_logged_{false};
  // Only the read half right after a 0x17 write carries a command, so a second read without a new write does not.
  bool status_poll_pending_{false};

  // Counter and code of a transfer the read half still owes an answer to, whoever asked for it.
  uint8_t transfer_answer_counter_{NO_TRANSFER_ANSWER};
  uint8_t transfer_answer_code_{TRANSFER_ACK};
  // Sub code of the last 0x17 write half (high byte of its second register), for the read half's answer code.
  uint8_t write_sub_code_{0};
  // The announcement that this accessory is going quiet.
  bool pausing_{false};
  bool pause_confirmed_{false};
  // Latched result of wait_for_calm_(): the drive has left its fast polling cadence for its calm cycle. Cleared
  // by any serviced poll (the drive resumed), by clear_pause_() and by a new announcement.
  bool calm_verified_{false};
  // Set at setup() when the preserved buffer holds a previous boot's sequence and its dump is deferred to an
  // API client; cleared once the dump has run. While set, evidence_event_() records nothing.
  bool evidence_dump_pending_{false};
  // How long the pause stands before normal answering resumes, so a restart that never comes cannot leave the
  // accessory mute for good. Covers an update transfer and then some, and runs as PAUSE_LAPSE_ID's timer.
  uint32_t pause_hold_ms_{600000};
  // How long from the announcement the controller has to take the pause. The protocol's reference allows ~3 s.
  uint32_t pause_wait_ms_{PAUSE_WAIT_MS};
  // Absolute deadline for the acknowledgement, set once when the pause is announced. Every wait path runs
  // against this same deadline, so an OTA-begin wait and the shutdown wait together never exceed
  // pause_wait_ms_ — a second wait after the deadline has passed returns at once.
  uint32_t pause_wait_deadline_{0};
  // Quiet window that proves the drive left its ~65 ms polling cadence for its calm cycle: well above the
  // cadence's largest observed gap (~143 ms), well inside the calm cycle (~42 s) and the shared wait budget.
  uint32_t pause_calm_ms_{1000};
  // Last serviced poll (the 0x17 write half), excluding broadcasts, which continue through the calm cycle.
  uint32_t last_poll_at_{0};
  // When the pending evidence dump was armed at setup(), for the no-client fallback timeout in loop().
  uint32_t evidence_pending_since_{0};
  modbus::ModbusServerHub *hub_{nullptr};
  // The shared evidence buffer (file-static in the .cpp, RTC memory on ESP32), reachable so tests can inspect it.
  static OtaEvidence &evidence_();

#ifdef USE_HOERMANN_HCP_IDENTITY
  uint32_t identity_asked_at_{0};
  IdentityPhase identity_phase_{IdentityPhase::IDENTITY_PHASE_IDLE};
  uint8_t identity_attempts_{0};
  // The request given up on, for update() to report.
  uint8_t identity_unanswered_{0};
  // Length of an unreadable firmware version left in firmware_version_.
  uint8_t firmware_unreadable_len_{0};
  // A serial number arrived without text, for update() to log.
  bool serial_unreadable_{false};
  bool firmware_unreadable_{false};
  char serial_number_[2 * (SERIAL_FIRST_HALF_REGS + SERIAL_SECOND_HALF_REGS) + 1]{};
  char firmware_version_[2 * FIRMWARE_REGS + 1]{};
#endif
};

}  // namespace esphome::hoermann_hcp
