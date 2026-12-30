#pragma once
#include <initializer_list>
#include <utility>
#include <gtest/gtest.h>
#include "esphome/core/application.h"
#include "esphome/components/hoermann_hcp/hoermann_hcp.h"

namespace esphome::hoermann_hcp::testing {

using modbus::RegisterValues;

// Register block addresses the Hoermann bus controller polls (see hoermann_hcp.cpp).
constexpr uint16_t COMMAND_REG = 0x9C41;
constexpr uint16_t STATE_REG = 0x9CB9;
constexpr uint16_t BROADCAST_REG = 0x9D31;
// The lamp commands a status answer carries in its two command registers.
constexpr uint16_t LIGHT_ON = 0x0880;
constexpr uint16_t LIGHT_ON_2 = 0x0000;
constexpr uint16_t LIGHT_OFF = 0x0800;
constexpr uint16_t LIGHT_OFF_2 = 0x0100;

inline RegisterValues make_registers(std::initializer_list<uint16_t> values) {
  RegisterValues registers;
  for (uint16_t value : values)
    registers.push_back(value);
  return registers;
}

// A status broadcast carrying the lamp register, which the door reports at index 6.
inline RegisterValues lamp_broadcast(uint16_t lamp_reg) {
  return make_registers({0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, lamp_reg});
}

// The door only accepts commands once the bus controller has actually talked to it.
inline void connect_controller(HoermannHcp &door) {
  door.on_write_registers(COMMAND_REG, make_registers({0x0000, 0x0000}));
}

// Runs one status poll (write 2 / read 8) and returns the whole answer.
inline RegisterValues status_answer(HoermannHcp &door, uint16_t command_reg = 0x0003) {
  door.on_write_registers(COMMAND_REG, make_registers({command_reg, 0x0000}));
  RegisterValues response;
  door.on_read_holding_registers(STATE_REG, 8, response);
  return response;
}

// The controller's answer to a pause announcement: a payload transfer whose sub code and payload name the address
// the pause applies to. Real counters carry no half marker, which bit 0x80 would add.
inline RegisterValues pause_ack(uint8_t counter, uint8_t address, uint8_t sub_code = 0x19) {
  return make_registers({static_cast<uint16_t>((counter << 8) | TRANSFER_COMMAND),
                         static_cast<uint16_t>((sub_code << 8) | (address >> 8)),
                         static_cast<uint16_t>((address & 0x00FF) << 8)});
}

// Runs one status poll and returns both command registers.
inline std::pair<uint16_t, uint16_t> poll_command(HoermannHcp &door) {
  const RegisterValues response = status_answer(door);
  EXPECT_EQ(response.size(), 8u);
  if (response.size() != 8u)
    return {0xFFFF, 0xFFFF};
  return {response[2], response[3]};
}

// Lets the controller fetch the queued command, leaving the slot free.
inline void consume_command(HoermannHcp &door) { poll_command(door); }

// Runs the component's loop() with the loop clock published for the timeout check.
inline void loop_at(HoermannHcp &door, uint32_t now) {
  LoopBlockingGuard clock{nullptr, nullptr, now};
  door.loop();
}

// Exposes the internal timings and the connection bookkeeping, so no test has to wait out a real delay.
class TestableHoermannHcp : public HoermannHcp {
 public:
  using HoermannHcp::connection_timeout_ms_;
  using HoermannHcp::last_response_;
  using HoermannHcp::start_window_ms_;
#ifdef USE_HOERMANN_HCP_IDENTITY
  using HoermannHcp::identity_asked_at_;
  using HoermannHcp::identity_request_;
  using HoermannHcp::firmware_unreadable_;
  using HoermannHcp::serial_unreadable_;
#endif
  using HoermannHcp::last_stop_at_;
  using HoermannHcp::light_requested_;
  using HoermannHcp::light_since_;
  using HoermannHcp::light_command_sent_;
  using HoermannHcp::set_valid_;
  // The hold is a timer, so its length has to be reachable to keep the lapse test quick.
  using HoermannHcp::pause_confirmed_;
  using HoermannHcp::pause_hold_ms_;
  using HoermannHcp::pausing_;
  // The shutdown wait ends on the acknowledgement, so its grace window only needs reaching for the giving-up test.
  using HoermannHcp::pause_wait_ms_;
  // The calm-cycle check and its latch, plus the poll cadence bookkeeping behind them.
  using HoermannHcp::calm_verified_;
  using HoermannHcp::last_poll_at_;
  using HoermannHcp::pause_calm_ms_;
  using HoermannHcp::wait_for_calm_;
  // The evidence buffer and its boot-time dump, so a test can inspect and reset them without a real reboot.
  using HoermannHcp::dump_and_reset_evidence_;
  using HoermannHcp::evidence_;
  using HoermannHcp::evidence_event_;
  // The deferred-dump decision and service, driven directly so no API client is needed.
  using HoermannHcp::prepare_evidence_dump_;
  using HoermannHcp::service_evidence_dump_;
};

}  // namespace esphome::hoermann_hcp::testing
