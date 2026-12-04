#pragma once

#include "opendbc/safety/declarations.h"

// GCOV_EXCL_START
// Unreachable by design (doesn't define any rx msgs)
void default_rx_hook(const CANPacket_t *msg) {
  SAFETY_UNUSED(msg);
}
// GCOV_EXCL_STOP

// *** no output safety mode ***
// Bit 1 permits the fixed one-shot Tesla VCSEC service-mode request on CAN2/Vcan.
static bool nooutput_service_enabled = false;

static const CanMsg NOOUTPUT_SERVICE_TX_MSGS[] = {
  {0x339, 1, 8, .check_relay = false, .disable_static_blocking = true},
};

static safety_config nooutput_init(uint16_t param) {
  nooutput_service_enabled = (param & 2U) != 0U;
  safety_config ret = (safety_config){NULL, 0, NULL, 0, true};  // NOLINT(readability/braces)
  if (nooutput_service_enabled) {
    ret.tx_msgs = NOOUTPUT_SERVICE_TX_MSGS;
    ret.tx_msgs_len = sizeof(NOOUTPUT_SERVICE_TX_MSGS) / sizeof(NOOUTPUT_SERVICE_TX_MSGS[0]);
  }
  return ret;
}

// GCOV_EXCL_START
// Unreachable by design (doesn't define any tx msgs)
static bool nooutput_tx_hook(const CANPacket_t *msg) {
  bool tx = false;
  if (nooutput_service_enabled && (msg->addr == 0x339U)) {
    const uint8_t service_payload[8] = {0U, 0U, 0U, 0U, 0U, 0x80U, 0U, 0U};
    tx = true;
    for (uint8_t i = 0U; i < 8U; i++) {
      if (msg->data[i] != service_payload[i]) {
        tx = false;
      }
    }
  }
  return tx;
}
// GCOV_EXCL_STOP

const safety_hooks nooutput_hooks = {
  .init = nooutput_init,
  .rx = default_rx_hook,
  .tx = nooutput_tx_hook,
};

// *** all output safety mode ***
static safety_config alloutput_init(uint16_t param) {
  // Enables passthrough mode where relay is open and bus 0 gets forwarded to bus 2 and vice versa
  const uint16_t ALLOUTPUT_PARAM_PASSTHROUGH = 1;
  controls_allowed = true;
  bool alloutput_passthrough = GET_FLAG(param, ALLOUTPUT_PARAM_PASSTHROUGH);
  return (safety_config){NULL, 0, NULL, 0, !alloutput_passthrough};  // NOLINT(readability/braces)
}

static bool alloutput_tx_hook(const CANPacket_t *msg) {
  SAFETY_UNUSED(msg);
  return true;
}

const safety_hooks alloutput_hooks = {
  .init = alloutput_init,
  .rx = default_rx_hook,
  .tx = alloutput_tx_hook,
};
