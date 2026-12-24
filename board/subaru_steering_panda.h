#pragma once

// A red panda across a gen2 Subaru's steering bus, on a stock harness nearest the camera. It has no host on USB: the
// comma sits on a pin-swapped harness further along, hears this bus on its tap, and is the host over CAN. While the
// comma's heartbeat arrives this panda is in opendbc's Subaru steering-block mode, which sends nothing and keeps the
// camera's steering and dash frames from the car, so the comma's own, sent on the tap, are the only ones there. It
// copies the camera's dash frames to the comma, since those no longer pass, and reports whether it is blocking.

#define STEERING_PANDA_COPY           0x1FFF1000U   // | the camera frame's address, with this ID's checksum
#define STEERING_PANDA_STATUS         STEERING_PANDA_COPY
#define STEERING_PANDA_HEARTBEAT      0x1FFF2000U
#define STEERING_PANDA_VERSION        1U
#define STEERING_PANDA_SAFETY_PARAM   8192U         // opendbc's SUBARU_PARAM_STEERING_BLOCK
#define STEERING_PANDA_HB_TIMEOUT_US  250000U
#define STEERING_PANDA_ARM_HEARTBEATS 3U
#ifndef STEERING_PANDA_FW_BUILD
#define STEERING_PANDA_FW_BUILD       1U
#endif

#define STEERING_PANDA_BUS_CAR 0U
#define STEERING_PANDA_BUS_CAM 2U
#define STEERING_PANDA_ES_DASHSTATUS   0x321U
#define STEERING_PANDA_ES_INFOTAINMENT 0x323U

static uint32_t steering_panda_hb_us = 0U;
static uint8_t steering_panda_hb_consec = 0U;
static uint8_t steering_panda_hb_cnt = 0U;
static bool steering_panda_hb_seen = false;
static uint8_t steering_panda_status_cnt = 0U;

static uint8_t steering_panda_checksum(uint32_t addr, const uint8_t *data, uint8_t len) {
  uint8_t sum = (uint8_t)addr + (uint8_t)(addr >> 8U) + (uint8_t)(addr >> 16U) + (uint8_t)(addr >> 24U);
  for (uint8_t i = 1U; i < len; i++) {
    sum += data[i];
  }
  return sum;
}

static void steering_panda_send(CANPacket_t *msg) {
  msg->bus = STEERING_PANDA_BUS_CAR;
  msg->extended = 1U;
  msg->returned = 0U;
  msg->rejected = 0U;
  msg->data[0] = steering_panda_checksum(msg->addr, msg->data, dlc_to_len[msg->data_len_code]);
  can_set_checksum(msg);
  can_send(msg, STEERING_PANDA_BUS_CAR, true);
}

static bool steering_panda_blocking(void) {
  return (safety_setup.current_safety_mode == SAFETY_SUBARU) && (safety_setup.current_safety_param == STEERING_PANDA_SAFETY_PARAM);
}

// every received frame, in the CAN interrupt after the safety hooks
void steering_panda_rx(const CANPacket_t *msg) {
  if ((msg->bus == STEERING_PANDA_BUS_CAR) && (msg->extended != 0U) && (msg->addr == STEERING_PANDA_HEARTBEAT)) {
    const uint8_t cnt = msg->data[1] & 0xFU;
    const bool intact = (dlc_to_len[msg->data_len_code] == 8U) && (msg->data[2] == STEERING_PANDA_VERSION) &&
                        (msg->data[0] == steering_panda_checksum(msg->addr, msg->data, 8U));
    const bool in_order = !steering_panda_hb_seen || (cnt == ((steering_panda_hb_cnt + 1U) & 0xFU));
    if (intact && in_order) {
      steering_panda_hb_us = microsecond_timer_get();
      if (steering_panda_hb_consec < STEERING_PANDA_ARM_HEARTBEATS) {
        steering_panda_hb_consec += 1U;
      }
    } else {
      steering_panda_hb_consec = 0U;
    }
    if (intact) {
      steering_panda_hb_seen = true;
      steering_panda_hb_cnt = cnt;
    }
  } else if ((msg->bus == STEERING_PANDA_BUS_CAM) && (msg->extended == 0U) &&
             (msg->addr >= STEERING_PANDA_ES_DASHSTATUS) && (msg->addr <= STEERING_PANDA_ES_INFOTAINMENT)) {
    CANPacket_t copy = *msg;
    copy.addr = STEERING_PANDA_COPY | msg->addr;
    steering_panda_send(&copy);
  } else {
    // nothing of this panda's
  }
}

// at 8 Hz, from the tick
void steering_panda_tick(void) {
  // with the car off the stock heartbeat timeout puts the panda to sleep
  if (harness_check_ignition()) {
    heartbeat_counter = 0U;
    if (power_save_enabled) {
      set_power_save_state(false);
    }

    const bool heard = (microsecond_timer_get() - steering_panda_hb_us) < STEERING_PANDA_HB_TIMEOUT_US;
    if (!heard) {
      steering_panda_hb_consec = 0U;
    }
    const bool block = heard && (steering_panda_hb_consec >= STEERING_PANDA_ARM_HEARTBEATS);
    if (block && !steering_panda_blocking()) {
      set_safety_mode(SAFETY_SUBARU, STEERING_PANDA_SAFETY_PARAM);
    } else if (!block && (safety_setup.current_safety_mode != SAFETY_NOOUTPUT)) {
      set_safety_mode(SAFETY_NOOUTPUT, 0U);
    } else {
      // already there
    }

    CANPacket_t status = {0};
    status.addr = STEERING_PANDA_STATUS;
    status.data_len_code = 8U;
    status.data[1] = (steering_panda_status_cnt & 0xFU) | (steering_panda_blocking() ? 0x10U : 0U);
    status.data[2] = STEERING_PANDA_VERSION;
    status.data[3] = (faults != 0U) ? 1U : 0U;
    status.data[4] = (uint8_t)(STEERING_PANDA_FW_BUILD & 0xFFU);
    status.data[5] = (uint8_t)(STEERING_PANDA_FW_BUILD >> 8U);
    steering_panda_send(&status);
    steering_panda_status_cnt = (steering_panda_status_cnt + 1U) & 0xFU;
  }
  led_set(LED_GREEN, steering_panda_blocking());
}
