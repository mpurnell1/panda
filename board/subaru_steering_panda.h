#pragma once

// A red panda across a gen2 Subaru's steering bus, with the comma its host over CAN. While the comma's heartbeat arrives
// it is in opendbc's Subaru steering-block mode, copies the camera's dash frames to the comma and reports it is blocking.

// the IDs, the mode and the checksum are opendbc's (safety/modes/subaru.h)
#define STEERING_PANDA_VERSION        1U
#define STEERING_PANDA_HB_TIMEOUT_US  250000U
#define STEERING_PANDA_ARM_HEARTBEATS 3U
// the rack faults after about 250 ms without a steering frame, 200 is safe, and the camera's next is up to 20 ms away
#define STEERING_PANDA_STEER_TIMEOUT_US 160000U
#define STEERING_PANDA_REARM_HEARTBEATS 20U
#ifndef STEERING_PANDA_FW_BUILD
#define STEERING_PANDA_FW_BUILD       1U
#endif

static uint32_t steering_panda_hb_us = 0U;
static uint8_t steering_panda_hb_consec = 0U;
static uint8_t steering_panda_hb_cnt = 0U;
static bool steering_panda_hb_seen = false;
static uint8_t steering_panda_status_cnt = 0U;
static uint8_t steering_panda_arm = STEERING_PANDA_ARM_HEARTBEATS;
static uint32_t steering_panda_steer_us = 0U;
static bool steering_panda_steer_lost = false;

static void steering_panda_send(CANPacket_t *msg) {
  msg->bus = SUBARU_MAIN_BUS;
  msg->extended = 1U;
  msg->returned = 0U;
  msg->rejected = 0U;
  msg->data[0] = (uint8_t)subaru_compute_checksum(msg);
  can_set_checksum(msg);
  can_send(msg, SUBARU_MAIN_BUS, true);
}

static bool steering_panda_blocking(void) {
  return (safety_setup.current_safety_mode == SAFETY_SUBARU) && (safety_setup.current_safety_param == SUBARU_PARAM_STEERING_BLOCK);
}

static bool steering_panda_is_steering(const CANPacket_t *msg) {
  return (msg->extended == 0U) && ((msg->addr == MSG_SUBARU_ES_LKAS) || (msg->addr == MSG_SUBARU_ES_LKAS_ANGLE));
}

// the camera's steering is held back only while openpilot's arrives: once it stops, the camera's goes through at once, and
// the tick closes the relay
static void steering_panda_steer(const CANPacket_t *msg) {
  if ((msg->bus == SUBARU_MAIN_BUS) && (msg->data[0] == (uint8_t)subaru_compute_checksum(msg))) {
    steering_panda_steer_us = microsecond_timer_get();
  }
  if ((msg->bus == SUBARU_CAM_BUS) && steering_panda_blocking()) {
    if ((microsecond_timer_get() - steering_panda_steer_us) >= STEERING_PANDA_STEER_TIMEOUT_US) {
      CANPacket_t camera = *msg;
      camera.bus = SUBARU_MAIN_BUS;
      can_set_checksum(&camera);
      can_send(&camera, SUBARU_MAIN_BUS, true);
      steering_panda_steer_lost = true;
    }
  }
}

// every received frame, in the CAN interrupt after the safety hooks
void steering_panda_rx(const CANPacket_t *msg) {
  if ((msg->bus == SUBARU_MAIN_BUS) && (msg->extended != 0U) && (msg->addr == MSG_SUBARU_STEERING_PANDA_HEARTBEAT)) {
    const uint8_t cnt = msg->data[1] & 0xFU;
    const bool intact = (dlc_to_len[msg->data_len_code] == 8U) && (msg->data[2] == STEERING_PANDA_VERSION) &&
                        (msg->data[0] == (uint8_t)subaru_compute_checksum(msg));
    // a mode change restarts CAN and can lose the heartbeat after it, so blocking takes a skipped count, not a repeated one
    const bool in_order = !steering_panda_hb_seen || (cnt == ((steering_panda_hb_cnt + 1U) & 0xFU)) ||
                          (steering_panda_blocking() && (cnt != steering_panda_hb_cnt));
    if (intact && in_order) {
      steering_panda_hb_us = microsecond_timer_get();
      if (steering_panda_hb_consec < steering_panda_arm) {
        steering_panda_hb_consec += 1U;
      }
    } else {
      steering_panda_hb_consec = 0U;
    }
    if (intact) {
      steering_panda_hb_seen = true;
      steering_panda_hb_cnt = cnt;
    }
  } else if ((msg->bus == SUBARU_CAM_BUS) && (msg->extended == 0U) &&
             (msg->addr >= MSG_SUBARU_ES_DashStatus) && (msg->addr <= MSG_SUBARU_ES_Infotainment)) {
    CANPacket_t copy = *msg;
    copy.addr = SUBARU_STEERING_PANDA_COPY | msg->addr;
    steering_panda_send(&copy);
  } else if (steering_panda_is_steering(msg)) {
    steering_panda_steer(msg);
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
    if (steering_panda_steer_lost) {
      steering_panda_steer_lost = false;
      steering_panda_hb_consec = 0U;
      steering_panda_arm = STEERING_PANDA_REARM_HEARTBEATS;
    }
    if (!heard) {
      // a comma that restarts gives the takeover one second before it is a relay malfunction
      steering_panda_hb_consec = 0U;
      steering_panda_arm = STEERING_PANDA_ARM_HEARTBEATS;
    }
    const bool block = heard && (steering_panda_hb_consec >= steering_panda_arm);
    if (block && !steering_panda_blocking()) {
      steering_panda_arm = STEERING_PANDA_ARM_HEARTBEATS;
      steering_panda_steer_us = microsecond_timer_get();
      set_safety_mode(SAFETY_SUBARU, SUBARU_PARAM_STEERING_BLOCK);
    } else if (!block && (safety_setup.current_safety_mode != SAFETY_NOOUTPUT)) {
      set_safety_mode(SAFETY_NOOUTPUT, 0U);
    } else {
      // already there
    }

    CANPacket_t status = {0};
    status.addr = MSG_SUBARU_STEERING_PANDA_STATUS;
    status.data_len_code = 8U;
    status.data[1] = (steering_panda_status_cnt & 0xFU) | (steering_panda_blocking() ? 0x10U : 0U);
    status.data[2] = (uint8_t)(STEERING_PANDA_FW_BUILD & 0xFFU);
    status.data[3] = (uint8_t)(STEERING_PANDA_FW_BUILD >> 8U);
    steering_panda_send(&status);
    steering_panda_status_cnt = (steering_panda_status_cnt + 1U) & 0xFU;
  } else {
    // a comma on USB turns the timeout off when it opens the panda (the python library's default)
    heartbeat_disabled = false;
    steering_panda_steer_lost = false;
    steering_panda_arm = STEERING_PANDA_ARM_HEARTBEATS;
  }
  led_set(LED_GREEN, steering_panda_blocking());
}
