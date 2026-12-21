#ifndef SAFETY_MODES_HYUNDAI_CANFD_H
#define SAFETY_MODES_HYUNDAI_CANFD_H

#include "opendbc/safety/declarations.h"
#include "opendbc/safety/modes/hyundai_common.h"

#define HYUNDAI_CANFD_CRUISE_BUTTON_TX_MSGS(bus) \
  {0x1CF, (bus), 8, .check_relay = false},  /* CRUISE_BUTTON */   \

#define HYUNDAI_CANFD_LKA_STEER_MSG_COMMON_TX_MSGS(a_can, e_can) \
  HYUNDAI_CANFD_CRUISE_BUTTON_TX_MSGS(e_can)                        \
  {0x50,  (a_can), 16, .check_relay = (a_can) == 0},  /* LKAS */      \
  {0x2A4, (a_can), 24, .check_relay = (a_can) == 0},  /* CAM_0x2A4 */ \

#define HYUNDAI_CANFD_LKA_STEER_MSG_ALT_COMMON_TX_MSGS(a_can, e_can) \
  HYUNDAI_CANFD_CRUISE_BUTTON_TX_MSGS(e_can)                        \
  {0x110, (a_can), 32, .check_relay = (a_can) == 0},  /* LKAS_ALT */  \
  {0x362, (a_can), 32, .check_relay = (a_can) == 0},  /* CAM_0x362 */ \

#define HYUNDAI_CANFD_LFA_STEERING_COMMON_TX_MSGS(e_can)  \
  {0x12A, (e_can), 16, .check_relay = (e_can) == 0},  /* LFA */            \
  {0x1E0, (e_can), 16, .check_relay = (e_can) == 0},  /* LFAHDA_CLUSTER */ \

#define HYUNDAI_CANFD_SCC_CONTROL_COMMON_TX_MSGS(e_can, longitudinal) \
  {0x1A0, (e_can), 32, .check_relay = (longitudinal)},  /* SCC_CONTROL */ \

// Camera-SCC harness (SCC2, e.g. Kia EV4 / ccNC): ECAN is always bus 0, CAM is bus 2.
// Replacement frames are RX-paced in panda/board/canfd_hyundai_fwd.h so startup passthrough stays intact.
#define HYUNDAI_CANFD_CAMERA_SCC_LONG_TX_MSGS \
  {0xCB,  0, 24, .check_relay = false},  /* LFA_ALT (angle control) */ \
  {0x12A, 0, 16, .check_relay = false},  /* LFA */                     \
  {0x1A0, 0, 32, .check_relay = false},  /* SCC_CONTROL */             \
  {0x160, 0, 16, .check_relay = false},  /* ADRV_0x160 */              \
  {0x161, 0, 32, .check_relay = false},  /* CCNC_0x161 */              \
  {0x162, 0, 32, .check_relay = false},  /* CCNC_0x162 */              \
  {0x1E0, 0, 16, .check_relay = false},  /* LFAHDA_CLUSTER */          \
  {0x1EA, 0, 32, .check_relay = false},  /* ADRV_0x1ea */              \
  {0x200, 0,  8, .check_relay = false},  /* ADRV_0x200 */              \
  {0xEA,  2, 24, .check_relay = false},  /* MDPS -> CAM */             \
  {0x175, 2, 24, .check_relay = false},  /* TCS -> CAM */              \
  {0x10B, 2, 16, .check_relay = false},  /* CRUISE_BUTTONS_ALT2 */     \
  {0x1AA, 2, 16, .check_relay = false},  /* CRUISE_BUTTONS_ALT */      \
  {0x1CF, 2,  8, .check_relay = false},  /* CRUISE_BUTTONS */          \
  {0x4B9, 2,  8, .check_relay = false},  /* NEW_MSG_4B9 */             \
  {0x7C4, 0,  8, .check_relay = false},  /* FR_CMR parked ClearDTC */  \
  {0x730, 2,  8, .check_relay = false},  /* ADAS_DRV parked ClearDTC */\
  {0x7E4, 0,  8, .check_relay = false},  /* EV4 BMS parked read UDS (ECAN) */ \
  {0x7E4, 1,  8, .check_relay = false},  /* EV4 BMS parked read UDS (ACAN) */ \

// *** Addresses checked in rx hook ***
// EV, ICE, HYBRID: ACCELERATOR (0x35), ACCELERATOR_BRAKE_ALT (0x100), ACCELERATOR_ALT (0x105)
#define HYUNDAI_CANFD_COMMON_RX_CHECKS(pt_bus)                                                                          \
  {.msg = {{0x35, (pt_bus), 32, 50U, .ignore_counter = true, .ignore_quality_flag = true},                   \
           {0x100, (pt_bus), 32, 100U, .max_counter = 0xffU, .ignore_quality_flag = true},                 \
           {0x105, (pt_bus), 32, 100U, .max_counter = 0xffU, .ignore_quality_flag = true}}},               \
  {.msg = {{0x175, (pt_bus), 24, 50U, .max_counter = 0xffU, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \
  {.msg = {{0xa0, (pt_bus), 24, 100U, .max_counter = 0xffU, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \
  {.msg = {{0xea, (pt_bus), 24, 100U, .max_counter = 0xffU, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \

#define HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(pt_bus)                                                                                            \
  HYUNDAI_CANFD_COMMON_RX_CHECKS(pt_bus)                                                                                                       \
  {.msg = {{0x1cf, (pt_bus), 8, 50U, .ignore_checksum = true, .max_counter = 0xfU, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \

#define HYUNDAI_CANFD_ALT_BUTTONS_RX_CHECKS(pt_bus)                                                                                              \
  HYUNDAI_CANFD_COMMON_RX_CHECKS(pt_bus)                                                                                                         \
  {.msg = {{0x1aa, (pt_bus), 16, 50U, .ignore_checksum = true, .max_counter = 0xffU, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \

// SCC_CONTROL (from ADAS unit or camera)
#define HYUNDAI_CANFD_SCC_ADDR_CHECK(scc_bus)                                                                            \
  {.msg = {{0x1a0, (scc_bus), 32, 50U, .max_counter = 0xffU, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \

static unsigned int hyundai_canfd_get_lka_addr(void) {
  return safety_setup.hyundai_canfd_lka_steer_msg_alt ? 0x110U : 0x50U;
}

static uint8_t hyundai_canfd_get_counter(const CANPacket_t *msg) {
  uint8_t ret = 0;
  if (GET_LEN(msg) == 8U) {
    ret = msg->data[1] >> 4;
  } else {
    ret = msg->data[2];
  }
  return ret;
}

static uint32_t hyundai_canfd_get_checksum(const CANPacket_t *msg) {
  uint32_t chksum = GET_BYTES_LE(msg, 0, 2);
  return chksum;
}

static void hyundai_canfd_rx_hook(const CANPacket_t *msg) {
  // On Camera-SCC (SCC2) harnesses, powertrain/ECAN is always on bus 0 even if HDA2 flags are set.
  const unsigned int pt_bus = (safety_setup.hyundai_canfd_lka_steer_msg && !safety_setup.hyundai_camera_scc) ? 1U : 0U;
  const unsigned int scc_bus = safety_setup.hyundai_camera_scc ? 2U : pt_bus;

  // driver torque & steering angle
  if (msg_matches(msg, 0xeaU, pt_bus)) {
    int torque_driver_new = from_offset(GET_BYTES_LE(msg, 10, 2) & 0x1FFFU, 4095);
    update_sample(&safety.torque_driver, torque_driver_new);

    int angle_meas_new = to_signed(GET_BYTES_LE(msg, 16, 2), 16);
    update_sample(&safety.angle_meas, angle_meas_new);
  }

  // cruise buttons
  const unsigned int button_addr = safety_setup.hyundai_canfd_alt_buttons ? 0x1aaU : 0x1cfU;
  if (msg_matches(msg, button_addr, pt_bus)) {
    bool main_button = false;
    uint8_t cruise_button = 0U;
    if (msg_matches(msg, 0x1cfU, pt_bus)) {
      cruise_button = msg->data[2] & 0x7U;
      main_button = GET_BIT(msg, 19U);
    } else {
      cruise_button = (msg->data[4] >> 4) & 0x7U;
      main_button = GET_BIT(msg, 34U);
    }
    hyundai_common_cruise_buttons_check(cruise_button, main_button);
  }
  // ALT2 physical cruise buttons (0x10B on ECAN, e.g. Kia EV4)
  if (safety_setup.hyundai_canfd_alt_buttons && msg_matches(msg, 0x10bU, pt_bus) &&
      (GET_LEN(msg) == 16U) && (hyundai_canfd_get_checksum(msg) == hyundai_common_canfd_compute_checksum(msg))) {
    uint8_t raw_btn = msg->data[10] & 0xFU;
    bool main_button = (raw_btn == 8U);
    uint8_t cruise_button = (raw_btn < 5U) ? raw_btn : 0U;
    hyundai_common_cruise_buttons_check(cruise_button, main_button);
  }

  // gas press, different for EV, hybrid, and ICE models
  if (msg_matches(msg, 0x35U, pt_bus) && safety_setup.hyundai_ev_gas_signal) {
    safety.gas_pressed = msg->data[5] != 0U;
    safety.hyundai_spas_gas_pressed = safety.gas_pressed;
  }
  if (msg_matches(msg, 0x105U, pt_bus) && safety_setup.hyundai_hybrid_gas_signal) {
    safety.gas_pressed = ((msg->data[12] >> 7) | msg->data[13] | (msg->data[14] & 1U)) != 0U;
    safety.hyundai_spas_gas_pressed = safety.gas_pressed;
  }
  if (msg_matches(msg, 0x100U, pt_bus) && !safety_setup.hyundai_ev_gas_signal && !safety_setup.hyundai_hybrid_gas_signal) {
    safety.gas_pressed = GET_BIT(msg, 176U);
    safety.hyundai_spas_gas_pressed = safety.gas_pressed;
  }

  // brake press
  if (msg_matches(msg, 0x175U, pt_bus)) {
    safety.brake_pressed = GET_BIT(msg, 81U);
  }

  // vehicle moving & speed
  if (msg_matches(msg, 0xa0U, pt_bus)) {
    uint32_t fl = (GET_BYTES_LE(msg, 8, 2)) & 0x3FFFU;
    uint32_t fr = (GET_BYTES_LE(msg, 10, 2)) & 0x3FFFU;
    uint32_t rl = (GET_BYTES_LE(msg, 12, 2)) & 0x3FFFU;
    uint32_t rr = (GET_BYTES_LE(msg, 14, 2)) & 0x3FFFU;
    safety.vehicle_moving = (fl > HYUNDAI_STANDSTILL_THRSLD) || (fr > HYUNDAI_STANDSTILL_THRSLD) ||
                            (rl > HYUNDAI_STANDSTILL_THRSLD) || (rr > HYUNDAI_STANDSTILL_THRSLD);
    UPDATE_VEHICLE_SPEED((float)(fl + fr + rl + rr) * 0.25f * 0.03125f * KPH_TO_MS);
  }

  // cruise state
  if (!safety_setup.hyundai_longitudinal && msg_matches(msg, 0x1a0U, scc_bus)) {
    // 1=enabled, 2=driver override
    uint8_t cruise_status = (msg->data[8] >> 4) & 0x7U;
    bool cruise_engaged = (cruise_status == 1U) || (cruise_status == 2U);
    hyundai_common_cruise_state_check(cruise_engaged);
  }

  // Reset SPAS1 steering continuity whenever hardware envelope drops so re-entry always requires
  // a fresh mode-4 handshake matched against actual steering angle (0xEA).
  if (!safety.controls_allowed || safety.hyundai_spas_gas_pressed || (safety.vehicle_speed.max > 7500)) {
    safety.hyundai_spas_steer_active = false;
  }
}

static bool hyundai_canfd_tx_hook(const CANPacket_t *msg) {
  const TorqueSteeringLimits HYUNDAI_CANFD_STEERING_LIMITS = {
    .max_torque = 270,
    .max_rt_delta = 112,
    .max_rate_up = 2,
    .max_rate_down = 3,
    .driver_torque_allowance = 250,
    .driver_torque_multiplier = 2,
    .type = TorqueDriverLimited,

    // the EPS faults when the steering angle is above a certain threshold for too long. to prevent this,
    // we allow setting torque actuation bit to 0 while maintaining the requested torque value for two consecutive frames
    .min_valid_request_frames = 89,
    .max_invalid_request_frames = 2,
    .min_valid_request_rt_interval = 810000,  // 810ms; a ~10% buffer on cutting every 90 frames
    .has_steer_req_tolerance = true,
  };

  bool tx = true;

  // LFA_ALT (0xCB): angle-based steering command on Camera-SCC CAN-FD cars (e.g. Kia EV4)
  if (msg->addr == 0xcbU) {
    const int HYUNDAI_CANFD_MAX_ANGLE_CAN = 1767;  // 176.7 deg in 0.1 deg units (Hyundai CAN-FD DBC / EV4 MDPS ACI Lv2 limit)
    const uint8_t HYUNDAI_CANFD_MAX_ANGLE_TORQUE = 250U;  // 250 * 0.004 = 1.000 gain
    uint8_t angle_active = (msg->data[3] >> 4U) & 0x3U;
    int desired_angle = to_signed(GET_BYTES_LE(msg, 4, 2) & 0x3FFFU, 14);
    uint8_t angle_max_torque = msg->data[6];
    bool steer_enabled = (angle_active == 2U);

    if (!safety_setup.hyundai_camera_scc || (angle_max_torque > HYUNDAI_CANFD_MAX_ANGLE_TORQUE)) {
      tx = false;
    }
    if (steer_enabled) {
      if (!safety.controls_allowed || safety_max_limit_check(desired_angle, HYUNDAI_CANFD_MAX_ANGLE_CAN, -HYUNDAI_CANFD_MAX_ANGLE_CAN)) {
        tx = false;
      }
    } else {
      if (angle_max_torque != 0U) {
        tx = false;
      }
    }
  }

  // steering (torque)
  const unsigned int steer_addr = (safety_setup.hyundai_canfd_lka_steer_msg && !safety_setup.hyundai_longitudinal && !safety_setup.hyundai_camera_scc) ?
                                  hyundai_canfd_get_lka_addr() : 0x12aU;
  if (msg->addr == steer_addr) {
    int desired_torque = from_offset((GET_BYTES_LE(msg, 5, 2) >> 1U) & 0x7FFU, 1024);
    bool steer_req = GET_BIT(msg, 52U);

    // Angle-control Camera-SCC cars send LFA with ActToiSta=0 and raw StrTqReqVal=0 (-1024 sentinel).
    if (safety_setup.hyundai_camera_scc && !steer_req && (desired_torque == -1024)) {
      desired_torque = 0;
    }

    if (steer_torque_cmd_checks(desired_torque, steer_req, HYUNDAI_CANFD_STEERING_LIMITS)) {
      tx = false;
    }
  }

  // ALT2 button overlay intent (0x10B on bus 2): only release (0), SET (2), MAIN (8), or LFA (0x80) allowed
  if (msg->addr == 0x10bU) {
    uint8_t buttons = msg->data[10];
    bool valid_btn = (buttons == 0U) || (buttons == 2U) || (buttons == 8U) || (buttons == 0x80U);
    bool valid_crc = hyundai_canfd_get_checksum(msg) == hyundai_common_canfd_compute_checksum(msg);
    if (!safety_setup.hyundai_camera_scc || !safety_setup.hyundai_longitudinal || (msg->bus != 2U) || !valid_btn || !valid_crc) {
      tx = false;
    }
  }

  // Camera-SCC cluster and camera-bus forwarded templates must carry a valid Hyundai CAN-FD CRC-16
  if (safety_setup.hyundai_camera_scc &&
      ((msg->addr == 0x161U) || (msg->addr == 0x162U) || (msg->addr == 0xeaU) || (msg->addr == 0x175U))) {
    if (hyundai_canfd_get_checksum(msg) != hyundai_common_canfd_compute_checksum(msg)) {
      tx = false;
    }
  }

  // SPAS1 (0x165, 24B) / SPAS2 (0x16A, 32B) on ECAN bus 0 for EV4 stock-following piggyback:
  // - 0x165: zeroed companion frame OR low-speed RSPA steering (<= 27.0 km/h, +/-450 deg) with strict
  //   Panda hardware entry-angle match (against 0xEA angle_meas) and step rate limit (<= 3.5 deg/frame).
  // - 0x16A: zeroed frame OR BLINKER_CONTROL in {0 off, 1 low-speed hazard <= 27 km/h, 3 left, 4 right}.
  if ((msg->addr == 0x165U) || (msg->addr == 0x16aU)) {
    const uint32_t expected_len = (msg->addr == 0x165U) ? 24U : 32U;
    bool valid_spas = safety_setup.hyundai_camera_scc &&
                      safety_setup.hyundai_canfd_blinker_kick &&
                      (msg->bus == 0U) &&
                      (msg->extended == 0U) &&
                      (GET_LEN(msg) == expected_len) &&
                      (hyundai_canfd_get_checksum(msg) == hyundai_common_canfd_compute_checksum(msg));
    if (valid_spas && (msg->addr == 0x16aU)) {
      for (uint32_t i = 3U; i < expected_len; i++) {
        if (i == 16U) {
          uint8_t blink_cmd = msg->data[16] >> 5U;
          bool low_zero = (msg->data[16] & 0x1FU) == 0U;
          bool valid_cmd = (blink_cmd == 0U) || (blink_cmd == 1U) || (blink_cmd == 3U) || (blink_cmd == 4U);
          bool active_allowed = (blink_cmd == 0U) ||
                                ((blink_cmd == 1U) && (safety.vehicle_speed.max <= 7500)) ||
                                safety.controls_allowed;
          if (!low_zero || !valid_cmd || !active_allowed) {
            valid_spas = false;
            break;
          }
        } else if (msg->data[i] != 0U) {
          valid_spas = false;
          break;
        } else {
        }
      }
    } else if (valid_spas && (msg->addr == 0x165U)) {
      const int HYUNDAI_SPAS_MAX_SPEED = 7500;       // 7.5 m/s = 27.0 km/h (VEHICLE_SPEED_FACTOR = 1000)
      const int HYUNDAI_SPAS_MAX_ANGLE = 4500;       // +/-450.0 deg in 0.1 deg units
      const int HYUNDAI_SPAS_ENTRY_TOL = 250;        // +/-25.0 deg max offset from measured wheel angle on entry
      const int HYUNDAI_SPAS_MAX_STEP = 35;          // +/-3.5 deg/frame hard hardware rate cap

      bool all_zero = true;
      for (uint32_t i = 3U; i < expected_len; i++) {
        if (msg->data[i] != 0U) {
          all_zero = false;
          break;
        }
      }
      if (all_zero) {
        safety.hyundai_spas_steer_active = false;
      } else {
        const uint8_t b3 = msg->data[3];
        const uint8_t b11 = msg->data[11];
        const bool b3_ok = (b3 == 0x48U) || (b3 == 0x49U) || (b3 == 0x4BU);
        const bool b11_ok = (b11 == 0x0CU) || (b11 == 0x10U) || (b11 == 0x14U);
        bool shape_ok = b3_ok && b11_ok;
        for (uint32_t i = 4U; shape_ok && (i < expected_len); i++) {
          if ((i != 11U) && (i != 12U) && (i != 13U) && (msg->data[i] != 0U)) {
            shape_ok = false;
          }
        }
        if (!shape_ok) {
          valid_spas = false;
        } else {
          const uint8_t spas_mode = (b11 >> 2U) & 0x7U;  // 3=idle, 4=ask, 5=active
          const int spas_angle_raw = to_signed(GET_BYTES_LE(msg, 12, 2), 16);
          if (spas_mode == 3U) {
            if (safety_max_limit_check(spas_angle_raw, HYUNDAI_SPAS_MAX_ANGLE, -HYUNDAI_SPAS_MAX_ANGLE)) {
              valid_spas = false;
            } else {
              safety.hyundai_spas_steer_active = false;
            }
          } else {
            const bool env_ok = safety.controls_allowed && !safety.hyundai_spas_gas_pressed &&
                                (safety.vehicle_speed.max <= HYUNDAI_SPAS_MAX_SPEED);
            const bool angle_ok = !safety_max_limit_check(spas_angle_raw, HYUNDAI_SPAS_MAX_ANGLE, -HYUNDAI_SPAS_MAX_ANGLE);
            bool rate_ok = false;
            if (!safety.hyundai_spas_steer_active) {
              // Must initiate via mode 4 (ask) matched to current measured wheel angle (0xEA)
              const int entry_min = safety.angle_meas.min - HYUNDAI_SPAS_ENTRY_TOL;
              const int entry_max = safety.angle_meas.max + HYUNDAI_SPAS_ENTRY_TOL;
              rate_ok = (spas_mode == 4U) && (spas_angle_raw >= entry_min) && (spas_angle_raw <= entry_max);
            } else {
              const int delta = spas_angle_raw - safety.hyundai_spas_angle_last;
              rate_ok = (delta >= -HYUNDAI_SPAS_MAX_STEP) && (delta <= HYUNDAI_SPAS_MAX_STEP);
            }
            if (env_ok && angle_ok && rate_ok) {
              safety.hyundai_spas_steer_active = true;
              safety.hyundai_spas_angle_last = spas_angle_raw;
            } else {
              valid_spas = false;
            }
          }
        }
      }
    } else {
    }
    if (!valid_spas) {
      tx = false;
    }
  }

  // cruise buttons check
  if (msg->addr == 0x1cfU) {
    uint8_t button = msg->data[2] & 0x7U;
    bool is_cancel = (button == HYUNDAI_BTN_CANCEL);
    bool is_speed = (button == HYUNDAI_BTN_RESUME) || (button == HYUNDAI_BTN_SET);

    bool allowed = (is_cancel && safety.cruise_engaged_prev) || (is_speed && safety.controls_allowed);
    if (!allowed) {
      tx = false;
    }
  }

  // UDS: TesterPresent ("\x02\x3E\x80\x00\x00\x00\x00\x00") on diagnostic addresses,
  // plus strictly stationary/disengaged ClearDTC on FR_CMR (0x7C4 bus 0) & ADAS_DRV (0x730 bus 2) for Camera-SCC (EV4).
  if ((msg->addr == 0x730U) || (msg->addr == 0x7c4U)) {
    uint64_t uds_qword = GET_BYTES_64_LE(msg, 0, 8);
    bool is_tester_present = (msg->addr == 0x730U) && safety_setup.hyundai_canfd_lka_steer_msg &&
                             (msg->bus == 1U) && (uds_qword == 0x0000000000803E02ULL);
    bool is_clear_dtc_cmd = (uds_qword == 0x0000000000011002ULL) ||  // 02 10 01 Default session
                            (uds_qword == 0x0000000000031002ULL) ||  // 02 10 03 Extended session
                            (uds_qword == 0x000000FFFFFF1404ULL);    // 04 14 FF FF FF ClearDTC
    bool is_parked_clear_dtc = safety_setup.hyundai_camera_scc &&
                               !safety.vehicle_moving && !safety.cruise_engaged_prev &&
                               is_clear_dtc_cmd &&
                               (((msg->addr == 0x7c4U) && (msg->bus == 0U)) ||
                                ((msg->addr == 0x730U) && (msg->bus == 2U)));
    if (!is_tester_present && !is_parked_clear_dtc) {
      tx = false;
    }
  }
  // Strictly stationary & disengaged read-only UDS (Service 0x22 DID 0x01xx + ISO-TP FlowControl) for EV4 BMS (0x7E4 bus 0 or 1)
  if (msg->addr == 0x7e4U) {
    bool is_read_did = (GET_LEN(msg) == 8U) &&
                       (msg->data[0] == 0x03U) && (msg->data[1] == 0x22U) && (msg->data[2] == 0x01U) &&
                       (msg->data[4] == 0U) && (msg->data[5] == 0U) && (msg->data[6] == 0U) && (msg->data[7] == 0U);
    bool is_flow_ctrl = (GET_LEN(msg) == 8U) &&
                        (msg->data[0] == 0x30U) && (msg->data[1] == 0x00U) &&
                        (msg->data[3] == 0U) && (msg->data[4] == 0U) && (msg->data[5] == 0U) && (msg->data[6] == 0U) && (msg->data[7] == 0U);
    bool is_parked_bms_read = safety_setup.hyundai_camera_scc &&
                              ((msg->bus == 0U) || (msg->bus == 1U)) &&
                              !safety.vehicle_moving && !safety.cruise_engaged_prev &&
                              (is_read_did || is_flow_ctrl);
    if (!is_parked_bms_read) {
      tx = false;
    }
  }
  if (!safety_setup.hyundai_camera_scc && (msg->addr == 0x7D0U)) {
    if (GET_BYTES_64_LE(msg, 0, 8) != 0x0000000000803E02ULL) {
      tx = false;
    }
  }

  // ACCEL: safety check
  if (msg->addr == 0x1a0U) {
    int desired_accel_raw = from_offset(GET_BYTES_LE(msg, 16, 2) & 0x7FFU, 1023);
    int desired_accel_val = from_offset(GET_BYTES_LE(msg, 17, 2) >> 4, 1023);

    bool violation = false;

    if (safety_setup.hyundai_longitudinal) {
      const bool raw_violation = longitudinal_accel_checks(desired_accel_raw, HYUNDAI_LONG_LIMITS);
      const bool val_violation = longitudinal_accel_checks(desired_accel_val, HYUNDAI_LONG_LIMITS);
      violation = raw_violation || val_violation;
    } else {
      // only used to cancel on here
      const uint8_t acc_mode = (msg->data[8] >> 4) & 0x7U;
      if (acc_mode != 4U) {
        violation = true;
      }

      if ((desired_accel_raw != 0) || (desired_accel_val != 0)) {
        violation = true;
      }
    }

    if (violation) {
      tx = false;
    }
  }

  return tx;
}

static safety_config hyundai_canfd_init(uint16_t param) {
  const uint16_t HYUNDAI_PARAM_CANFD_LKA_STEER_MSG_ALT = 128;
  const uint16_t HYUNDAI_PARAM_CANFD_ALT_BUTTONS = 32;
  const uint16_t HYUNDAI_PARAM_CANFD_BLINKER_KICK = 32768;

  static const CanMsg HYUNDAI_CANFD_LKA_STEER_MSG_TX_MSGS[] = {
    HYUNDAI_CANFD_LKA_STEER_MSG_COMMON_TX_MSGS(0, 1)
  };

  static const CanMsg HYUNDAI_CANFD_LKA_STEER_MSG_ALT_TX_MSGS[] = {
    HYUNDAI_CANFD_LKA_STEER_MSG_ALT_COMMON_TX_MSGS(0, 1)
  };

  static const CanMsg HYUNDAI_CANFD_LKA_STEER_MSG_LONG_TX_MSGS[] = {
    HYUNDAI_CANFD_LKA_STEER_MSG_COMMON_TX_MSGS(0, 1)
    HYUNDAI_CANFD_LFA_STEERING_COMMON_TX_MSGS(1)
    HYUNDAI_CANFD_SCC_CONTROL_COMMON_TX_MSGS(1, true)
    {0x51,  0, 32, .check_relay = false},  // ADRV_0x51
    {0x730, 1,  8, .check_relay = false},  // tester present for ADAS ECU disable
    {0x160, 1, 16, .check_relay = false},  // ADRV_0x160
    {0x1EA, 1, 32, .check_relay = false},  // ADRV_0x1ea
    {0x200, 1,  8, .check_relay = false},  // ADRV_0x200
    {0x345, 1,  8, .check_relay = false},  // ADRV_0x345
    {0x1DA, 1, 32, .check_relay = false},  // ADRV_0x1da
  };

  static const CanMsg HYUNDAI_CANFD_LFA_STEERING_TX_MSGS[] = {
    HYUNDAI_CANFD_CRUISE_BUTTON_TX_MSGS(2)
    HYUNDAI_CANFD_LFA_STEERING_COMMON_TX_MSGS(0)
    HYUNDAI_CANFD_SCC_CONTROL_COMMON_TX_MSGS(0, false)
  };

  // ADRV_0x160 is checked for radar liveness
  static const CanMsg HYUNDAI_CANFD_LFA_STEERING_LONG_TX_MSGS[] = {
    HYUNDAI_CANFD_CRUISE_BUTTON_TX_MSGS(2)
    HYUNDAI_CANFD_LFA_STEERING_COMMON_TX_MSGS(0)
    HYUNDAI_CANFD_SCC_CONTROL_COMMON_TX_MSGS(0, true)
    {0x160, 0, 16, .check_relay = true},  // ADRV_0x160
    {0x7D0, 0, 8, .check_relay = false},  // tester present for radar ECU disable
  };

  static const CanMsg HYUNDAI_CANFD_CAMERA_SCC_TX_MSGS[] = {
    HYUNDAI_CANFD_CAMERA_SCC_LONG_TX_MSGS
  };

  static const CanMsg HYUNDAI_CANFD_CAMERA_SCC_BLINKER_TX_MSGS[] = {
    HYUNDAI_CANFD_CAMERA_SCC_LONG_TX_MSGS
    {0x165, 0, 24, .check_relay = false},  // SPAS1 (stock-following piggyback)
    {0x16A, 0, 32, .check_relay = false},  // SPAS2 (stock-following piggyback blinker)
  };

#define HYUNDAI_CANFD_LFA_STEERING_CAMERA_SCC_TX_MSGS(longitudinal) \
    HYUNDAI_CANFD_CRUISE_BUTTON_TX_MSGS(2) \
    HYUNDAI_CANFD_LFA_STEERING_COMMON_TX_MSGS(0) \
    HYUNDAI_CANFD_SCC_CONTROL_COMMON_TX_MSGS(0, (longitudinal)) \
    {0x160, 0, 16, .check_relay = (longitudinal)}, /* ADRV_0x160 */ \

  hyundai_common_init(param);

  safety_setup.hyundai_canfd_alt_buttons = GET_FLAG(param, HYUNDAI_PARAM_CANFD_ALT_BUTTONS);
  safety_setup.hyundai_canfd_lka_steer_msg_alt = GET_FLAG(param, HYUNDAI_PARAM_CANFD_LKA_STEER_MSG_ALT);
  safety_setup.hyundai_canfd_blinker_kick = GET_FLAG(param, HYUNDAI_PARAM_CANFD_BLINKER_KICK);

  safety_config ret;
  if (safety_setup.hyundai_longitudinal) {
    if (safety_setup.hyundai_camera_scc) {
      // Camera-SCC (SCC2) longitudinal: ECAN is always on bus 0, even if HDA2 flags are present.
      static const RxCheck hyundai_canfd_camera_scc_long_rx_checks[] = {
        HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(0)
      };
      static const RxCheck hyundai_canfd_camera_scc_alt_buttons_long_rx_checks[] = {
        HYUNDAI_CANFD_ALT_BUTTONS_RX_CHECKS(0)
      };

      if (safety_setup.hyundai_canfd_alt_buttons) {
        SET_RX_CHECKS(hyundai_canfd_camera_scc_alt_buttons_long_rx_checks, ret);
      } else {
        SET_RX_CHECKS(hyundai_canfd_camera_scc_long_rx_checks, ret);
      }
      if (safety_setup.hyundai_canfd_blinker_kick) {
        SET_TX_MSGS(HYUNDAI_CANFD_CAMERA_SCC_BLINKER_TX_MSGS, ret);
      } else {
        SET_TX_MSGS(HYUNDAI_CANFD_CAMERA_SCC_TX_MSGS, ret);
      }
    } else if (safety_setup.hyundai_canfd_lka_steer_msg) {
      static const RxCheck hyundai_canfd_lka_steer_msg_long_rx_checks[] = {
        HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(1)
      };

      ret = BUILD_SAFETY_CFG(hyundai_canfd_lka_steer_msg_long_rx_checks, HYUNDAI_CANFD_LKA_STEER_MSG_LONG_TX_MSGS);
    } else {
      // Longitudinal checks for LFA steering (Radar SCC)
      static const RxCheck hyundai_canfd_long_rx_checks[] = {
        HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(0)
      };

      static const RxCheck hyundai_canfd_alt_buttons_long_rx_checks[] = {
        HYUNDAI_CANFD_ALT_BUTTONS_RX_CHECKS(0)
      };

      if (safety_setup.hyundai_canfd_alt_buttons) {
        SET_RX_CHECKS(hyundai_canfd_alt_buttons_long_rx_checks, ret);
      } else {
        SET_RX_CHECKS(hyundai_canfd_long_rx_checks, ret);
      }
      SET_TX_MSGS(HYUNDAI_CANFD_LFA_STEERING_LONG_TX_MSGS, ret);
    }
  } else {
    if (safety_setup.hyundai_canfd_lka_steer_msg && !safety_setup.hyundai_camera_scc) {
      // *** LKA steering checks ***
      // E-CAN is on bus 1, SCC messages are sent on cars with ADRV ECU.
      static const RxCheck hyundai_canfd_lka_steer_msg_rx_checks[] = {
        HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(1)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(1)
      };

      SET_RX_CHECKS(hyundai_canfd_lka_steer_msg_rx_checks, ret);
      if (safety_setup.hyundai_canfd_lka_steer_msg_alt) {
        SET_TX_MSGS(HYUNDAI_CANFD_LKA_STEER_MSG_ALT_TX_MSGS, ret);
      } else {
        SET_TX_MSGS(HYUNDAI_CANFD_LKA_STEER_MSG_TX_MSGS, ret);
      }
    } else if (!safety_setup.hyundai_camera_scc) {
      // Radar sends SCC messages on these cars instead of camera
      static const RxCheck hyundai_canfd_radar_scc_rx_checks[] = {
        HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(0)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(0)
      };

      static const RxCheck hyundai_canfd_alt_buttons_radar_scc_rx_checks[] = {
        HYUNDAI_CANFD_ALT_BUTTONS_RX_CHECKS(0)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(0)
      };

      SET_TX_MSGS(HYUNDAI_CANFD_LFA_STEERING_TX_MSGS, ret);

      if (safety_setup.hyundai_canfd_alt_buttons) {
        SET_RX_CHECKS(hyundai_canfd_alt_buttons_radar_scc_rx_checks, ret);
      } else {
        SET_RX_CHECKS(hyundai_canfd_radar_scc_rx_checks, ret);
      }
    } else {
      // *** Camera-SCC non-longitudinal checks ***
      static const RxCheck hyundai_canfd_rx_checks[] = {
        HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(0)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(2)
      };

      static const RxCheck hyundai_canfd_alt_buttons_rx_checks[] = {
        HYUNDAI_CANFD_ALT_BUTTONS_RX_CHECKS(0)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(2)
      };

      static const CanMsg hyundai_canfd_lfa_steering_camera_scc_tx_msgs[] = {
        HYUNDAI_CANFD_LFA_STEERING_CAMERA_SCC_TX_MSGS(false)
      };

      SET_TX_MSGS(hyundai_canfd_lfa_steering_camera_scc_tx_msgs, ret);

      if (safety_setup.hyundai_canfd_alt_buttons) {
        SET_RX_CHECKS(hyundai_canfd_alt_buttons_rx_checks, ret);
      } else {
        SET_RX_CHECKS(hyundai_canfd_rx_checks, ret);
      }
    }
  }

  return ret;
}

static const safety_hooks hyundai_canfd_hooks = {
  .init = hyundai_canfd_init,
  .rx = hyundai_canfd_rx_hook,
  .tx = hyundai_canfd_tx_hook,
  .get_counter = hyundai_canfd_get_counter,
  .get_checksum = hyundai_canfd_get_checksum,
  .compute_checksum = hyundai_common_canfd_compute_checksum,
};

#endif  // SAFETY_MODES_HYUNDAI_CANFD_H
