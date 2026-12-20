#ifndef BOARD_CANFD_HYUNDAI_FWD_H
#define BOARD_CANFD_HYUNDAI_FWD_H

#ifndef PANDA_BODY

// RX-paced CAN-FD packet replacement for Hyundai/Kia Camera-SCC (SCC2) harnesses.
// Invoked ONLY after safety_tx_hook() has validated the packet on both safety copies.
// Keeps buffers outside the 2 KB MPU safety_start region while preserving stock
// rolling counters and recomputing Hyundai CAN-FD CRC-16 checksums on forwarding.

#define CANFD_HYUNDAI_CLUSTER_MAX_AGE_US 150000U
#define CANFD_HYUNDAI_BFWD_MAX_QUEUE 6U
#define CANFD_HYUNDAI_BFWD_START_COUNT 2U
#define CANFD_HYUNDAI_BFWD_REUSE_MAX 2U
#define CANFD_HYUNDAI_SPAS_STOCK_US 100000U
#define CANFD_HYUNDAI_SPAS_HOLD_US 50000U
#define CANFD_HYUNDAI_162_FAULT_HOLD_US 200000U

typedef struct {
  uint32_t addr;
  uint8_t len;
  bool valid;
  uint32_t updated_us;
  uint8_t data[32];
} CanfdHyundaiClusterSlot;

typedef struct {
  uint32_t addr;
  uint8_t dst_bus;
  bool started;
  uint8_t head;
  uint8_t tail;
  uint8_t count;
  uint8_t reuse_left;
  bool has_last_pkt;
  CANPacket_t last_pkt;
  CANPacket_t q[CANFD_HYUNDAI_BFWD_MAX_QUEUE];
} CanfdHyundaiBufferedFwd;

typedef struct {
  uint32_t addr;
  uint8_t bus;
  uint32_t timeout_us;
  uint32_t last_tx_us;
  uint32_t last_tx_tick;
  bool active;
} CanfdHyundaiTxBlock;

typedef struct {
  uint32_t addr;
  uint8_t len;
  bool stock_seen;
  uint32_t stock_us;
  bool held;
  uint32_t held_us;
  CANPacket_t pkt;
} CanfdHyundaiSpasPiggyback;

static uint8_t canfd_hyundai_alt2_req = 0U;
static bool canfd_hyundai_alt2_blocked = false;
static bool canfd_hyundai_alt2_driver_pressed = false;
static uint32_t canfd_hyundai_alt2_req_us = 0U;
static uint32_t canfd_hyundai_alt2_press_us = 0U;
static bool canfd_hyundai_162_real_fault = false;
static uint32_t canfd_hyundai_162_real_fault_us = 0U;
static bool canfd_hyundai_spas2_trail = false;
static uint32_t canfd_hyundai_spas2_trail_us = 0U;

static CanfdHyundaiClusterSlot canfd_hyundai_cluster[] = {
  {.addr = 0x161U, .len = 32U},
  {.addr = 0x162U, .len = 32U},
  {.addr = 0x1E0U, .len = 16U},
  {.addr = 0x1EAU, .len = 32U},
  {.addr = 0x200U, .len = 8U},
};

static CanfdHyundaiBufferedFwd canfd_hyundai_bfwd[] = {
  {.addr = 0x1A0U, .dst_bus = 0U},  // SCC_CONTROL (CAM -> ECAN)
  {.addr = 0x12AU, .dst_bus = 0U},  // LFA (CAM -> ECAN)
  {.addr = 0x0CBU, .dst_bus = 0U},  // LFA_ALT (CAM -> ECAN)
  {.addr = 0x0EAU, .dst_bus = 2U},  // MDPS (ECAN -> CAM)
  {.addr = 0x1AAU, .dst_bus = 2U},  // CRUISE_BUTTONS_ALT (ECAN -> CAM)
  {.addr = 0x175U, .dst_bus = 2U},  // TCS (ECAN -> CAM)
};

static CanfdHyundaiTxBlock canfd_hyundai_tx_blocks[] = {
  {.addr = 0x160U, .bus = 0U, .timeout_us = 40000U},
  {.addr = 0x1CFU, .bus = 2U, .timeout_us = 40000U},
  {.addr = 0x4B9U, .bus = 2U, .timeout_us = 120000U},
};

static CanfdHyundaiSpasPiggyback canfd_hyundai_spas_pb[] = {
  {.addr = 0x165U, .len = 24U},
  {.addr = 0x16AU, .len = 32U},
};

static bool canfd_hyundai_camera_scc_active(void) {
  return (safety_setup.current_safety_mode == SAFETY_HYUNDAI_CANFD) &&
         safety_setup.hyundai_camera_scc &&
         safety_setup.hyundai_longitudinal &&
         !safety.relay_malfunction;
}

static void canfd_hyundai_update_crc(CANPacket_t *pkt) {
  pkt->data[0] = 0U;
  pkt->data[1] = 0U;
  uint32_t crc = hyundai_common_canfd_compute_checksum(pkt);
  pkt->data[0] = (uint8_t)(crc & 0xFFU);
  pkt->data[1] = (uint8_t)((crc >> 8U) & 0xFFU);
}

static void canfd_hyundai_set_counter_and_crc(CANPacket_t *pkt, uint8_t counter) {
  if (GET_LEN(pkt) == 8U) {
    pkt->data[1] = (uint8_t)((pkt->data[1] & 0x0FU) | ((counter & 0x0FU) << 4U));
  } else {
    pkt->data[2] = counter;
  }
  canfd_hyundai_update_crc(pkt);
}

static void canfd_hyundai_copy_pkt(CANPacket_t *dst, const CANPacket_t *src) {
  dst->fd = src->fd;
  dst->returned = 0U;
  dst->rejected = 0U;
  dst->extended = src->extended;
  dst->addr = src->addr;
  dst->bus = src->bus;
  dst->data_len_code = src->data_len_code;
  uint32_t len = GET_LEN(src);
  for (uint32_t i = 0U; i < len; i++) {
    dst->data[i] = src->data[i];
  }
}

static void canfd_hyundai_fwd_reset(void) {
  ENTER_CRITICAL();
  canfd_hyundai_alt2_req = 0U;
  canfd_hyundai_alt2_blocked = false;
  canfd_hyundai_alt2_driver_pressed = false;
  canfd_hyundai_alt2_req_us = 0U;
  canfd_hyundai_alt2_press_us = 0U;
  canfd_hyundai_162_real_fault = false;
  canfd_hyundai_162_real_fault_us = 0U;
  canfd_hyundai_spas2_trail = false;
  canfd_hyundai_spas2_trail_us = 0U;

  for (uint32_t i = 0U; i < (sizeof(canfd_hyundai_cluster) / sizeof(canfd_hyundai_cluster[0])); i++) {
    canfd_hyundai_cluster[i].valid = false;
    canfd_hyundai_cluster[i].updated_us = 0U;
  }

  for (uint32_t i = 0U; i < (sizeof(canfd_hyundai_bfwd) / sizeof(canfd_hyundai_bfwd[0])); i++) {
    canfd_hyundai_bfwd[i].started = false;
    canfd_hyundai_bfwd[i].head = 0U;
    canfd_hyundai_bfwd[i].tail = 0U;
    canfd_hyundai_bfwd[i].count = 0U;
    canfd_hyundai_bfwd[i].reuse_left = 0U;
    canfd_hyundai_bfwd[i].has_last_pkt = false;
  }

  for (uint32_t i = 0U; i < (sizeof(canfd_hyundai_tx_blocks) / sizeof(canfd_hyundai_tx_blocks[0])); i++) {
    canfd_hyundai_tx_blocks[i].active = false;
    canfd_hyundai_tx_blocks[i].last_tx_us = 0U;
    canfd_hyundai_tx_blocks[i].last_tx_tick = 0U;
  }

  for (uint32_t i = 0U; i < (sizeof(canfd_hyundai_spas_pb) / sizeof(canfd_hyundai_spas_pb[0])); i++) {
    canfd_hyundai_spas_pb[i].stock_seen = false;
    canfd_hyundai_spas_pb[i].stock_us = 0U;
    canfd_hyundai_spas_pb[i].held = false;
    canfd_hyundai_spas_pb[i].held_us = 0U;
  }
  EXIT_CRITICAL();
}

static bool canfd_hyundai_fwd_on_tx(const CANPacket_t *pkt) {
  if (!canfd_hyundai_camera_scc_active()) {
    return false;
  }

  const uint32_t addr = pkt->addr;
  const uint8_t bus = pkt->bus;
  const uint32_t now = microsecond_timer_get();

  // 1. 0x10B button request on CAM bus: store overlay intent, never emit sparse frame directly
  if ((addr == 0x10BU) && (bus == 2U) && (GET_LEN(pkt) == 16U)) {
    uint8_t buttons = pkt->data[10];
    ENTER_CRITICAL();
    if (buttons == 0U) {
      canfd_hyundai_alt2_req = 0U;
      canfd_hyundai_alt2_blocked = canfd_hyundai_alt2_driver_pressed;
    } else if (!canfd_hyundai_alt2_blocked) {
      if (canfd_hyundai_alt2_req == 0U) {
        canfd_hyundai_alt2_press_us = now;
      } else if ((buttons != canfd_hyundai_alt2_req) ||
                 ((now - canfd_hyundai_alt2_req_us) >= 120000U) ||
                 ((now - canfd_hyundai_alt2_press_us) >= 200000U)) {
        canfd_hyundai_alt2_blocked = true;
      } else {
      }
      canfd_hyundai_alt2_req = buttons;
      canfd_hyundai_alt2_req_us = now;
    } else {
    }
    EXIT_CRITICAL();
    return true;
  }

  // 1b. SPAS1 (0x165, 24B) / SPAS2 (0x16A, 32B) on ECAN bus 0:
  // Always hold for stock-following piggyback right behind stock RX so two identical IDs never collide on bus 0.
  if (safety_setup.hyundai_canfd_blinker_kick && (bus == 0U) && ((addr == 0x165U) || (addr == 0x16AU))) {
    for (uint32_t i = 0U; i < (sizeof(canfd_hyundai_spas_pb) / sizeof(canfd_hyundai_spas_pb[0])); i++) {
      CanfdHyundaiSpasPiggyback *pb = &canfd_hyundai_spas_pb[i];
      if ((pb->addr == addr) && (GET_LEN(pkt) == pb->len) && (pkt->extended == 0U)) {
        ENTER_CRITICAL();
        if (pb->stock_seen && ((now - pb->stock_us) < CANFD_HYUNDAI_SPAS_STOCK_US)) {
          canfd_hyundai_copy_pkt(&pb->pkt, pkt);
          pb->held = true;
          pb->held_us = now;
        } else {
          pb->held = false;
        }
        EXIT_CRITICAL();
        return true;
      }
    }
    return true;
  }

  // 2. Latest-value cluster storage (0x161, 0x162, 0x1E0, 0x1EA, 0x200 on ECAN bus 0)
  if (bus == 0U) {
    for (uint32_t i = 0U; i < (sizeof(canfd_hyundai_cluster) / sizeof(canfd_hyundai_cluster[0])); i++) {
      CanfdHyundaiClusterSlot *st = &canfd_hyundai_cluster[i];
      if (st->addr == addr) {
        if ((GET_LEN(pkt) == st->len) && (pkt->extended == 0U) &&
            (hyundai_canfd_get_checksum(pkt) == hyundai_common_canfd_compute_checksum(pkt))) {
          ENTER_CRITICAL();
          for (uint32_t b = 0U; b < st->len; b++) {
            st->data[b] = pkt->data[b];
          }
          st->updated_us = now;
          st->valid = true;
          EXIT_CRITICAL();
          return true;
        }
        return false;
      }
    }
  }

  // 3. RX-paced control FIFOs (0x1A0, 0x12A, 0xCB -> bus 0; 0xEA, 0x1AA, 0x175 -> bus 2)
  for (uint32_t i = 0U; i < (sizeof(canfd_hyundai_bfwd) / sizeof(canfd_hyundai_bfwd[0])); i++) {
    CanfdHyundaiBufferedFwd *bfwd = &canfd_hyundai_bfwd[i];
    if ((bfwd->addr == addr) && (bfwd->dst_bus == bus)) {
      ENTER_CRITICAL();
      if (bfwd->count >= CANFD_HYUNDAI_BFWD_MAX_QUEUE) {
        bfwd->head = (uint8_t)((bfwd->head + 1U) % CANFD_HYUNDAI_BFWD_MAX_QUEUE);
        bfwd->count -= 1U;
      }
      canfd_hyundai_copy_pkt(&bfwd->q[bfwd->tail], pkt);
      bfwd->tail = (uint8_t)((bfwd->tail + 1U) % CANFD_HYUNDAI_BFWD_MAX_QUEUE);
      bfwd->count += 1U;
      if (bfwd->count >= CANFD_HYUNDAI_BFWD_START_COUNT) {
        bfwd->started = true;
      }
      EXIT_CRITICAL();
      return true;
    }
  }

  // 4. Direct TX messages: record timestamp to suppress opposite-direction forwarding while active
  for (uint32_t i = 0U; i < (sizeof(canfd_hyundai_tx_blocks) / sizeof(canfd_hyundai_tx_blocks[0])); i++) {
    CanfdHyundaiTxBlock *blk = &canfd_hyundai_tx_blocks[i];
    if ((blk->addr == addr) && (blk->bus == bus)) {
      ENTER_CRITICAL();
      blk->active = true;
      blk->last_tx_us = now;
      blk->last_tx_tick = safety.safety_mode_cnt;
      EXIT_CRITICAL();
      break;
    }
  }

  return false;
}

static void canfd_hyundai_mask_fallback_cluster(CANPacket_t *pkt, uint32_t now) {
  // Hardware-guarded fallback masking when host cluster templates are not yet valid
  // (startup before card TX or shutdown/park after canValid drops). Preserves all
  // genuine sensor/AEB/SCC/blockage (>=2) faults while clearing EV4 angle-control
  // LSS/DAS=1 service-warning latches (0x162) and paired amber LKA_ICON=1 (0x161).
  if ((pkt->addr == 0x162U) && (GET_LEN(pkt) == 32U)) {
    const uint8_t fault_fss = (pkt->data[26] >> 5U) & 0x7U;
    const uint8_t fault_fca = pkt->data[27] & 0x7U;
    const uint8_t fault_lss = (pkt->data[27] >> 3U) & 0x7U;
    const uint8_t fault_scc = (uint8_t)(((pkt->data[28] >> 7U) & 0x1U) | ((pkt->data[29] & 0x3U) << 1U));
    const uint8_t fault_hda = (pkt->data[29] >> 5U) & 0x7U;
    const uint8_t fault_lca = pkt->data[30] & 0x7U;
    const uint8_t fault_das = (uint8_t)(((pkt->data[30] >> 6U) & 0x3U) | ((pkt->data[31] & 0x1U) << 2U));
    const uint8_t fault_ess = (pkt->data[31] >> 1U) & 0x7U;
    const bool real_fault = (fault_fss != 0U) || (fault_fca != 0U) || (fault_scc != 0U) || (fault_ess != 0U) || (fault_lss >= 2U);

    if (real_fault) {
      canfd_hyundai_162_real_fault = true;
      canfd_hyundai_162_real_fault_us = now;
      return;
    }
    canfd_hyundai_162_real_fault = false;

    bool service_hidden = false;
    bool modified = false;
    if (fault_hda == 1U) {
      pkt->data[29] &= (uint8_t)(~(0x7U << 5U));
      service_hidden = true;
      modified = true;
    }
    if (fault_lca == 1U) {
      pkt->data[30] &= (uint8_t)(~0x7U);
      service_hidden = true;
      modified = true;
    }
    if (fault_lss == 1U) {
      pkt->data[27] &= (uint8_t)(~(0x7U << 3U));
      service_hidden = true;
      modified = true;
    }
    if (service_hidden && (fault_das == 1U)) {
      pkt->data[30] &= (uint8_t)(~(0x3U << 6U));
      pkt->data[31] &= (uint8_t)(~0x1U);
      modified = true;
    }
    const uint8_t hod_nibble = pkt->data[23] & 0xF0U;
    if ((hod_nibble == 0x50U) || (hod_nibble == 0x60U)) {
      pkt->data[23] &= 0x0FU;
      modified = true;
    }
    if (modified) {
      canfd_hyundai_update_crc(pkt);
    }
  } else if ((pkt->addr == 0x161U) && (GET_LEN(pkt) == 32U)) {
    const bool real_fault_recent = canfd_hyundai_162_real_fault &&
                                   ((now - canfd_hyundai_162_real_fault_us) < CANFD_HYUNDAI_162_FAULT_HOLD_US);
    const uint8_t fca_icon = pkt->data[3] & 0x7U;
    const uint8_t fca_alt_icon = (pkt->data[3] >> 3U) & 0x7U;
    const uint8_t lka_icon = (uint8_t)(((pkt->data[3] >> 6U) & 0x3U) | ((pkt->data[4] & 0x1U) << 2U));
    const uint8_t alerts_1 = pkt->data[16] & 0x3FU;
    const uint8_t alerts_2 = (uint8_t)(((pkt->data[16] >> 6U) & 0x3U) | ((pkt->data[17] & 0x7U) << 2U));
    if (!real_fault_recent && (fca_icon == 0U) && (fca_alt_icon == 0U) && (alerts_1 == 0U)) {
      bool modified = false;
      if (lka_icon == 1U) {
        pkt->data[3] &= (uint8_t)(~(0x3U << 6U));
        pkt->data[4] &= (uint8_t)(~0x1U);
        modified = true;
      }
      if ((alerts_2 == 1U) || (alerts_2 == 2U)) {
        pkt->data[16] &= 0x3FU;
        pkt->data[17] &= (uint8_t)(~0x7U);
        pkt->data[20] &= 0x0FU;
        pkt->data[21] &= (uint8_t)(~(0x7U << 4U));
        modified = true;
      }
      if (modified) {
        canfd_hyundai_update_crc(pkt);
      }
    }
  } else if ((pkt->addr == 0x1E0U) && (GET_LEN(pkt) == 16U)) {
    const uint8_t hda_infopu = pkt->data[4] & 0x7U;
    const uint8_t hda_lfa_sym = (uint8_t)(((pkt->data[5] >> 7U) & 0x1U) | ((pkt->data[6] & 0x1U) << 1U));
    const uint8_t hda_lfa_snd = (pkt->data[6] >> 1U) & 0x3U;
    bool modified = false;
    if ((hda_infopu == 5U) || (hda_infopu == 6U)) {
      pkt->data[4] &= (uint8_t)(~0x7U);
      modified = true;
    }
    if (hda_lfa_sym == 3U) {
      pkt->data[5] &= 0x7FU;
      pkt->data[6] &= 0xFEU;
      modified = true;
    }
    if (hda_lfa_snd != 0U) {
      pkt->data[6] &= (uint8_t)(~(0x3U << 1U));
      modified = true;
    }
    if (modified) {
      canfd_hyundai_update_crc(pkt);
    }
  } else {
  }
}

static void canfd_hyundai_mask_fallback_lfa(CANPacket_t *pkt, uint32_t now) {
  if ((pkt->addr != 0x12AU) || (GET_LEN(pkt) != 16U) || (pkt->extended != 0U)) {
    return;
  }
  if (hyundai_canfd_get_checksum(pkt) != hyundai_common_canfd_compute_checksum(pkt)) {
    return;
  }
  const bool real_fault_recent = canfd_hyundai_162_real_fault &&
                                 ((now - canfd_hyundai_162_real_fault_us) < CANFD_HYUNDAI_162_FAULT_HOLD_US);
  if (real_fault_recent) {
    return;
  }
  const uint8_t lka_ind = (uint8_t)(((pkt->data[4] >> 6U) & 0x3U) | ((pkt->data[5] & 0x1U) << 2U));
  const uint8_t lka_wrn = (pkt->data[7] >> 4U) & 0xFU;
  if ((lka_ind == 4U) || (lka_wrn == 15U)) {
    pkt->data[4] = (uint8_t)((pkt->data[4] & 0x3FU) | (1U << 6U));
    pkt->data[5] &= 0xFEU;
    pkt->data[7] &= 0x0FU;
    if (pkt->data[9] == 0x83U) {
      pkt->data[9] = 0x82U;
    }
    if (pkt->data[10] == 0x10U) {
      pkt->data[10] = 0x04U;
    }
    if (pkt->data[12] == 0x10U) {
      pkt->data[12] = 0x04U;
    }
    canfd_hyundai_update_crc(pkt);
  }
}

static int canfd_hyundai_fwd_on_rx(CANPacket_t *to_send, int bus_fwd_num) {
  if ((bus_fwd_num < 0) || !canfd_hyundai_camera_scc_active()) {
    return bus_fwd_num;
  }

  const uint8_t src_bus = to_send->bus;
  const uint32_t addr = to_send->addr;
  const uint32_t now = microsecond_timer_get();

  // 1. Overlay fresh ALT2 button request onto 0 -> 2 0x10B frames (physical driver press always wins)
  if ((addr == 0x10BU) && (src_bus == 0U) && (GET_LEN(to_send) == 16U)) {
    bool valid_crc = hyundai_canfd_get_checksum(to_send) == hyundai_common_canfd_compute_checksum(to_send);
    bool driver_pressed = (to_send->data[10] & 0x8FU) != 0U;
    uint8_t req_to_apply = 0U;
    ENTER_CRITICAL();
    canfd_hyundai_alt2_driver_pressed = driver_pressed;
    if (canfd_hyundai_alt2_driver_pressed || !valid_crc) {
      canfd_hyundai_alt2_blocked = true;
    } else if ((canfd_hyundai_alt2_req != 0U) && !canfd_hyundai_alt2_blocked) {
      if (((now - canfd_hyundai_alt2_req_us) >= 120000U) || ((now - canfd_hyundai_alt2_press_us) >= 200000U)) {
        canfd_hyundai_alt2_blocked = true;
      } else {
        req_to_apply = canfd_hyundai_alt2_req;
      }
    } else {
    }
    EXIT_CRITICAL();
    if (req_to_apply != 0U) {
      to_send->data[10] = (uint8_t)((to_send->data[10] & 0x70U) | req_to_apply);
      canfd_hyundai_update_crc(to_send);
    }
    return bus_fwd_num;
  }

  // 2. Replace 2 -> 0 cluster messages using latest host payload while preserving stock counter at byte 2
  if ((src_bus == 2U) && (bus_fwd_num == 0)) {
    for (uint32_t i = 0U; i < (sizeof(canfd_hyundai_cluster) / sizeof(canfd_hyundai_cluster[0])); i++) {
      CanfdHyundaiClusterSlot *st = &canfd_hyundai_cluster[i];
      if (st->addr == addr) {
        const bool stock_ok = (GET_LEN(to_send) == st->len) && (to_send->extended == 0U) &&
                              (hyundai_canfd_get_checksum(to_send) == hyundai_common_canfd_compute_checksum(to_send));
        bool used_host = false;
        ENTER_CRITICAL();
        if (st->valid) {
          if (((now - st->updated_us) >= CANFD_HYUNDAI_CLUSTER_MAX_AGE_US) || !stock_ok) {
            st->valid = false;
          } else {
            uint8_t stock_counter = to_send->data[2];
            for (uint32_t b = 0U; b < st->len; b++) {
              to_send->data[b] = st->data[b];
            }
            to_send->data[2] = stock_counter;
            canfd_hyundai_update_crc(to_send);
            used_host = true;
          }
        }
        if (!used_host && stock_ok) {
          canfd_hyundai_mask_fallback_cluster(to_send, now);
        }
        EXIT_CRITICAL();
        return 0;
      }
    }
  }

  // 3. Pop RX-paced control FIFO and preserve stock rolling counter
  for (uint32_t i = 0U; i < (sizeof(canfd_hyundai_bfwd) / sizeof(canfd_hyundai_bfwd[0])); i++) {
    CanfdHyundaiBufferedFwd *bfwd = &canfd_hyundai_bfwd[i];
    if ((bfwd->addr == addr) && ((int)bfwd->dst_bus == bus_fwd_num)) {
      CANPacket_t buffered_pkt;
      bool use_buffered = false;
      ENTER_CRITICAL();
      if (bfwd->started && (bfwd->count > 0U)) {
        canfd_hyundai_copy_pkt(&buffered_pkt, &bfwd->q[bfwd->head]);
        bfwd->head = (uint8_t)((bfwd->head + 1U) % CANFD_HYUNDAI_BFWD_MAX_QUEUE);
        bfwd->count -= 1U;
        canfd_hyundai_copy_pkt(&bfwd->last_pkt, &buffered_pkt);
        bfwd->has_last_pkt = true;
        bfwd->reuse_left = CANFD_HYUNDAI_BFWD_REUSE_MAX;
        if (bfwd->count == 0U) {
          bfwd->started = false;
        }
        use_buffered = true;
      } else if (bfwd->has_last_pkt && (bfwd->reuse_left > 0U)) {
        canfd_hyundai_copy_pkt(&buffered_pkt, &bfwd->last_pkt);
        bfwd->reuse_left -= 1U;
        use_buffered = true;
      } else {
      }
      EXIT_CRITICAL();

      if (use_buffered) {
        uint8_t stock_counter = hyundai_canfd_get_counter(to_send);
        canfd_hyundai_copy_pkt(to_send, &buffered_pkt);
        canfd_hyundai_set_counter_and_crc(to_send, stock_counter);
      } else if ((src_bus == 2U) && (bus_fwd_num == 0) && (addr == 0x12AU)) {
        ENTER_CRITICAL();
        canfd_hyundai_mask_fallback_lfa(to_send, now);
        EXIT_CRITICAL();
      } else {
      }
      return bus_fwd_num;
    }
  }

  // 4. Block raw passthrough for direct-TX messages while host TX is active (and 0 -> 2 0x4B9)
  if ((src_bus == 0U) && (addr == 0x4B9U)) {
    return -1;
  }
  for (uint32_t i = 0U; i < (sizeof(canfd_hyundai_tx_blocks) / sizeof(canfd_hyundai_tx_blocks[0])); i++) {
    CanfdHyundaiTxBlock *blk = &canfd_hyundai_tx_blocks[i];
    if ((blk->addr == addr) && ((int)blk->bus == bus_fwd_num)) {
      bool blocked = false;
      ENTER_CRITICAL();
      if (blk->active && (((safety.safety_mode_cnt - blk->last_tx_tick) > 2U) ||
                          ((now - blk->last_tx_us) >= blk->timeout_us))) {
        blk->active = false;
      }
      blocked = blk->active;
      EXIT_CRITICAL();
      if (blocked) {
        return -1;
      }
    }
  }

  return bus_fwd_num;
}

static bool canfd_hyundai_spas_piggyback_on_rx(const CANPacket_t *rx_pkt, CANPacket_t *out_pkt) {
  if (!canfd_hyundai_camera_scc_active() || !safety_setup.hyundai_canfd_blinker_kick) {
    return false;
  }
  if ((rx_pkt->bus != 0U) || (rx_pkt->extended != 0U)) {
    return false;
  }

  const uint32_t addr = rx_pkt->addr;
  if ((addr != 0x165U) && (addr != 0x16AU)) {
    return false;
  }

  for (uint32_t i = 0U; i < (sizeof(canfd_hyundai_spas_pb) / sizeof(canfd_hyundai_spas_pb[0])); i++) {
    CanfdHyundaiSpasPiggyback *pb = &canfd_hyundai_spas_pb[i];
    if (pb->addr == addr) {
      if ((GET_LEN(rx_pkt) != pb->len) ||
          (hyundai_canfd_get_checksum(rx_pkt) != hyundai_common_canfd_compute_checksum(rx_pkt))) {
        return false;
      }
      const uint32_t now = microsecond_timer_get();
      bool emit = false;
      uint8_t step = 1U;
      ENTER_CRITICAL();
      pb->stock_seen = true;
      pb->stock_us = now;
      if (pb->held) {
        if ((now - pb->held_us) < CANFD_HYUNDAI_SPAS_HOLD_US) {
          canfd_hyundai_copy_pkt(out_pkt, &pb->pkt);
          emit = true;
          if (addr == 0x16AU) {
            uint8_t blink = (uint8_t)(out_pkt->data[16] >> 5U);
            if (blink == 1U) {
              canfd_hyundai_spas2_trail = true;
              canfd_hyundai_spas2_trail_us = now;
            } else if ((blink != 0U) || ((now - canfd_hyundai_spas2_trail_us) >= 120000U)) {
              canfd_hyundai_spas2_trail = false;
            } else {
            }
            // Hazard (1) trails stock counter (stock - 1) so stock 0 frames don't cause 10 Hz flicker;
            // turn signals (3/4) continue stock + 1.
            step = canfd_hyundai_spas2_trail ? 255U : 1U;
          }
        }
        pb->held = false;
      }
      EXIT_CRITICAL();
      if (emit) {
        out_pkt->fd = rx_pkt->fd;
        out_pkt->bus = 0U;
        out_pkt->extended = 0U;
        out_pkt->returned = 0U;
        out_pkt->rejected = 0U;
        out_pkt->data[2] = (uint8_t)(rx_pkt->data[2] + step);
        canfd_hyundai_update_crc(out_pkt);
        return true;
      }
      return false;
    }
  }
  return false;
}

#endif  // PANDA_BODY

#endif  // BOARD_CANFD_HYUNDAI_FWD_H
