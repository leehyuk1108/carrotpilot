#pragma once

// Optional E-CAN cluster display. Independently check the 0x45 gear
// layout, then allow just one left/right response per fresh idle packet.
const int HYUNDAI_PARAM_CANFD_REVERSE_BVM = 1024;
typedef struct {
  bool enabled;
  bool reverse;
  bool idle;
  bool pending;
  bool sent;
  uint32_t reverse_us;
  uint32_t gear_us;
  uint32_t idle_us;
  uint32_t sent_us;
} HyundaiReverseBvm;
static HyundaiReverseBvm hyundai_bvm;

static void hyundai_bvm_rx(const CANPacket_t *pkt, uint32_t now) {
  int addr = GET_ADDR(pkt);
  if ((addr == 0x45) || (addr == 0x40)) {
    bool reverse = false;
    if (addr == 0x45) {
      reverse = !pkt->extended && (GET_LEN(pkt) == 24U) && ((GET_BYTE(pkt, 5) & 0x70U) == 0x70U);
    } else {
      reverse = !pkt->extended && (GET_LEN(pkt) == 32U) && ((GET_BYTE(pkt, 4) & 0x07U) == 0x07U);
    }
    if (!reverse || !hyundai_bvm.reverse || (get_ts_elapsed(now, hyundai_bvm.gear_us) > 50000U)) {
      hyundai_bvm.reverse_us = now;
      hyundai_bvm.pending = false;
    }
    hyundai_bvm.gear_us = now;
    hyundai_bvm.reverse = reverse;
  } else if (addr == 0x400) {
    bool idle = !pkt->extended && (GET_LEN(pkt) == 8U) && (GET_BYTES(pkt, 0, 4) == 0U) && (GET_BYTES(pkt, 4, 4) == 0U);
    uint32_t elapsed = get_ts_elapsed(now, hyundai_bvm.idle_us);
    hyundai_bvm.pending = idle && hyundai_bvm.idle && (elapsed >= 150000U) && (elapsed <= 250000U);
    hyundai_bvm.idle = idle;
    hyundai_bvm.idle_us = now;
  } else {
    // Not part of the display protocol.
  }
}

static bool hyundai_bvm_tx(const CANPacket_t *pkt, uint32_t now) {
  if (!hyundai_bvm.enabled || !hyundai_bvm.reverse || !hyundai_bvm.pending ||
      (get_ts_elapsed(now, hyundai_bvm.gear_us) > 50000U) || (get_ts_elapsed(now, hyundai_bvm.reverse_us) < 100000U) ||
      (get_ts_elapsed(now, hyundai_bvm.idle_us) > 50000U) ||
      (hyundai_bvm.sent && (get_ts_elapsed(now, hyundai_bvm.sent_us) < 180000U)) ||
      pkt->extended || (GET_BUS(pkt) != 0) || (GET_LEN(pkt) != 8U) || (GET_BYTES(pkt, 0, 4) != 0U)) {
    return false;
  }
  uint32_t view = GET_BYTES(pkt, 4, 4);
  return (view == 3U) || (view == 6U);
}
