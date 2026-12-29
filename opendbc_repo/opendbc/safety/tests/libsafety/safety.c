#include <stdbool.h>

#ifndef SAFETY_TEST_RECORDS_CAN_SEND  // gm_sdgm.c has its own, and forwards whole packets
bool safety_tx_buffered_for_fwd = false;
#endif

#include "fake_stm.h"
#include "can.h"

//int safety_tx_hook(CANPacket_t *to_send) { return 1; }

#include "faults.h"
#ifdef SAFETY_TEST_RECORDS_CAN_SEND
#include "safety.h"
#else
#define safety_fwd_hook safety_fwd_hook_packet
#include "safety.h"
#undef safety_fwd_hook

// Python's legacy forwarding tests pass a bus/address rather than a packet.
int safety_fwd_hook(int bus_num, int addr) {
  CANPacket_t packet = {.bus = bus_num, .addr = addr, .data_len_code = 8U};
  return safety_fwd_hook_packet(&packet);
}
#endif

#include "drivers/can_common.h"

#ifndef SAFETY_TEST_RECORDS_CAN_SEND
// The CAN driver is not part of this harness. Safety modes that transmit from a hook (the GM Bolt ACC with pedal
// regen paddle) get a no-op here; gm_sdgm.c defines a recording one.
void can_send(CANPacket_t *to_push, uint8_t bus_number, bool skip_tx_hook) {
  (void)to_push;
  (void)bus_number;
  (void)skip_tx_hook;
}
#endif

// libsafety stuff
#include "safety_helpers.h"
