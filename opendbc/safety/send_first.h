#pragma once

#include <stdbool.h>

#include "opendbc/safety/can.h"
#include "opendbc/safety/declarations.h"

// WhiskersPilot: sends one of panda's own messages before everything that waits for this bus. On the drive of 2027-01-01 one in seven of panda's answers to
// 0x366 waited behind openpilot's messages, for up to 3 ms, and the power steering heard the real speed for that long. What openpilot has queued comes right
// after it, in its own order. What the CAN controller already holds (one message) still goes first.
// The queue is panda's (board/drivers/can_common.h). Where there is none, as in this repository's tests, it is the usual can_send.
static void can_send_first(CANPacket_t *to_push, uint8_t bus_number) {
#ifdef BOARD_DRIVERS_DRIVERS_H
  bool queued = false;
  if (bus_number < PANDA_CAN_CNT) {
    can_ring *q = can_queues[bus_number];
    ENTER_CRITICAL();
    const uint32_t front = (q->r_ptr == 0U) ? (q->fifo_size - 1U) : (q->r_ptr - 1U);
    if (front != q->w_ptr) {  // one place stays empty, or a full queue would look like an empty one
      q->elems[front] = *to_push;
      q->r_ptr = front;
      queued = true;
    }
    EXIT_CRITICAL();
  }
  if (queued) {
    process_can(CAN_NUM_FROM_BUS_NUM(bus_number));
  } else {
    can_send(to_push, bus_number, true);  // it counts what didn't fit
  }
#else
  can_send(to_push, bus_number, true);
#endif
}
