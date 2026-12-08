#ifndef CAN_COMM_H
#define CAN_COMM_H

#include <stdint.h>
#include <stdbool.h>

/* CAN0 on PB4/PB5, 500 kbit/s. Loopback test mode if loopback = true. */
void     can_comm_init(bool loopback);

/* 0x200: [state, fault_latched, current_lo, current_hi] */
void     can_send_status(uint8_t state, bool fault_latched, uint32_t current_mA);

/* 0x201: [fault_code, peak_lo, peak_hi] */
void     can_send_fault(uint8_t code, uint32_t peak_mA);

/* Reads back frames in loopback mode; call from the main loop */
void     can_poll_rx(void);
uint32_t can_rx_count(void);

#endif
