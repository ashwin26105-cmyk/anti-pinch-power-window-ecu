#ifndef WINDOW_CTRL_H
#define WINDOW_CTRL_H

#include <stdint.h>
#include <stdbool.h>

typedef enum {
    ST_IDLE = 0,
    ST_UP,
    ST_DOWN,
    ST_BRAKE,
    ST_REVERSE,
    ST_FAULT
} win_state_t;

typedef enum {
    REQ_NONE = 0,
    REQ_UP,
    REQ_DOWN
} win_req_t;

typedef enum {
    FAULT_NONE = 0,
    FAULT_PINCH,
    FAULT_OVERCURRENT,
    FAULT_TIMEOUT
} win_fault_t;

/* Starts the 1 ms timer-triggered ADC; control runs in its interrupt */
void        window_ctrl_init(void);

void        window_set_request(win_req_t req);
win_state_t window_state(void);
uint32_t    window_current_mA(void);
uint32_t    window_ms(void);

/* Returns true once per fault event, with the code and peak current */
bool        window_take_fault(win_fault_t *code, uint32_t *peak_mA);

#endif
