/*
 * Anti-pinch power-window ECU, TM4C123GH6PM @ 40 MHz.
 *
 * Motor control and the pinch check run in the 1 ms ADC interrupt
 * (window_ctrl.c). The main loop only handles buttons and CAN.
 */
#include <stdint.h>
#include <stdbool.h>
#include "inc/hw_memmap.h"
#include "inc/hw_types.h"
#include "inc/hw_gpio.h"
#include "driverlib/sysctl.h"
#include "driverlib/gpio.h"
#include "driverlib/interrupt.h"
#include "config.h"
#include "motor.h"
#include "window_ctrl.h"
#include "can_comm.h"

#define CAN_LOOPBACK  true

static void buttons_init(void)
{
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOF);
    while (!SysCtlPeripheralReady(SYSCTL_PERIPH_GPIOF)) { }

    /* PF0 is an NMI pin and locked by default */
    HWREG(GPIO_PORTF_BASE + GPIO_O_LOCK) = GPIO_LOCK_KEY;
    HWREG(GPIO_PORTF_BASE + GPIO_O_CR)  |= GPIO_PIN_0;
    HWREG(GPIO_PORTF_BASE + GPIO_O_LOCK) = 0;

    GPIOPinTypeGPIOInput(GPIO_PORTF_BASE, GPIO_PIN_0 | GPIO_PIN_4);
    GPIOPadConfigSet(GPIO_PORTF_BASE, GPIO_PIN_0 | GPIO_PIN_4,
                     GPIO_STRENGTH_2MA, GPIO_PIN_TYPE_STD_WPU);
}

static win_req_t read_buttons(void)
{
    uint32_t pins = GPIOPinRead(GPIO_PORTF_BASE, GPIO_PIN_0 | GPIO_PIN_4);
    bool up   = (pins & GPIO_PIN_4) == 0u;   /* SW1, active low */
    bool down = (pins & GPIO_PIN_0) == 0u;   /* SW2, active low */

    if (up && !down) { return REQ_UP; }
    if (down && !up) { return REQ_DOWN; }
    return REQ_NONE;
}

int main(void)
{
    uint32_t    last_status = 0u;
    uint32_t    db_start    = 0u;
    win_req_t   last_raw    = REQ_NONE;
    win_req_t   raw;
    win_fault_t fault;
    uint32_t    peak;
    win_state_t st;

    /* 16 MHz crystal, PLL -> 40 MHz */
    SysCtlClockSet(SYSCTL_SYSDIV_5 | SYSCTL_USE_PLL | SYSCTL_XTAL_16MHZ | SYSCTL_OSC_MAIN);

    buttons_init();
    motor_init();
    can_comm_init(CAN_LOOPBACK);
    window_ctrl_init();
    IntMasterEnable();

    for (;;) {
        /* Button must be stable for DEBOUNCE_MS before it counts */
        raw = read_buttons();
        if (raw != last_raw) {
            last_raw = raw;
            db_start = window_ms();
        } else if ((window_ms() - db_start) >= DEBOUNCE_MS) {
            window_set_request(raw);
        }

        if ((window_ms() - last_status) >= STATUS_PERIOD_MS) {
            last_status += STATUS_PERIOD_MS;
            st = window_state();
            can_send_status((uint8_t)st, st == ST_FAULT, window_current_mA());
        }

        if (window_take_fault(&fault, &peak)) {
            can_send_fault((uint8_t)fault, peak);
        }

        can_poll_rx();
    }
}
