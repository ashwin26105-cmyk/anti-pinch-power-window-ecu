#include <stdint.h>
#include <stdbool.h>
#include "inc/hw_memmap.h"
#include "driverlib/sysctl.h"
#include "driverlib/gpio.h"
#include "driverlib/pin_map.h"
#include "driverlib/pwm.h"
#include "config.h"
#include "motor.h"

void motor_init(void)
{
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOB);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_PWM0);
    while (!SysCtlPeripheralReady(SYSCTL_PERIPH_GPIOB)) { }
    while (!SysCtlPeripheralReady(SYSCTL_PERIPH_PWM0)) { }

    /* Direction pins */
    GPIOPinTypeGPIOOutput(GPIO_PORTB_BASE, GPIO_PIN_0 | GPIO_PIN_1);
    GPIOPinWrite(GPIO_PORTB_BASE, GPIO_PIN_0 | GPIO_PIN_1, 0);

    /* PWM on PB6 */
    SysCtlPWMClockSet(SYSCTL_PWMDIV_8);
    GPIOPinConfigure(GPIO_PB6_M0PWM0);
    GPIOPinTypePWM(GPIO_PORTB_BASE, GPIO_PIN_6);

    PWMGenConfigure(PWM0_BASE, PWM_GEN_0, PWM_GEN_MODE_DOWN | PWM_GEN_MODE_NO_SYNC);
    PWMGenPeriodSet(PWM0_BASE, PWM_GEN_0, PWM_PERIOD);
    PWMPulseWidthSet(PWM0_BASE, PWM_OUT_0, 1u);
    PWMOutputState(PWM0_BASE, PWM_OUT_0_BIT, false);
    PWMGenEnable(PWM0_BASE, PWM_GEN_0);
}

void motor_drive(int dir, uint32_t duty)
{
    uint32_t width;

    if (dir == MOTOR_OFF || duty == 0u) {
        /* Disable the output rather than writing width 0, which glitches */
        PWMOutputState(PWM0_BASE, PWM_OUT_0_BIT, false);
        GPIOPinWrite(GPIO_PORTB_BASE, GPIO_PIN_0 | GPIO_PIN_1, 0);
        return;
    }

    GPIOPinWrite(GPIO_PORTB_BASE, GPIO_PIN_0 | GPIO_PIN_1,
                 (dir == MOTOR_UP) ? GPIO_PIN_0 : GPIO_PIN_1);

    width = (PWM_PERIOD * duty) / 100u;
    if (width >= PWM_PERIOD) {
        width = PWM_PERIOD - 1u;
    }
    PWMPulseWidthSet(PWM0_BASE, PWM_OUT_0, width);
    PWMOutputState(PWM0_BASE, PWM_OUT_0_BIT, true);
}
