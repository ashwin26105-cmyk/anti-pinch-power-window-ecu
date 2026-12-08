/*
 * Window control and anti-pinch.
 *
 * Timer0A triggers an ADC sample of the motor current every 1 ms. The ADC
 * interrupt filters the current and runs the state machine, so the pinch
 * check has fixed timing: 5 ms to confirm the stall plus 5 ms brake, and
 * the motor is reversing about 10 ms after the obstruction.
 */
#include <stdint.h>
#include <stdbool.h>
#include "inc/hw_memmap.h"
#include "inc/hw_ints.h"
#include "driverlib/sysctl.h"
#include "driverlib/gpio.h"
#include "driverlib/adc.h"
#include "driverlib/timer.h"
#include "driverlib/interrupt.h"
#include "config.h"
#include "motor.h"
#include "window_ctrl.h"

static volatile uint32_t    g_ms;
static volatile win_req_t   g_req = REQ_NONE;
static volatile win_state_t g_state = ST_IDLE;
static volatile uint32_t    g_current_mA;
static volatile win_fault_t g_fault_event = FAULT_NONE;
static volatile uint32_t    g_fault_peak_mA;

static uint32_t s_t_state;   /* ms in current state            */
static uint32_t s_over_cnt;  /* samples in a row over STALL_MA */

static void led_fault(bool on)
{
    GPIOPinWrite(GPIO_PORTF_BASE, GPIO_PIN_1, on ? GPIO_PIN_1 : 0);
}

static void set_state(win_state_t s)
{
    g_state    = s;
    s_t_state  = 0u;
    s_over_cnt = 0u;
}

static void raise_fault(win_fault_t f, uint32_t mA)
{
    g_fault_peak_mA = mA;
    g_fault_event   = f;
    led_fault(true);
}

/* Name matches the vector in Keil's startup_TM4C123.s */
void ADC0SS3_Handler(void)
{
    static uint16_t buf[FILTER_LEN];
    static uint32_t idx;
    static uint32_t sum;
    uint32_t raw;
    uint32_t mA;
    win_req_t req;

    ADCIntClear(ADC0_BASE, 3);
    ADCSequenceDataGet(ADC0_BASE, 3, &raw);
    g_ms++;
    s_t_state++;

    /* Moving average */
    sum -= buf[idx];
    buf[idx] = (uint16_t)raw;
    sum += raw;
    idx = (idx + 1u) & (FILTER_LEN - 1u);

    mA = ((sum / FILTER_LEN) * ADC_REF_MV) / ADC_FULL_SCALE;
    g_current_mA = mA;

    req = g_req;

    /* Hard overcurrent, any moving state, after the inrush window */
    if ((g_state == ST_UP || g_state == ST_DOWN || g_state == ST_REVERSE) &&
        s_t_state >= INRUSH_BLANK_MS && mA > OVERCURRENT_MA) {
        motor_drive(MOTOR_OFF, 0u);
        raise_fault(FAULT_OVERCURRENT, mA);
        set_state(ST_FAULT);
        return;
    }

    switch (g_state) {
    case ST_IDLE:
        if (req == REQ_UP) {
            motor_drive(MOTOR_UP, DUTY_RUN);
            set_state(ST_UP);
        } else if (req == REQ_DOWN) {
            motor_drive(MOTOR_DOWN, DUTY_RUN);
            set_state(ST_DOWN);
        }
        break;

    case ST_UP:                                 /* closing, anti-pinch active */
        if (req != REQ_UP) {
            motor_drive(MOTOR_OFF, 0u);
            set_state(ST_IDLE);
        } else if (s_t_state >= MAX_RUN_MS) {
            motor_drive(MOTOR_OFF, 0u);
            raise_fault(FAULT_TIMEOUT, mA);
            set_state(ST_FAULT);
        } else if (s_t_state >= INRUSH_BLANK_MS) {
            s_over_cnt = (mA > STALL_MA) ? (s_over_cnt + 1u) : 0u;
            if (s_over_cnt >= PINCH_CONFIRM_MS) {
                motor_drive(MOTOR_OFF, 0u);
                raise_fault(FAULT_PINCH, mA);
                set_state(ST_BRAKE);
            }
        }
        break;

    case ST_DOWN:                               /* opening, no anti-pinch */
        if (req != REQ_DOWN) {
            motor_drive(MOTOR_OFF, 0u);
            set_state(ST_IDLE);
        } else if (s_t_state >= MAX_RUN_MS) {
            motor_drive(MOTOR_OFF, 0u);
            raise_fault(FAULT_TIMEOUT, mA);
            set_state(ST_FAULT);
        }
        break;

    case ST_BRAKE:
        if (s_t_state >= BRAKE_MS) {
            motor_drive(MOTOR_DOWN, DUTY_REVERSE);
            set_state(ST_REVERSE);
        }
        break;

    case ST_REVERSE:
        if (s_t_state >= REVERSE_MS) {
            motor_drive(MOTOR_OFF, 0u);
            set_state(ST_FAULT);
        }
        break;

    case ST_FAULT:                              /* hold until button released */
    default:
        motor_drive(MOTOR_OFF, 0u);
        if (req == REQ_NONE) {
            led_fault(false);
            set_state(ST_IDLE);
        }
        break;
    }
}

void window_ctrl_init(void)
{
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOE);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOF);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_ADC0);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_TIMER0);
    while (!SysCtlPeripheralReady(SYSCTL_PERIPH_GPIOE)) { }
    while (!SysCtlPeripheralReady(SYSCTL_PERIPH_GPIOF)) { }
    while (!SysCtlPeripheralReady(SYSCTL_PERIPH_ADC0)) { }
    while (!SysCtlPeripheralReady(SYSCTL_PERIPH_TIMER0)) { }

    GPIOPinTypeGPIOOutput(GPIO_PORTF_BASE, GPIO_PIN_1);
    led_fault(false);

    /* AIN0 on PE3, 8x hardware averaging */
    GPIOPinTypeADC(GPIO_PORTE_BASE, GPIO_PIN_3);
    ADCHardwareOversampleConfigure(ADC0_BASE, 8);
    ADCSequenceConfigure(ADC0_BASE, 3, ADC_TRIGGER_TIMER, 0);
    ADCSequenceStepConfigure(ADC0_BASE, 3, 0, ADC_CTL_CH0 | ADC_CTL_IE | ADC_CTL_END);
    ADCSequenceEnable(ADC0_BASE, 3);
    ADCIntClear(ADC0_BASE, 3);
    ADCIntEnable(ADC0_BASE, 3);
    IntEnable(INT_ADC0SS3);

    /* Timer0A at 1 kHz triggers the ADC */
    TimerConfigure(TIMER0_BASE, TIMER_CFG_PERIODIC);
    TimerLoadSet(TIMER0_BASE, TIMER_A, SysCtlClockGet() / 1000u - 1u);
    TimerControlTrigger(TIMER0_BASE, TIMER_A, true);
    TimerEnable(TIMER0_BASE, TIMER_A);
}

void window_set_request(win_req_t req)
{
    g_req = req;
}

win_state_t window_state(void)
{
    return g_state;
}

uint32_t window_current_mA(void)
{
    return g_current_mA;
}

uint32_t window_ms(void)
{
    return g_ms;
}

bool window_take_fault(win_fault_t *code, uint32_t *peak_mA)
{
    win_fault_t f;

    IntMasterDisable();
    f        = g_fault_event;
    *peak_mA = g_fault_peak_mA;
    g_fault_event = FAULT_NONE;
    IntMasterEnable();

    *code = f;
    return (f != FAULT_NONE);
}
