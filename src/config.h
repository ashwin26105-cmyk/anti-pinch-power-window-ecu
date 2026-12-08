#ifndef CONFIG_H
#define CONFIG_H

/*
 * Pin map (TM4C123G LaunchPad)
 *
 *  PB6  M0PWM0  H-bridge enable (PWM, 20 kHz)
 *  PB0          H-bridge IN1
 *  PB1          H-bridge IN2
 *  PE3  AIN0    current-sense amplifier output
 *  PF4  SW1     hold to close (UP)
 *  PF0  SW2     hold to open (DOWN)
 *  PF1          red LED, pinch / fault
 *  PB4  CAN0RX
 *  PB5  CAN0TX
 */

/* PWM: 40 MHz / 8 = 5 MHz, 5 MHz / 250 = 20 kHz */
#define PWM_PERIOD          250u
#define DUTY_RUN            80u     /* % duty, normal travel        */
#define DUTY_REVERSE        100u    /* % duty, backing off a pinch  */

/* Current sense: 0.05 ohm shunt, gain 20 -> 1 V/A, so mV == mA */
#define ADC_REF_MV          3300u
#define ADC_FULL_SCALE      4095u

/* Anti-pinch */
#define STALL_MA            1500u   /* filtered current treated as a pinch      */
#define OVERCURRENT_MA      3000u   /* hard limit in any moving state           */
#define INRUSH_BLANK_MS     150u    /* ignore the start-up current spike        */
#define PINCH_CONFIRM_MS    5u      /* consecutive 1 ms samples above STALL_MA  */
#define BRAKE_MS            5u      /* motor off before changing direction      */
#define REVERSE_MS          400u    /* back-off time after a pinch              */
#define MAX_RUN_MS          5000u   /* travel timeout                           */
#define FILTER_LEN          8u      /* moving average length, power of 2        */

#define DEBOUNCE_MS         20u

/* CAN, 500 kbit/s */
#define CAN_BITRATE         500000u
#define CAN_ID_STATUS       0x200u
#define CAN_ID_FAULT        0x201u
#define STATUS_PERIOD_MS    100u

#endif
