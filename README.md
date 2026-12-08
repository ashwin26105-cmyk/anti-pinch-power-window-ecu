# Automotive Anti-Pinch Power-Window ECU

Bare-metal firmware for a car power-window controller on the TM4C123G (ARM Cortex-M4). It drives the window motor through an H-bridge with PWM, measures motor current through a shunt resistor, reverses the motor when it detects a pinch, and reports status and faults over CAN 2.0.

No RTOS. The time-critical work runs in a 1 ms interrupt and the main loop handles buttons and CAN.

## Hardware

- TM4C123G LaunchPad (TM4C123GH6PM, 40 MHz)
- H-bridge module and a DC motor on a test rig
- 0.05 Ω shunt in the motor return path with a gain-20 current-sense amplifier (1 V/A into the ADC)
- On-board SW1/SW2 as window up/down

| Pin | Function |
|-----|----------|
| PB6 (M0PWM0) | H-bridge enable, 20 kHz PWM |
| PB0 / PB1 | H-bridge IN1 / IN2 (direction) |
| PE3 (AIN0) | Current-sense amplifier output |
| PF4 (SW1) | Hold to close |
| PF0 (SW2) | Hold to open |
| PF1 | Red LED, pinch / fault |
| PB4 / PB5 | CAN0 RX / TX |

## How it works

Timer0A triggers an ADC conversion every 1 ms. The ADC interrupt:

1. Averages the last 8 samples (on top of 8x hardware oversampling) and converts to mA.
2. Runs the window state machine.
3. While closing, checks for a pinch: the filtered current has to stay above `STALL_MA` for 5 consecutive samples. The first 150 ms after the motor starts are ignored so the inrush spike doesn't trip it.

On a pinch the motor is switched off at once, held off for 5 ms, then driven in reverse for 400 ms. The window then stays stopped until the button is released.

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> UP: SW1 held
    IDLE --> DOWN: SW2 held
    UP --> IDLE: released
    DOWN --> IDLE: released
    UP --> BRAKE: current > STALL_MA for 5 ms
    BRAKE --> REVERSE: 5 ms
    REVERSE --> FAULT: 400 ms
    UP --> FAULT: overcurrent / timeout
    DOWN --> FAULT: overcurrent / timeout
    FAULT --> IDLE: buttons released
```

### Reaction time

| Stage | Time |
|-------|------|
| Moving average catching up to the stall current | up to ~8 ms (depends on how far above threshold the stall current is) |
| Confirmation (5 samples over threshold) | 5 ms |
| Brake before reversing | 5 ms |

So the motor is reversing well within 20 ms of the window hitting an obstruction. The threshold and filter length trade reaction time against false trips, and both are in `src/config.h`.

## CAN

500 kbit/s, standard IDs. The full definition is in `can/window_ecu.dbc`.

| ID | Name | Period | Data |
|----|------|--------|------|
| 0x200 | WINDOW_STATUS | 100 ms | state, fault latched, motor current (mA, 16-bit LE) |
| 0x201 | WINDOW_FAULT | on event | fault code, peak current (mA, 16-bit LE) |

Fault codes: 1 = pinch, 2 = overcurrent, 3 = travel timeout.

By default the CAN controller runs in loopback test mode (`CAN_LOOPBACK` in `main.c`), so frames are checked on the board without a transceiver. `can_poll_rx()` reads them back into a receive object, and the received count and last ID can be watched in the debugger. Set `CAN_LOOPBACK` to `false` to use a real bus with a transceiver on PB4/PB5.

## Code layout

```
src/
  main.c          clock setup, buttons, CAN scheduling
  config.h        pins and all tuning values
  window_ctrl.c   1 ms ADC ISR, filter, state machine, anti-pinch
  motor.c         PWM + direction control
  can_comm.c      CAN init, status/fault frames, loopback read-back
can/
  window_ecu.dbc  CAN message definitions
```

## Building (Keil µVision)

1. Create a project for TM4C123GH6PM and let it add `startup_TM4C123.s`.
2. Add the files in `src/`.
3. Add the TivaWare root folder to the include path and link `driverlib/rvmdk/driverlib.lib`.
4. Defines: `PART_TM4C123GH6PM`, `TARGET_IS_TM4C123_RB1`.
5. Flash with the Stellaris ICDI debugger.

The ADC handler is named `ADC0SS3_Handler` to match the Keil startup file. With TivaWare's `startup_rvmdk.S`, put it in the vector table at the ADC0 sequence 3 slot.

## Tuning

Values in `config.h` that depend on the motor and mechanism:

- `STALL_MA`: set between normal running current and stall current.
- `INRUSH_BLANK_MS`: long enough to cover the start-up spike.
- `PINCH_CONFIRM_MS`: higher gives fewer false trips but a slower reaction.
