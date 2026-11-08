# Self-Balancing Autonomous Bicycle (STM32)

**National University Smart Car Competition (2024) — National 3rd Prize**

Team captain of a 3-person team · Bare-metal C firmware on **STM32F407**

Firmware for a two-wheeled bicycle that balances itself while driving. A cascaded PID controller keeps the bike upright using IMU feedback, while a steering command from the vision board turns the front-wheel servo.

## Control architecture

```mermaid
flowchart LR
    TS[Target speed] --> SP[Speed PID] -- target tilt angle --> AP[Angle PID] -- target angular rate --> RP[Angular-rate PID] --> PWM[Motor PWM]
    ENC[Quadrature encoder] -. speed .-> SP
    IMU[IMU over UART + DMA<br/>low-pass filtered] -. tilt angle .-> AP
    IMU -. gyro rate .-> RP
    VIS[Vision board over UART] --> SERVO[Steering servo PWM]
```

All control runs inside a **1 kHz timer interrupt** with multi-rate scheduling: the inner angular-rate loop every 3 ms, the angle loop every 11 ms and the speed loop every 76 ms. The main loop is empty.

## Implementation details

| Part | Implementation |
| --- | --- |
| MCU | STM32F407ZG @ 168 MHz, configured with STM32CubeMX (HAL), built in Keil MDK |
| Control | Positional PID with integral clamping (`PID_Realize`), incremental PID (`PID_Increase`), output limiting (`range_protect`) |
| Sensing | IMU attitude and gyro read over USART3 at 460.8 kbaud with DMA; tilt angle passed through a first-order low-pass filter (fc = 2 Hz) |
| Speed feedback | Quadrature encoders in timer encoder mode (TIM2 / TIM4) |
| Actuation | Motor PWM on TIM3, steering servo PWM on TIM13 |
| Safety | Motor output cut if measured speed exceeds a hard limit |

## Results

- Sustained stable balancing throughout competition runs
- National 3rd Prize

## Repository layout

```
Core/          application code (main.c, stm32f4xx_it.c, tim/usart/dma setup)
Drivers/       STM32 HAL and CMSIS
MDK-ARM/       Keil project
BGbike(1).ioc  STM32CubeMX configuration
```

## Tech stack

C · STM32F4 · STM32CubeMX / HAL · Keil MDK · PID control · UART / DMA · timers, PWM, encoders
