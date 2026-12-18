# Self-Balancing Autonomous Bicycle (STM32)

**National University Smart Car Competition (2024) — National 3rd Prize**

Team captain of a 3-person team · Bare-metal C firmware on **STM32F407**

Firmware for a two-wheeled bicycle that balances itself while driving. A cascaded PID controller keeps the bike upright using IMU feedback, while a steering command from the vision board turns the front-wheel servo.

## Control architecture

```mermaid
flowchart LR
    TS[Target speed] --> SP[Speed PID] -- target tilt angle --> AP[Angle PID] -- target angular rate --> RP[Angular-rate PID] --> PWM[Motor PWM]
    ENC[Quadrature encoder] -. speed .-> SP
    IMU[IMU over UART<br/>low-pass filtered] -. tilt angle .-> AP
    IMU -. gyro rate .-> RP
    VIS[Vision board over UART] --> SERVO[Steering servo PWM]
```

All control runs inside a **1 kHz timer interrupt** with multi-rate scheduling: the inner angular-rate loop every 3 ms, the angle loop every 11 ms and the speed loop every 76 ms. The main loop is empty.

## Implementation details

| Part | Implementation |
| --- | --- |
| MCU | STM32F407ZG @ 168 MHz, configured with STM32CubeMX (HAL), built in Keil MDK |
| Control | Positional PID with integral clamping (`PID_Realize`), incremental PID (`PID_Increase`), output limiting (`range_protect`) |
| Sensing | IMU attitude and gyro read over USART3 at 460.8 kbaud, byte by byte in the receive interrupt (a DMA stream is configured in CubeMX but not used), decoded with the vendor's `ch_serial` parser; tilt angle passed through a first-order low-pass filter (designed for fc = 2 Hz, see Known issues) |
| Speed feedback | Quadrature encoder in timer encoder mode (TIM4) |
| Actuation | Motor PWM on TIM3, steering servo PWM on TIM13 |
| Safety | Motor output cut if measured speed exceeds a hard limit |

## Results

- Sustained stable balancing throughout competition runs
- National 3rd Prize

## Known issues and lessons learned

I reviewed this competition code again after the event. Two bugs are fixed in the current version; the rest are documented rather than changed, because they affect the tuned control loop and the bike is no longer available to re-tune and test on.

**Fixed**

- **Buffer overflow on the vision link.** `HAL_UART_Receive_IT(&huart2, delivery_data, 8)` wrote 8 bytes into a 2-byte array, overwriting whatever the linker placed next. The buffer is now `VISION_FRAME_LEN` (8) bytes, and the fields are copied out before reception is re-armed.
- **Hidden integer division.** The steering gain was written `65/9`, which C evaluates as 7, not 7.22. It is now an explicit `SERVO_PWM_PER_DEG 7`, the value the bike was actually tuned with.

**Known, not changed**

- **The tilt low-pass filter barely filters.** `alpha` is computed for a 10 ms sample period, but `low_pass_filter2()` runs in the UART callback on every received IMU *byte*. Each IMU frame is several dozen bytes long, so the same angle is fed through the filter dozens of times per frame and the output almost equals the raw value. The fix is to filter once per decoded frame (when `ch_serial_input()` reports success) with `Ts` set to the IMU's actual output period, then re-tune the angle loop for the added phase lag.
- **The PID works in integers.** `PID_Realize()` takes and returns `int32`, so the floating-point tilt angle is truncated to whole degrees before the angle loop sees it (truncation toward zero also makes −0.9° … +0.9° all read as 0°). The speed loop's output, used as the target tilt, is truncated the same way. A float PID would give the angle loop sub-degree resolution.
- **Blocking over-speed stop.** The over-speed check sits in the 1 kHz timer interrupt and enters `while(1)` after cutting the motor. It works as an emergency stop but freezes every lower-priority interrupt, including the steering servo update; a fault state handled outside the ISR would be cleaner.
- **Vision-link framing.** Reception starts with a 1-byte read, then switches to 8-byte reads, with no header or checksum, so a dropped byte would misalign every later frame. A start byte plus checksum, or idle-line (`HAL_UARTEx_ReceiveToIdle`) reception, would make the link self-synchronising.

## Repository layout

```
Core/          application code (main.c, stm32f4xx_it.c, tim/usart/dma setup)
Drivers/       STM32 HAL and CMSIS
MDK-ARM/       Keil project (build output is git-ignored)
BGbike(1).ioc  STM32CubeMX configuration
```

## Tech stack

C · STM32F4 · STM32CubeMX / HAL · Keil MDK · PID control · UART interrupts · timers, PWM, encoders
