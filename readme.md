<h1 align="center">Impedance &amp; Admittance Control for a Robot Joint</h1>

<p align="center">
  Bare-metal firmware that makes a stiff, position-controlled maxon joint behave like a
  <b>programmable spring–mass–damper</b>: impedance control, admittance control and
  zero-force (transparent) following on an STM32 + EPOS4 over CANopen.
</p>

<p align="center">
  <img src="https://img.shields.io/badge/MCU-STM32F103-03234B?logo=stmicroelectronics" alt="STM32F103">
  <img src="https://img.shields.io/badge/language-C-555555?logo=c" alt="C">
  <img src="https://img.shields.io/badge/RTOS-uC%2FOS--II-6a5acd" alt="uC/OS-II">
  <img src="https://img.shields.io/badge/bus-CANopen%201%20Mbit%2Fs-orange" alt="CANopen 1 Mbit/s">
  <img src="https://img.shields.io/badge/drive-maxon%20EPOS4-ffcc00" alt="maxon EPOS4">
</p>

<p align="center">
  <img src="docs/testbench.jpg" width="420" alt="Single-joint test bench: maxon motor with output lever, EPOS4 driver and STM32 controller">
</p>

## Demo

Left: the rehabilitation exoskeleton running a hip and knee gait trajectory. Middle and right: tests on a dummy
(side and front view). The dummy is built to human body weight and dimensions, and sensors inside it measure
parameters such as the resistance of the human body.

<table>
  <tr>
    <td width="33%"><video src="https://github.com/user-attachments/assets/afaed692-d329-468f-a62d-2b1ae93fc0cd" controls muted></video></td>
    <td width="33%"><video src="https://github.com/user-attachments/assets/29080d39-0e29-4609-95b8-162c91863825" controls muted></video></td>
    <td width="33%"><video src="https://github.com/user-attachments/assets/0295600e-df6b-4dca-8520-55d354ef77f3" controls muted></video></td>
  </tr>
</table>

## Why this project

A rehabilitation exoskeleton is in direct contact with the patient's legs. Stiff position control follows the
trajectory exactly but pushes against the patient whenever the leg moves differently, which is uncomfortable and can be
unsafe. Impedance and admittance control make the joint behave like a spring–damper instead: it guides the leg along
the gait while yielding to the patient's own effort.

Our earlier position-control set-up also had two problems:

- **Jitter.** The PC sent a new point every 100 ms, but in position mode the EPOS2 plans its own move between points
  (accelerate, cruise, decelerate to zero) without knowing the interval. The motor often reached a point early, stopped
  and waited for the next one. These stops made speed and acceleration discontinuous and caused strong jitter: the
  trajectory and the timing were not aligned.
- **No real-time guarantee.** The PC ran LabVIEW on Windows, which is not a real-time OS, so other programs could
  disturb the control loop.

This firmware runs the control loop on a real-time STM32 CANopen master instead: a SYNC every 10 ms and PDO
set-points keep the drive on a fixed clock, which the impedance and admittance loops also need.

## Highlights

- **Three compliant-control modes on one joint**, each on its own branch:
  impedance control (torque mode), admittance control (position mode with a force/torque sensor),
  and zero-force following, where the joint moves with the user's hand.
- **Tunable virtual dynamics.** Stiffness, damping and virtual inertia are set in code. Damping is
  derived from a target damping ratio (ζ = 0.707 or ζ = 1), so the joint returns without overshoot.
- **Hard real-time loop.** The STM32 is the CANopen master (CanFestival stack on uC/OS-II).
  It sends SYNC every **10 ms (100 Hz)** at **1 Mbit/s** and uses PDOs to exchange position,
  averaged velocity, current and torque with an EPOS4 in cyclic-synchronous mode (CST or CSP).
- **Sensor integration from scratch.** Two drivers are included. One talks to an M8128 force/torque
  acquisition unit over CAN, using AT commands and a framed binary protocol. The other talks to a
  single-axis "1912" torque sensor over RS-485, with checksums and tare commands.
- **Practical signal conditioning.** Automatic tare at start-up, weighted and median filtering, an
  outlier/jump rejector, an adaptive low-pass filter, a dead-band against sensor noise and command
  saturation. Fixes for start-up jerks and for running before tare are in the commit history.

## Control overview

### Impedance control (`master`)

The EPOS4 runs in **Cyclic Synchronous Torque** mode. On every SYNC the MCU reads θ and θ̇ and sends
a torque command:

$$
\tau = J\,\ddot\theta_d + \frac{J}{J_m}\Big[D_m(\dot\theta_d-\dot\theta) + K_m(\theta_d-\theta)\Big] + \Big(\frac{J}{J_m}-1\Big)F_{ext}
$$

with $K_m=\omega_n^2$ and $D_m = 2\zeta\omega_n$. Defaults are $\omega_n = 3$, $\zeta = 0.707$ and
$J = J_m = 0.0037$. $F_{ext} = 0$ because this branch has no external sensor. The law then reduces to
$\tau = K_m(\theta_d-\theta) + D_m(\dot\theta_d-\dot\theta)$. The command is saturated to ±500.

### Admittance control (`Admittance-control`)

The EPOS4 runs in **Cyclic Synchronous Position** mode. The measured interaction torque drives a
virtual spring–mass–damper. Its state is integrated with forward Euler (dt = 0.01 s) and sent as the
position set-point (16384 counts/rev):

$$
J_m\ddot x + D_m\dot x + K_m x = F_{ext},\qquad \omega_n=\sqrt{K_m/J_m},\quad \zeta=\frac{D_m}{2\sqrt{K_mJ_m}}
$$

<p align="center">
  <img src="docs/admittance-block-diagram.png" width="620" alt="Admittance control block diagram: admittance outer loop around the EPOS position/PID loop">
</p>

Three variants are implemented: a pure spring (`F = Kθ`), spring + mass, and spring + mass + damper
with $D_m = \sqrt{4K_mJ_m}$ (critically damped).

### Zero-force following (`zero-force-control`)

The desired interaction force is 0. The admittance output is used as a velocity and integrated to
position, so the joint follows the hand. Very small virtual parameters are used
(J<sub>m</sub> = 1e-6, K<sub>m</sub> = 1e-4, ζ = 1), with a ±0.04 Nm dead-band to keep sensor noise
from moving the joint.

## Hardware

| Component | Interface / setting (from code) |
|---|---|
| STM32F103 controller (Keil startup files for F103RC and F103ZE) | uC/OS-II, 1 kHz tick; debug `printf` on USART1, 115200 baud |
| maxon EPOS4 motor controller | CANopen on CAN1, 1 Mbit/s; SYNC 10 ms; CST (impedance) or CSP (admittance) |
| maxon motor with encoder | 4096 lines × 4 = 16384 counts/rev; a 20:1 reduction is assumed on the `1912sensor` branch |
| M8128 force/torque acquisition unit | CAN ID 0x010; commands `AT+SMPF`, `AT+GSD`; uses channel 6 (torque) |
| "1912" single-axis torque sensor | RS-485 on USART2, 115200 baud, DE/RE on PD7 |
| IR remote (optional, `REMOTE_APP`) | USART2, 9600 baud: stop / continue / reset |

<!-- TODO: confirm the motor model (code comments mention RE40 for node 5 and EC90 for other nodes; the block diagram says "RE90"). -->

## Repository structure

```text
Core/
├── APP/app.c          uC/OS-II tasks: CAN RX/TX, EPOS task, IR remote
├── BSP/               clock, CAN (1 Mbit/s), timers, USART, GPIO
├── Func/              CANopen glue, PID, buffers, debug output
│   ├── M8128ForceCollector.c   (admittance branches) F/T sensor over CAN
│   └── func_1912.c             (1912sensor branch) torque sensor over RS-485
└── Src/main.c
EPOS4/
├── canopen-interface.c   control laws, run in the _post_sync callback every 10 ms
├── conf_epos.c           EPOS4 SDO set-up, PDO mapping, CST/CSP/CSV mode configuration
├── func_epos.c           start-up sequence: init, PDO config, enable, NMT start
└── dict_config.c         SYNC period and object dictionary set-up
Middlewares/CANOpen/      CanFestival CANopen stack (master)
Middlewares/uCOS-II/      RTOS
Drivers/                  STM32 HAL / CMSIS (vendor)
```

## Branches

- `master`: impedance control (torque mode).
- `Admittance-control` (recommended): admittance control with an F/T sensor.
- `zero-force-control`: zero-force (transparent) following.
- `Admittance-control-1912sensor`: admittance control with a 1912 torque sensor (work in progress).
- `impedance_control`: same code as `master`.

## Build & run

The Keil project folder is not committed (`/Keil/` is git-ignored).

1. Create a Keil MDK-ARM project for STM32F103. Add `Core/`, `EPOS4/`, `Middlewares/`, `Drivers/`
   and the matching file in `Startup/`.
   <!-- TODO: commit the .uvprojx (or a CubeMX .ioc) so the project builds out of the box. -->
2. Check the EPOS4 node ID (`NODE_ID[]` in `EPOS4/func_epos.c`) and the control parameters in
   `EPOS4/canopen-interface.c` (`wn`, `yita`, or `Jm`, `Dm`, `Km`).
3. Flash through J-Link/SWD. Watch the state and commands on USART1 at 115200 baud.
4. On the admittance branches, keep the joint still at start-up until the log prints
   `force Calibration finish`. Control starts after the sensor has been tared.

## Test results

**Force sensor link.** The MCU checks the sensor's frame sequence numbers to detect lost samples:

| Sensor sampling rate | Condition | Sequence numbers received | Result |
|---|---|---|---|
| 2000 Hz | normal operation | 252, 254, 256, … | every other frame lost |
| 1000 Hz | receive only (no printing, no control algorithm) | 17, 18, 19, … | no frames lost |

The admittance branches configure the sensor with `AT+SMPF=200` (200 Hz).

**Admittance behaviour.** From the author's test notes in the commit history:
- With ζ < 0.707 the joint overshoots when it returns to the target.
- With ζ = 1 it returns without overshoot.
- A smaller virtual inertia J<sub>m</sub> (0.0001 compared with 0.001) gives a faster return.
- Filtering the torque signal removed the joint's jitter at small deflections.

**Zero-force following.** Interaction torque logged during a following test (x: control cycles;
y: Nm). Readings inside the dead-band are set to zero.

<p align="center">
  <img src="docs/zero-force-interaction-torque.png" width="600" alt="Interaction torque during zero-force following, mostly within ±0.1 Nm">
</p>

## Author

**Linghui Xu**, PhD candidate at the KTH MoveAbility Lab, KTH Royal Institute of Technology.
Research: exoskeletons, rehabilitation, gait analysis, wearable sensors.
Website: [linghuix.github.io](https://linghuix.github.io)

Developed at Zhejiang University (supervisor: Prof. Canjun Yang).
