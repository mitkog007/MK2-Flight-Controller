<p align="center">
  <img src="media/MK2_Logo.png" alt="MK² logo" width="220">
</p>

# MK² Flight Controller

**A custom STM32-based quadcopter flight controller, designed from the ground up: PCB, sensor fusion, and cascaded PID control.**

Senior Design Project (EEGR 490/491) · Clarence M. Mitchell, Jr. School of Engineering · Morgan State University · Fall 2026

**Team:** Mitko Georgiev · Khalil Mallory · Kaleb Yacob | 
**Advisor:** Dr. Idris Somoye · **Mentor:** Mr. Andre Lewis

📄 **[Read the final report (PDF)](docs/final_submission/MK2_Final_Report.pdf)** · 📊 [Final presentation (PDF)](docs/final_submission/MK2_Final_Presentation.pdf)
🎥 [Presentation recording](https://youtu.be/INUrt8hBjTc) · 🎥 [Bench demo](https://youtu.be/25F9omDVq-w)

<p align="center">
  <img src="hardware/renders/MK2_PCB_3D_Render.png" alt="MK² PCB 3D render" width="420">
</p>

---

## Overview

Instead of buying an off-the-shelf flight controller, we designed our own so we could understand every layer, from the power stage to the control math. MK² is a 50 × 50 mm, two-layer board built around an STM32F446 microcontroller. It fuses gyroscope, accelerometer, and magnetometer data with a Madgwick filter to estimate the drone's orientation, then runs a cascaded PID controller and an X-quad mixer to drive four motors from the pilot's radio commands.

## Hardware

| Block | Parts |
|---|---|
| **MCU** | STM32F446RET6: Arm Cortex-M4F, 180 MHz, hardware FPU, 512 KB flash, 128 KB RAM |
| **Sensors (shared I²C bus)** | MPU-6050 6-axis IMU · QMC5883L magnetometer · BMP280 barometer · INA219 current monitor |
| **Power** | 3S LiPo (XT30) → reverse-polarity + TVS protection → 5.2 V buck → Schottky diode-OR with USB → 3.3 V LDO |
| **I/O** | USB-C (power + DFU), SBUS receiver input (hardware inverter), 4 × PWM motor outputs, WS2812 status LED, SWD header, GPS and LoRa headers |
| **Board** | 50 × 50 mm, 2 layers, 81 parts (60 top / 21 bottom), 315 drilled holes incl. 270 vias |

## Firmware and control

1. **Sense:** read the IMU, magnetometer, and barometer over I²C.
2. **Estimate:** a Madgwick filter fuses the sensors into a quaternion, converted to roll, pitch, and yaw.
3. **Compare:** decode the pilot's sticks from SBUS into attitude setpoints.
4. **Correct:** cascaded PID, an outer angle loop (100 Hz design rate) feeding an inner rate loop (400 Hz design rate).
5. **Mix:** an X-quad mixer turns throttle, roll, pitch, and yaw into four motor commands.

A browser-based **PID viewer** ([`tools/MK2_PID_Viewer.html`](tools/MK2_PID_Viewer.html)) shows sticks, attitude, setpoints, PID terms, and motor commands live over USB serial.

## Results

| Test | Result |
|---|---|
| MATLAB simulation, roll (gyro only → 6-axis Madgwick) | ~24° RMS → **0.59°** RMS error |
| MATLAB simulation, yaw (6-axis → 9-axis with magnetometer) | 9.27° → **1.6°** RMS error |
| Hand turn test (4 × 90°, breadboard, gyro only) | 98° + 87° + 91° + 90° = 366° (~1.7% high; rough check) |
| Bench demo (Nucleo-F446RE, props off) | SBUS decoded, attitude tracks tilt, PID responds and drives all four motors |

<p align="center">
  <img src="media/MK2_Bench_Demo.gif" alt="Bench demo" width="560">
</p>

## Project status

- ✅ Schematic v3.2 complete; layout reworked by PCBWay after its engineering review
- ✅ Firmware verified on a Nucleo-F446RE bench prototype
- 🔄 Custom PCB in fabrication/assembly
- ⏭️ Next: board bring-up, hand repair of the INA219 shunt, magnetometer calibration, tethered PID tuning, then free flight
- ⏭️ Future work: LoRa telemetry link

This is a status-level project: **the drone has not flown freely yet**, and loop timing has not yet been measured on hardware.

## Repository map

| Folder | What's in it |
|---|---|
| [`docs/final_submission/`](docs/final_submission/) | **Final report**, final presentation, and design checklist (PDF) |
| `docs/` | Project brief, proposal, Gantt chart, and `Updates.txt` progress log |
| `hardware/schematics/` | Schematic history, one folder per version (`v1` → `v3.2`; **v3.2 is current**) |
| `hardware/pcb/pcbway_final_layout/` | Final Altium project from PCBWay's layout rework (schematic sheets + `PCB1.PcbDoc`) |
| `hardware/pcb/` | PCBWay production files (`PCB_Layout.zip`: Gerbers, drill, placement), Altium prototype v1, EasyEDA files |
| `hardware/gerbers/` | Earlier JLCPCB Gerber set |
| `hardware/renders/` | Board renders made from the production Gerbers |
| `hardware/bom/` | Bills of materials |
| `firmware/` | STM32CubeIDE projects: MPU-6050, BMP180, INA219 notes, Madgwick sensor fusion (`sensor_fusion_final_with_pid_viewer.zip` is the latest) |
| `simulation/` | MATLAB Madgwick model and simulation results |
| `tools/` | PID viewer and attitude viewer (open in Chrome/Edge) |
| `test_data/` | Logged attitude data from the breadboard prototype |
| `media/` | Logo, demo GIFs, PCB animation, team photo |
| `references/` | Datasheets and CubeMX setup notes |

## Getting started (firmware)

Target board: **NUCLEO-F446RE**. Open a folder under `firmware/` in STM32CubeIDE (*File → Open Projects from File System*), build, and flash. The `*.zip` files under `firmware/` are full project snapshots; unzip them first. On the Nucleo bench build, the motors are on TIM3 (PC6–PC9) and SBUS comes in on USART1 RX (PA10) through an inverter; the custom PCB uses TIM2 (PA0–PA3).

⚠️ **Always test with the propellers removed.**

## Acknowledgments

Thanks to Dr. Idris Somoye for advising this project, to Mr. Lewis for his mentorship and for keeping the lab open for us, and to the Morgan State ECE department.

<p align="center">
  <img src="media/MK2_Team_Photo.jpg" alt="MK² team" width="560">
</p>
