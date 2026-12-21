# Intelligent Embedded PMSM Drive

## Project Overview

Design and implementation of an intelligent embedded Permanent Magnet Synchronous Motor (PMSM) drive integrating power electronics, Field-Oriented Control (FOC), Extended Kalman Filter (EKF) state estimation, and fault diagnostics.

The project follows a progressive development approach, from mathematical modeling and simulation to embedded implementation and hardware validation.

## Project Objectives

- Mathematical modeling of a PMSM.
- Three-phase voltage source inverter design.
- SPWM generation with dead-time protection.
- Field-Oriented Control (FOC).
- Sensorless state estimation using an Extended Kalman Filter.
- Fault detection and diagnostics.
- STM32 embedded implementation.
- PCB design using KiCad.

## Tools and Technologies

- MATLAB R2024b
- Simulink
- Simscape
- STM32 (planned)
- KiCad (planned)
- Git and GitHub

## Repository Structure

    02_MATLAB/      MATLAB scripts and motor parameters
    03_Simulink/    Simulink and Simscape models
    doc/images/     Simulation results and validation

## Development Progress

- [x] Phase 1 - PMSM mathematical modeling
- [x] Phase 2 - PMSM open-loop simulation
- [x] Phase 3 - Three-phase SPWM inverter and dead-time generation
- [x] Phase 4 - Physical inverter and preliminary validation
- [ ] Phase 5 - Inverter-PMSM integration
- [ ] Phase 6 - Field-Oriented Control
- [ ] Phase 7 - Extended Kalman Filter
- [ ] Phase 8 - Fault detection and diagnostics
- [ ] Phase 9 - PCB design
- [ ] Phase 10 - STM32 firmware
- [ ] Phase 11 - Hardware testing and validation

## Simulation Results

### 1. PMSM Mathematical Modeling

![MATLAB PMSM](doc/images/01_pmsm_matlab_open_loop.png)

### 2. PMSM Simulink Model

![Simulink PMSM](doc/images/02_pmsm_simulink_open_loop.png)

### 3. Three-Phase SPWM Inverter

![SPWM Inverter](doc/images/03_three_phase_inverter_spwm.png)

### 4. PWM Gate Signals

![PWM Signals](doc/images/04_pwm_gate_signals.png)

### 5. Dead-Time Generation

![Dead Time](doc/images/05_pwm_dead_time_validation.png)

### 6. Physical Inverter Model

![Physical Inverter](doc/images/06_physical_inverter_model.png)

### 7. Three-Phase Output Currents

![Phase Currents](doc/images/07_physical_inverter_currents.png)

### 8. Inverter Output Voltage

![Output Voltage](doc/images/08_physical_inverter_voltage.png)

### 9. Current Balance Validation

![Current Balance](doc/images/09_current_balance.png)

### 10. Shoot-Through Validation

![Shoot Through](doc/images/10_shoot_through_validation.png)

### 11. Complementary Gate Signals

![Dead Time Validation](doc/images/11_deadtime_validation.png)

### 12. Dead-Time Measurement

![Dead Time Measurement](doc/images/12_deadtime_cursor_measurement.png)

## Preliminary Validation Results

| Parameter | Result |
|---|---|
| DC bus voltage | 24 V |
| Switching frequency | 20 kHz |
| Fundamental frequency | 50 Hz |
| Phase current amplitude | Approximately 1.6 A |
| Phase displacement | 120 degrees |
| Current balance | Approximately zero |
| Shoot-through | Not observed in simulation |
| Target dead time | 2 us |
| Measured phase A dead time | Approximately 1.918 us |

Detailed dead-time measurements for phases B and C are deferred. Hardware validation remains pending.

## Current Development Stage

The physical three-phase inverter has been implemented and preliminarily validated with an RL load.

The next development stage is the integration of the inverter with the PMSM model.

## Author

Salem Amine Mlayeh

## License

This project is licensed under the MIT License.
## Embedded STM32 Firmware Implementation

The PMSM control architecture has been implemented in embedded C using STM32CubeMX and STM32CubeIDE, targeting the STM32G431RBT6 microcontroller.

### Peripheral Configuration

| Parameter | Configuration |
|---|---|
| Microcontroller | STM32G431RB |
| System clock | 170 MHz |
| PWM frequency | 20 kHz |
| PWM mode | Center-aligned complementary PWM |
| Dead time | Approximately 2 µs |
| ADC resolution | 12-bit |
| Current acquisition | Three-phase ADC with circular DMA |
| Current control frequency | 20 kHz |
| Speed control frequency | 1 kHz |
| UART baud rate | 115200 bps |

### Implemented Firmware Features

- Clarke and Park transformations
- Inverse Park and Clarke transformations
- Field-Oriented Control (FOC)
- PI current and speed controllers
- Extended Kalman Filter (EKF)
- Sensorless speed and rotor position estimation
- Sinusoidal PWM generation
- Current sensor fault detection
- Overcurrent detection and latched software protection
- UART diagnostic telemetry
- DWT execution-time measurement
- Control-loop timing-overrun detection
- GCC compiler optimization (-O2)

### STM32 Pinout Configuration

![STM32 Pinout](doc/images/27_stm32_pinout.png)

### Firmware Compilation

![STM32 Firmware Build](doc/images/28_stm32_firmware_build_success.png)

The firmware was successfully compiled using STM32CubeIDE with **0 errors and 0 warnings**.

### Project Status

- [x] PMSM mathematical modeling
- [x] Three-phase inverter simulation
- [x] Field-Oriented Control simulation
- [x] EKF sensorless control simulation
- [x] Fault detection and protection simulation
- [x] STM32 peripheral configuration
- [x] Preliminary embedded firmware implementation
- [x] Successful firmware compilation
- [ ] Real-time execution validation on STM32
- [ ] Hardware protection validation
- [ ] Sensorless startup implementation
- [ ] PCB design and development
- [ ] Experimental motor testing

**Note:** The firmware is currently a preliminary embedded implementation. Physical PWM outputs remain disabled until hardware protection, sensor calibration and real-time performance have been validated.