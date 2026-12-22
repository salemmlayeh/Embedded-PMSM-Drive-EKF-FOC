# Embedded PMSM Drive — Sensorless EKF-FOC

**Model-based motor control · STM32G4 embedded C · Three-phase power electronics · KiCad PCB**

![Three-phase motor drive PCB](doc/images/PCB_3D_Front_Updated.png)

## Overview

An end-to-end engineering design of a 24 V permanent magnet synchronous motor (PMSM) drive, combining mathematical modeling, switching inverter simulation, field-oriented control (FOC), extended Kalman filtering (EKF), fault detection and shutdown logic, embedded firmware and a two-layer PCB design.

The project deliverables comprise MATLAB/Simulink models, STM32 firmware and a routed KiCad board. Validation is based on simulation, firmware compilation and electrical/design rule checks; physical motor operation and manufactured-board performance are not claimed.

## System architecture

```mermaid
flowchart LR
    R[Speed reference] --> S[Speed PI]
    S --> I[Current PI / FOC]
    I --> P[Inverse Park / SPWM]
    P --> V[Three-phase inverter]
    V --> M[PMSM]
    M --> A[Current acquisition]
    A --> I
    A --> E[Extended Kalman filter]
    I --> E
    E --> S
    E --> I
    A --> F[Fault detection]
    F --> P
```

## 1. Mathematical modeling

The surface-mounted PMSM approximation assumes equal d- and q-axis inductances, sinusoidal flux and a balanced three-phase system.

| Parameter | Symbol | Design value |
|---|---|---:|
| DC bus | $V_{dc}$ | 24 V |
| Stator resistance | $R_s$ | 0.5 Ω |
| Stator inductance | $L_s$ | 1.5 mH |
| Permanent magnet flux linkage | $\psi_f$ | 0.018 Wb |
| Pole pairs | $p$ | 4 |
| PWM frequency | $f_{sw}$ | 20 kHz |
| Control period | $T_s$ | 50 µs |
| Speed reference | $n^*$ | 750 rpm |

Electrical dynamics in the rotating reference frame:

$$
v_d=R_si_d+L_d\frac{di_d}{dt}-\omega_e L_q i_q
$$

$$
v_q=R_si_q+L_q\frac{di_q}{dt}+\omega_e(L_di_d+\psi_f)
$$

$$
T_e=\frac{3}{2}p[\psi_f i_q+(L_d-L_q)i_di_q]
$$

$$
J\dot\omega_m=T_e-T_L-B\omega_m,\qquad \omega_e=p\omega_m,\qquad \dot\theta_e=\omega_e
$$

For equal inductances, the torque constant is $K_t=1.5p\psi_f=0.108\ \mathrm{N\,m/A}$. A 0.15 N·m load therefore requires approximately 1.39 A of q-axis current, neglecting friction and acceleration. At 750 rpm, mechanical angular speed is 78.54 rad/s and electrical frequency is 50 Hz.

| MATLAB model | Simulink open-loop model |
|---|---|
| ![](doc/images/01_pmsm_matlab_open_loop.png) | ![](doc/images/02_pmsm_simulink_open_loop.png) |

## 2. Three-phase inverter and PWM

A six-switch voltage-source inverter converts the DC bus into three-phase motor excitation. The simulation includes antiparallel diodes, switching dead time and current/voltage measurement.

$$T_{sw}=1/f_{sw}=50\ \mu s$$

The simulated dead time is 2 µs. For ideal averaged switching, the phase-to-floating-neutral voltage is

$$v_{an}=V_{dc}\left(d_a-\frac{d_a+d_b+d_c}{3}\right)$$

with analogous expressions for phases B and C.

| SPWM generation | Gate signals |
|---|---|
| ![](doc/images/03_three_phase_inverter_spwm.png) | ![](doc/images/04_pwm_gate_signals.png) |
| Dead-time model | Physical inverter model |
| ![](doc/images/05_pwm_dead_time_validation.png) | ![](doc/images/06_physical_inverter_model.png) |
| Phase currents | Switching voltage |
| ![](doc/images/07_physical_inverter_currents.png) | ![](doc/images/08_physical_inverter_voltage.png) |
| Current balance | Shoot-through check |
| ![](doc/images/09_current_balance.png) | ![](doc/images/10_shoot_through_validation.png) |
| Dead-time validation | Cursor measurement |
| ![](doc/images/11_deadtime_validation.png) | ![](doc/images/12_deadtime_cursor_measurement.png) |
| Integrated open-loop response | Inverter–PMSM model |
| ![](doc/images/13_inverter_pmsm_open_loop_results.png) | ![](doc/images/14_inverter_pmsm_integrated_model.png) |

## 3. Field-oriented control

The cascaded control structure regulates speed through the q-axis current reference while maintaining a zero d-axis current reference.

Clarke transformation:

$$i_\alpha=\frac{2i_a-i_b-i_c}{3},\qquad i_\beta=\frac{i_b-i_c}{\sqrt3}$$

Park transformation:

$$i_d=i_\alpha\cos\theta_e+i_\beta\sin\theta_e$$

$$i_q=-i_\alpha\sin\theta_e+i_\beta\cos\theta_e$$

The PI control law is $u_k=K_pe_k+z_k$, with $z_k=z_{k-1}+K_iT_se_k$. Integrator limiting and voltage-vector saturation bound the control action. The inverse Park transformation reconstructs stationary-frame voltage commands:

$$v_\alpha=v_d\cos\theta_e-v_q\sin\theta_e,\qquad v_\beta=v_d\sin\theta_e+v_q\cos\theta_e$$

$$v_a=v_\alpha,\quad v_b=-v_\alpha/2+\sqrt3v_\beta/2,\quad v_c=-v_\alpha/2-\sqrt3v_\beta/2$$

$$d_x=\min\left(1,\max\left(0,0.5+\frac{v_x}{V_{dc}}\right)\right)$$

The simulation evaluates a 750 rpm command and a 0.15 N·m load step at 0.1 s.

![FOC model](doc/images/16_foc_complete_model.png)
![Load disturbance response](doc/images/15_foc_load_disturbance_validation.png)

## 4. Sensorless extended Kalman filter

The nonlinear observer estimates the state $x=[i_\alpha,i_\beta,\omega_m,\theta_e]^T$ from current measurements and voltage commands.

$$\dot i_\alpha=(v_\alpha-R_si_\alpha+\psi_fp\omega_m\sin\theta_e)/L_s$$

$$\dot i_\beta=(v_\beta-R_si_\beta-\psi_fp\omega_m\cos\theta_e)/L_s$$

$$\dot\omega_m\approx0,\qquad \dot\theta_e=p\omega_m$$

The observer uses a locally constant speed process model and Euler discretization. With $F_k$ the discrete state Jacobian and $H$ selecting the two measured currents:

$$\hat x_k^-=f_d(\hat x_{k-1},u_{k-1}),\qquad P_k^-=F_kP_{k-1}F_k^T+Q$$

$$K_k=P_k^-H^T(HP_k^-H^T+R)^{-1}$$

$$\hat x_k=\hat x_k^-+K_k(y_k-H\hat x_k^-)$$

$$P_k=(I-K_kH)P_k^-(I-K_kH)^T+K_kRK_k^T$$

The simulation switches from true feedback to estimated speed and angle after initial acceleration. This demonstrates sensorless running, not zero-speed sensorless startup. The observed steady-state angle error is approximately ±2° in the tested scenario.

![Sensorless FOC model](doc/images/21_ekf_sensorless_foc_model.png)

| Estimated motor speed | Current feedback |
|---|---|
| ![](doc/images/17_ekf_sensorless_motor_speed.png) | ![](doc/images/18_ekf_sensorless_current_feedback.png) |
| Electrical angle error | Speed comparison |
| ![](doc/images/19_ekf_sensorless_angle_error.png) | ![](doc/images/20_ekf_sensorless_speed_comparison.png) |

## 5. Fault detection and protection

The balanced-current residual and phase-current threshold provide diagnostic indicators:

$$r_i=|i_a+i_b+i_c|$$

$$F_s=(r_i>r_{lim}),\qquad F_o=(\max(|i_a|,|i_b|,|i_c|)>I_{lim})$$

The simulated detector is exercised with injected measurement bias, including a 1 A sensor fault and a 10 A injection that activates the overcurrent indicator. The protection model inhibits gate commands after detection. These are simulated sensor-injection tests, not physical short-circuit tests. The protection and sensorless demonstrations are separate validation cases.

| Healthy operation | Sensor fault |
|---|---|
| ![](doc/images/22_fdd_healthy_system.png) | ![](doc/images/23_fdd_sensor_fault.png) |
| Overcurrent indication | Integrated diagnostic model |
| ![](doc/images/24_fdd_overcurrent.png) | ![](doc/images/25_fdd_integrated_model.png) |

![Protection shutdown](doc/images/26_protection_shutdown_validation.png)

## 6. Embedded firmware — STM32G431

The embedded implementation uses STM32CubeIDE, STM32 HAL and C. Timer-triggered ADC acquisition and circular DMA provide the control-loop data path. The firmware includes current transformations, PI control, EKF state estimation, duty-cycle calculation, fault latching, UART telemetry and cycle-counter instrumentation.

| Peripheral | Configuration |
|---|---|
| CPU | Cortex-M4, 170 MHz |
| TIM1 | Center-aligned PWM, nominal 20 kHz |
| ADC1 | Three current channels, 12-bit |
| DMA | Circular ADC acquisition |
| USART2 | 115200 baud |
| Current loop | Nominal 50 µs |
| Speed loop | Nominal 1 ms |

Timer calculation: $ARR\approx170\times10^6/(2\times20000)=4250$. The 50 µs control budget corresponds to 8500 CPU cycles. Execution-time instrumentation is not a measured hardware benchmark.

Representative C excerpts below illustrate the implemented algorithms; they are not a verbatim listing of the final repository source.

```c
/* Clarke and Park transforms */
float alpha = (2.0f * ia - ib - ic) / 3.0f;
float beta  = (ib - ic) * 0.577350269f;
float c = cosf(theta_e), s = sinf(theta_e);
float id = alpha * c + beta * s;
float iq = -alpha * s + beta * c;
```

```c
/* Current PI and bounded voltage vector */
float ed = id_ref - id, eq = iq_ref - iq;
integral_d = clamp(integral_d + Ki * Ts * ed, -12.0f, 12.0f);
integral_q = clamp(integral_q + Ki * Ts * eq, -12.0f, 12.0f);
float vd = Kp * ed + integral_d;
float vq = Kp * eq + integral_q;
float mag = sqrtf(vd * vd + vq * vq);
if (mag > 12.0f) {
    vd *= 12.0f / mag;
    vq *= 12.0f / mag;
}
```

```c
/* Illustrative timer compare update */
float duty_a = clamp(0.5f + va / Vdc, 0.0f, 1.0f);
__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1,
    (uint32_t)(duty_a * __HAL_TIM_GET_AUTORELOAD(&htim1)));
```

The PCB uses IR2104 drivers with a single PWM input per phase and a common shutdown/enable signal. This interface differs from a six-independent-PWM inverter; the driver enable and firmware shutdown path must not be inferred to be hardware-tested from compilation alone.

![STM32 pin configuration](doc/images/27_stm32_pinout.png)
![Firmware compilation](doc/images/28_stm32_firmware_build_success.png)

## 7. Power electronics and PCB

The KiCad design integrates the microcontroller, three half-bridges, current sensing and auxiliary supplies.

| Block | Components |
|---|---|
| Power stage | 6 × IRF3205 N-channel MOSFETs |
| Gate drivers | 3 × IR2104, bootstrap supplies |
| Current measurement | 3 × ACS712-05B |
| Auxiliary supplies | LM2596 fixed 12 V, 5 V and 3.3 V converters |
| Gate networks | Series resistors and gate-source pull-downs |
| PCB | Two copper layers, ground zone |

For the nominal ACS712-05B sensitivity of 185 mV/A and the 10 kΩ / 15 kΩ divider:

$$k=15/(10+15)=0.6,\quad V_{ADC,0}=2.5k=1.5\ \mathrm V$$

$$S_{ADC}=0.185k=0.111\ \mathrm{V/A}$$

$$I=\frac{N\cdot3.3/4095-1.5}{0.111}$$

The nominal zero-current ADC code is approximately 1861 and the quantization step is approximately 7.26 mA. These are schematic-derived nominal values, not measured calibration constants. Earlier firmware used provisional offset and gain values; compilation does not establish agreement with the final analog circuit.

### Schematic

![Complete KiCad schematic](doc/images/PMSM_Drive_PCB.svg)

### Layout and routing

| Component placement | Autorouting |
|---|---|
| ![](doc/images/PCB_Component_Placement.png) | ![](doc/images/PCB_Autorouting.png) |

### 3D board visualization

![Front perspective](doc/images/PCB_3D_Front_Updated.png)
![Back perspective](doc/images/PCB_3D_Back.png)

## 8. Verification summary

| Verification | Result / scope |
|---|---|
| PMSM and inverter modeling | Simulated |
| Balanced phase currents and dead time | Simulation checks |
| FOC load disturbance | Simulated at 750 rpm |
| EKF speed and angle tracking | Simulated during running |
| Fault injection and gate inhibition | Simulated |
| STM32 firmware | Successful compilation shown |
| Schematic ERC | 0 reported errors and warnings; 4 ignored tests |
| PCB DRC | 0 reported errors, warnings, unconnected items and parity mismatches; 5 ignored tests |
| PCB visualization | Front and back 3D views |

The PCB checks apply to the configured design rules. They do not certify current capacity, thermal performance, EMC, hardware protection or manufacturing readiness. No physical board or motor test is represented by the screenshots.

## Repository navigation

- [MATLAB models](02_MATLAB/)
- [Simulink models](03_Simulink/)
- [Embedded firmware](04_Firmware/)
- [Project documentation and figures](doc/)

## Engineering tools

MATLAB R2024b · Simulink · Simscape · STM32CubeMX · STM32CubeIDE · C · KiCad · Freerouting

## Author

**Salem Amine Mlayeh** — Electrical and Automation Engineering, École Nationale d’Ingénieurs de Gabès (ENIG).

[GitHub profile](https://github.com/salemmlayeh)
