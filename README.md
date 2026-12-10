# Separately Excited DC Motor: Starting Current Limitation & Speed Control

Analytical modeling, numerical ODE simulation, and MATLAB/Simulink implementation of a separately excited DC motor featuring rotor-resistance starting current limitation and armature voltage speed control.

## Overview

During direct-on-line starting at rated voltage ($220\text{ V}$), the absence of back-EMF causes a high inrush current ($I_{a,\text{direct}} = V_a / R_a = 110\text{ A}$). This project designs and validates an external starting resistor ($R_{\text{ext}}$) switched out via a timed contactor ($t = 0.25\text{ s}$) to keep peak starting current strictly below $30\text{ A}$, followed by load torque disturbance ($t = 0.50\text{ s}$) and armature voltage speed control analysis.

## System Equations

**Electrical Subsystem:**
$$V_a(t) = R_{\text{total}}(t)\, i_a(t) + L_a \frac{di_a(t)}{dt} + E_b(t), \quad E_b(t) = K_e\,\omega(t)$$

**Electromechanical Coupling & Mechanical Subsystem:**
$$T_e(t) = K_t\,i_a(t), \quad J \frac{d\omega(t)}{dt} + B\,\omega(t) = T_e(t) - T_L(t)$$

## Motor & Simulation Parameters

| Parameter | Symbol | Value | Unit |
| :--- | :---: | :---: | :---: |
| Rated Armature Voltage | $V_a$ | `220` | $\text{V}$ |
| Armature Resistance | $R_a$ | `2.0` | $\Omega$ |
| Armature Inductance | $L_a$ | `0.05` | $\text{H}$ |
| External Starting Resistance | $R_{\text{ext}}$ | `5.33` | $\Omega$ |
| Torque Constant | $K_t$ | `1.0` | $\text{N}\cdot\text{m}/\text{A}$ |
| Back-EMF Constant | $K_e$ | `1.0` | $\text{V}\cdot\text{s}/\text{rad}$ |
| Rotor Moment of Inertia | $J$ | `0.02` | $\text{kg}\cdot\text{m}^2$ |
| Viscous Friction Coefficient | $B$ | `0.002` | $\text{N}\cdot\text{m}\cdot\text{s}/\text{rad}$ |
| Rated Load Torque | $T_L$ | `5.0` | $\text{N}\cdot\text{m}$ |

## Key Simulation Results

Both the `ode45` analytical script (`dc_motor_matlab_analysis.m`) and the Simulink model (`dc_motor_simulink.slx`) produce identical dynamic and steady-state responses:

| Operating Event | Time ($t$) | Armature Current ($I_a$) | Speed ($N$) | Electromagnetic Torque ($T_e$) |
| :--- | :---: | :---: | :---: | :---: |
| **Starting Peak ($R_a + R_{\text{ext}}$ active)** | $0.024\text{ s}$ | `26.85 A` (`< 30 A`) | `245 rpm` | `26.85 Nm` |
| **Pre-Bypass State** | $0.250\text{ s}$ | `5.83 A` | `1716 rpm` | `5.83 Nm` |
| **Resistor Bypass Transient Peak** | $0.280\text{ s}$ | `12.85 A` | `1885 rpm` | `12.85 Nm` |
| **No-Load Steady State** | $0.500\text{ s}$ | `0.44 A` | `2092.5 rpm` | `0.44 Nm` |
| **Full-Load Steady State ($T_L = 5\text{ Nm}$)** | $0.800\text{ s}$ | `5.42 A` | `1997.3 rpm` | `5.42 Nm` |

## Analytical Simulation Results

### 1. Starting Current Limitation Comparison
![Starting Method Comparison](fig1_starting_comparison.png)

### 2. Armature Voltage Speed Control & Torque-Speed Characteristics
![Armature Voltage Speed Control](fig2_speed_control.png)

## Repository Structure

* `dc_motor_matlab_analysis.m` — Numerical `ode45` solver script comparing direct-on-line vs. resistor-assisted starting, load step response, and armature voltage speed control ($220\text{ V} \rightarrow 110\text{ V}$).
* `dc_motor_simulink.slx` — Closed-loop Simulink block diagram with timed resistor switching (`Switch` + `Step` at $t = 0.25\text{ s}$), mechanical load step ($t = 0.50\text{ s}$), and embedded `InitFcn` workspace parameters.

## How to Run

1. Open MATLAB (R2021a or newer) and set the repository folder as the current working directory.
2. Run `dc_motor_matlab_analysis.m` to generate analytical time-domain plots and console verification metrics.
3. Open `dc_motor_simulink.slx` and click **Run** (parameters load automatically via model `InitFcn` callbacks) to inspect current, speed, and torque waveforms in the **Scope** block.
