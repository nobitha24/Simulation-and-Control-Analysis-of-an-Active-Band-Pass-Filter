# Simulation and Control Analysis of an Active Band-Pass Filter

**Cascaded Op-Amp Topology Design, AC Frequency Sweep Characterization, and State-Space Stability Modeling**

- **Author:** Kadiyala Sai Srinath (23JE0445)
- **Department:** Electrical Engineering, IIT (ISM) Dhanbad
- **Environment:** MATLAB R2025b / Simulink (Simscape Electrical)

---

## 1. Project Overview

This repository contains the Simscape Electrical model and MATLAB control analysis scripts for a **second-order cascaded active band-pass filter** designed to isolate a passband centered near **100 kHz**. 

The signal chain consists of:
1. A first-order passive RC high-pass filter
2. A unity-gain op-amp voltage follower (buffer) to eliminate inter-stage loading
3. A first-order passive RC low-pass filter
4. A non-inverting op-amp gain stage

Frequency selection is handled by the two decoupled RC networks, while the op-amps provide impedance isolation and midband gain.

---

## 2. System Architecture & Circuit Parameters

| Stage | Component / Parameter | Design Value | Analytical Role & Equation |
| :--- | :--- | :--- | :--- |
| **Input Excitation** | `Vin_100 kHz` (Sine Wave) | $1\text{ V}$ peak, $100\text{ kHz}$ | Test signal inside the passband (`StopTime` $= 60\ \mu\text{s}$, solver `ode23t`) |
| **High-Pass Stage** | $R_{HP},\ C_{HP}$ | $2.2\text{ k}\Omega,\ 1.2\text{ nF}$ | Stage corner: $f_{L,\text{stage}} = \frac{1}{2\pi R_{HP} C_{HP}} = 60.29\text{ kHz}$ |
| **Isolation Stage** | Op-amp buffer (follower) | Unity gain ($1\text{ V/V}$) | High input impedance prevents the low-pass stage from loading the high-pass node |
| **Low-Pass Stage** | $R_{LP},\ C_{LP}$ | $1.0\text{ k}\Omega,\ 1.0\text{ nF}$ | Stage corner: $f_{H,\text{stage}} = \frac{1}{2\pi R_{LP} C_{LP}} = 159.15\text{ kHz}$ |
| **Gain Stage** (non-inverting) | $R_{fb},\ R_{gnd}$ | $10\text{ k}\Omega,\ 10\text{ k}\Omega$ | Midband stage gain: $K = 1 + \frac{R_{fb}}{R_{gnd}} = 2.0\text{ V/V}\ (6.02\text{ dB})$ |

---

## 3. Transfer Function & State-Space Linear Model

Because the buffer decouples the two RC networks, the overall transfer function is the product of the individual stage transfer functions. With:
- $\omega_L = \frac{1}{R_{HP} C_{HP}} = 378,787.88\text{ rad/s}$
- $\omega_H = \frac{1}{R_{LP} C_{LP}} = 1,000,000\text{ rad/s}$

### Transfer Function
$$H(s) = \frac{V_{out}(s)}{V_{in}(s)} = \left[\frac{s}{s + \omega_L}\right] \cdot K \cdot \left[\frac{\omega_H}{s + \omega_H}\right] = \frac{K \cdot \omega_H \cdot s}{(s + \omega_L)(s + \omega_H)}$$

$$H(s) = \frac{2,000,000 \cdot s}{s^2 + 1,378,787.88 \cdot s + 3.7879 \times 10^{11}}$$

### State-Space Realization
Choosing the two capacitor voltages as states ($x_1 = v_{C,HP}$ and $x_2 = v_{C,LP}$), the circuit differential equations are:
$$\frac{dx_1}{dt} = \omega_L (u - x_1), \quad \frac{dx_2}{dt} = \omega_H (u - x_1 - x_2), \quad y = K \cdot x_2$$

In standard matrix form ($\dot{x} = Ax + Bu,\ y = Cx + Du$):

$$A = \begin{bmatrix} -378,787.88 & 0 \\ -1,000,000 & -1,000,000 \end{bmatrix}\ \text{s}^{-1}, \quad B = \begin{bmatrix} 378,787.88 \\ 1,000,000 \end{bmatrix}\ \text{s}^{-1}$$

$$C = \begin{bmatrix} 0 & 2 \end{bmatrix}, \quad D = 0$$

---

## 4. Stability & AC Frequency Sweep Results

The eigenvalues of $A$ and an analytic frequency sweep ($1\text{ kHz}$ to $10\text{ MHz}$) characterize the filter's stability and passband. A 14-point Simscape time-domain sweep ($10\text{ kHz}$ to $1\text{ MHz}$) validates the model.

| Metric | Computed Value | Engineering Interpretation |
| :--- | :--- | :--- |
| **System Zero ($z_1$)** | $0\text{ rad/s}$ ($0\text{ Hz}$) | Blocks DC; $+20\text{ dB/decade}$ rising slope below the passband |
| **System Poles ($p_1, p_2$)** | $-3.7879 \times 10^5$ and $-1.0000 \times 10^6\text{ rad/s}$ | Real and strictly in the LHP ($\text{Re}(p) < 0$): **asymptotically stable**. Match the RC stage corners ($60.29\text{ kHz}$ and $159.15\text{ kHz}$). |
| **2nd-Order Parameters** | $\omega_n = 615.46\text{ krad/s}$, $\zeta = 1.120$, $Q = 0.446$ | Overdamped ($\zeta > 1$), no resonant peaking ($Q < 0.5$ ceiling for RC-only networks). |
| **Center / Peak Frequency ($f_0$)** | $97.95\text{ kHz}$ | Geometric mean $\sqrt{f_{L,\text{stage}} \cdot f_{H,\text{stage}}}$; phase shift is $0.00^\circ$. |
| **Peak Passband Gain** | $1.4505\text{ V/V}$ ($3.23\text{ dB}$) | $K \cdot \frac{\omega_H}{\omega_H + \omega_L}$; each RC stage introduces $\sim 1.4\text{ dB}$ loss at $f_0$ before the $+6.02\text{ dB}$ gain stage. |
| **Passband Edges ($-3\text{ dB}$ from peak)** | $f_L = 37.43\text{ kHz}$, $f_H = 256.35\text{ kHz}$, $BW = 218.92\text{ kHz}$ | Measured on the cascaded response ($0.23\text{ dB}$ absolute). Wider than individual stage corners due to overlap. |
| **Gain at Stage Corners** | $+2.43\text{ dB}$ at $60.29\text{ kHz}$ and $159.15\text{ kHz}$ | $0.80\text{ dB}$ below the peak; stage corners are **not** the overall $-3\text{ dB}$ cutoff frequencies. |
| **Response at $100\text{ kHz}$ Input** | $1.4503\text{ V/V}$ ($3.229\text{ dB}$), phase $-1.06^\circ$ | Matches the steady-state $V_{out}$ amplitude of the Simscape time-domain run. |

### Simscape Time-Domain Sweep vs. Analytic Model
| Frequency | Simscape Gain (dB) | Analytic Gain (dB) | Difference (dB) |
| :--- | :---: | :---: | :---: |
| $10\text{ kHz}$ | $-9.719$ | $-9.719$ | $< 0.001$ |
| $20\text{ kHz}$ | $-4.077$ | $-4.085$ | $0.007$ |
| $100\text{ kHz}$ | $3.229$ | $3.229$ | $< 0.001$ |

*(Gain at each frequency is calculated from the ratio of steady-state output to input peak-to-peak amplitude over the last quarter of a 20-cycle simulation.)*

---

## 5. Key Design Observations

- **Stage Corners vs. Overall Bandwidth:** The individual RC stage corners ($60.29\text{ kHz}$ and $159.15\text{ kHz}$) define where each section begins to roll off, whereas the actual $-3\text{ dB}$ passband of the cascaded filter spans **$37.43\text{ kHz}$ to $256.35\text{ kHz}$**.
- **Quality Factor ($Q$) Limitation:** Because the filter has two real poles, the quality factor is strictly bounded below $0.5$ ($Q = 0.446$), making this a wideband band-pass filter. Achieving a narrower bandwidth around $100\text{ kHz}$ requires an active biquad topology (e.g., Sallen-Key or multiple-feedback) capable of placing complex conjugate poles.
- **Unconditional Stability:** Both poles are real and negative for all positive component values, guaranteeing asymptotic stability.

---

## 6. Repository Structure

```text
├── bpf_filter_sim.slx                                        # Simulink / Simscape Electrical circuit model
├── bpf_control_analysis.m                                    # MATLAB verification script (Modules A, B, and C)
├── Active_Band-Pass_Filter_Simulation_and_Control_Analysis.pdf  # Full project report
└── README.md
```

---

## 7. Prerequisites & How to Run

### Requirements
- **MATLAB** (developed on **R2025b**)
- **Simulink**
- **Simscape** & **Simscape Electrical**
- **Control System Toolbox** (required for state-space modeling, pole-zero maps, and Bode analysis)

### Running the Analysis
1. Clone this repository and open MATLAB in the project directory.
2. Ensure `bpf_filter_sim.slx` contains a **To Workspace** block named `y` (configured to output the multiplexed `[Vout, Vin]` signal).
3. Run `bpf_control_analysis.m` to execute all three verification modules:
   - **Module A:** Constructs the state-space realization (`ss`) and transfer function (`tf`), computes poles, zeros, $\omega_n$, $\zeta$, and $Q$, and plots the pole-zero map.
   - **Module B:** Runs an analytic AC frequency sweep ($1\text{ kHz}$ to $10\text{ MHz}$), detects the peak gain and $-3\text{ dB}$ passband edges ($f_L$, $f_H$), and plots the magnitude and phase Bode response.
   - **Module C:** Automates a 14-point time-domain sweep in Simscape (`ode23t`), extracts steady-state peak-to-peak gain over the last 25% of each 20-cycle run, compares it against the analytic Bode response, and restores the original model parameters.
