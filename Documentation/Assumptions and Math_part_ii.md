# Engineering Math & Modeling Assumptions — Part II (Addendum)
**Euler Turbomachinery Work, Thermal Loading & System-Level Net-Work Viability**  
*Jeffery Ding | Pressure-Gain Gas Turbine Architecture | Companion Addendum to Sections 1--7*

This addendum extends the baseline geometry, velocity triangles, and dual-loop control math in Part I (Sections 1--7) to cover the steady aerodynamic shaft-work physics of the counter-rotating fluidic diode stator, its implications for motor and power-electronics sizing, pulsed blade heat transfer, and the system-level thermodynamic viability criterion.

---

## 8. Euler Turbomachinery Work, Steady Torque & Drive Scaling
*(Extends Part I, Sections 2.1--2.2, 4.1, and 5.1)*

### 8.1 Steady Shaft Work via Euler's Turbomachinery Equation

A conventional stationary compressor stator performs zero shaft work only because its blade velocity is zero ($U_{\text{stator}} = 0 \implies P = \tau \omega = 0$), even though it exerts a large aerodynamic torque on the fluid to remove swirl. Once the final stator row counter-rotates, continuous shaft work is governed by **Euler's turbomachinery equation**:

$$w = U_{\text{stator}}\,(C_{\theta 2} - C_{\theta 1}) = U_{\text{stator}}\,\Delta C_{\theta}$$

Evaluating this relation with the exact velocity triangles from Part I, Sections 2.1--2.2 (where $+x$ points axially toward the combustor and $+\theta$ points clockwise in the direction of the last compressor rotor):

1. **Counter-rotating blade velocity:** $U_{\text{stator}} = -U_s = -0.7387\,C_x$
2. **Inlet absolute swirl ($\alpha_1 = 38.7^{\circ}$):** $C_{\theta 1} = +0.8012\,C_x$
3. **Exit absolute swirl ($\beta_2 = 9.00^{\circ}$, $\alpha_2 = -30.13^{\circ}$):** $C_{\theta 2} = -0.5803\,C_x$
4. **Total tangential velocity deflection:**
   $$\Delta C_{\theta} = C_{\theta 2} - C_{\theta 1} = (-0.5803 - 0.8012)\,C_x = -1.3815\,C_x$$
5. **Specific continuous shaft work:**
   $$w = (-0.7387\,C_x)(-1.3815\,C_x) = +1.0205\,C_x^2$$

Because the blades arrest clockwise rotor swirl and deflect the airflow all the way into counterclockwise counter-swirl, the aerodynamic force applied to the fluid acts in the same $-\theta$ direction as blade motion. By Newton's third law, steady forward flow exerts a large opposing torque $\tau_{\text{aero},0}$ that continuously brakes the spinning stator, requiring positive shaft power $\dot{W}_{\text{stator,comp}}$:

$$\tau_{\text{aero},0} = \dot{m}\,r_{m2}\,|\Delta C_{\theta}| = 1.3815\,\dot{m}\,r_{m2}\,C_x, \qquad \dot{W}_{\text{stator,comp}} = \dot{m}\,w = 1.0205\,\dot{m}\,C_x^2$$

**Sensitivity to Exit Trailing-Edge Geometry:**
* **Active $\beta_2 = 9.00^{\circ}$ cascade (Part I baseline):** $w = +1.0205\,C_x^2$
* **Concept Brief $\beta_2 = 20.7^{\circ}$ profile** ($U_{\text{stator}} = -0.750\,C_x$, $C_{\theta 1} = +0.801\,C_x$, $C_{\theta 2} \approx -0.37\,C_x$): $w \approx +0.878\,C_x^2$
* **Purely axial exit limit** ($C_{\theta 2} = 0$, zero NGV pre-swirl): $w = (-0.7387)(-0.8012)\,C_x^2 = +0.592\,C_x^2$

### 8.2 Comparison to an Axial Compressor Stage

For a representative axial compressor rotor stage with flow coefficient $\phi = C_x / U_{\text{rotor}} \approx 0.50$ and stage loading coefficient $\psi = \Delta h_0 / U_{\text{rotor}}^2 \approx 0.30\text{--}0.40$, the specific work per stage is:

$$w_{\text{comp}} = \frac{\psi}{\phi^2}\,C_x^2 \approx 1.2\,C_x^2 \text{ to } 1.6\,C_x^2$$

At $+1.02\,C_x^2$, the counter-rotating fluidic diode performs roughly **$65\%$ to $85\%$ as much continuous shaft work as a full axial compressor stage**:
* **Small core example** ($\dot{m} = 1\text{ kg/s}$, $C_x = 100\text{ m/s}$): $\dot{W}_{\text{stator,comp}} \approx 10.2\text{ kW}$
* **Mid-size core example** ($\dot{m} = 10\text{ kg/s}$, $C_x = 150\text{ m/s}$): $\dot{W}_{\text{stator,comp}} \approx 230\text{ kW}$

**Key Thermodynamic Insight:** This steady power is *not* wasted parasitic drag. Spinning the stator transforms the final compressor row into an **active counter-rotating compressor stage** that simultaneously diffuses ($W_{\text{out}}/W_{\text{in}} = 1.080$), imparts useful enthalpy and static-pressure rise, pre-swirls flow entering the downstream turbine nozzle guide vanes ($\alpha_2 = -30.13^{\circ}$), and provides dynamic Tesla sealing against blowback. The upstream compressor can therefore be unloaded by an equivalent enthalpy rise.

### 8.3 Full-Scale Mechanical Drive vs. Scaled Electric Demonstrator

* **Full-Scale Propulsion Architecture:** Because the nominal stator angular speed tracks the last compressor rotor linearly across the entire operating map ($N_{\text{stator}} = 0.7387\,\phi\,(r_{m1}/r_{m2})\,N_{\text{rotor}}$; Part I, Section 7), a full-scale engine should extract the large steady-state compression power mechanically from the main compressor--turbine shaft (e.g., via a counter-rotating planetary gearbox) rather than incurring the weight and conversion losses of a high-kilowatt generator--bus--motor loop.
* **Benchtop Demonstrator & Controls Testbed (Simulink / Simscape / Altium):** An electric motor drive remains appropriate for a scaled-down hardware demonstrator and dual-loop disturbance-rejection portfolio, provided $\tau_{\text{aero},0}$ is derived from Euler's equation rather than negligible bearing friction.

---

## 9. Updated Plant Dynamics & Power-Electronics Sizing (`params_init.m`)
*(Refines Part I, Sections 4.1 and 5.1)*

### 9.1 Mechanical Plant & Inertia Trade-Off

In the rotational plant ODE from Part I, Section 4.1:

$$J\frac{d\omega}{dt} + b\omega = \tau_{\text{motor}}(t) - \tau_{\text{aero},0} - \tau_{\text{dist}}(t)$$

* $\tau_{\text{aero},0} = 1.3815\,\dot{m}\,r_{m2}\,C_x$ represents the continuous Euler compression torque rather than minor windage drag.
* $\tau_{\text{dist}}(t)$ is the repeating $t_p = 1.0\text{ ms}$ blowback torque slam at $f_p = 150\text{ Hz}$ ($T_p = 6.67\text{ ms}$, duty cycle $D = 15.0\%$).
* **Flywheel Inertia vs. Peak Motor Torque:** Electric motors are physically sized by peak torque and peak current ($I_{\text{peak}} = \tau_{\text{peak}}/K_t$). Raising stator ring inertia $J$ allows the rotating mass to absorb part of the $1.0\text{ ms}$ impulse kinetically (reducing $\Delta\omega_{\text{drop}} \approx \tau_{\text{peak}}\,t_p / J$) so the motor primarily supplies $\tau_{\text{aero},0}$ plus the time-averaged blowback load, at the expense of slower throttle slew rate.

### 9.2 MOSFET Steady Current & Conduction Loss

Updating Part I, Section 5.1 to incorporate the Euler baseline torque into the steady-state current $I_{ss}$:

$$I_{\text{peak}} = \frac{\tau_{\text{peak}}}{K_t}, \qquad I_{ss} = \frac{\tau_{\text{aero},0} + b\omega_0}{K_t}$$

$$P_{\text{cond,peak}} = I_{\text{peak}}^2 R_{DS(\text{on})}, \qquad P_{\text{cond,avg}} \approx D\,I_{\text{peak}}^2 R_{DS(\text{on})} + (1 - D)\,I_{ss}^2 R_{DS(\text{on})}$$

MOSFET selection and heatsink sizing in Simscape Electrical are therefore governed jointly by pulsed current rating ($I_{DM}$) and safe operating area (SOA) during the $1.0\text{ ms}$ spike, **and** continuous thermal dissipation set by $I_{ss}$ across the remaining $85\%$ refill interval.

---

## 10. System-Level Thermodynamic Balance & Net-Work Viability

### 10.1 Audit of a Naive Energy Balance

A first-pass viability inequality of the form:

$$\Delta\dot{W}_{t,\text{PGC}} - \Delta\dot{W}_{c,\text{loss}} > \frac{\bar{P}_{\text{elec,stator}}}{\eta_{\text{gen-bus}}} + \dot{Q}_{\text{diode,loss}} \qquad \text{(Flawed Baseline)}$$

correctly maps average electrical stator power back to main-shaft mechanical power via $\eta_{\text{gen-bus}}$, but contains three flaws that must be corrected for a rigorous defense:

1. **Second-Law Work-vs.-Heat Mismatch ($\dot{Q}_{\text{diode,loss}}$):** Mechanical shaft power ($\dot{W}$, $\bar{P}$) cannot be added directly to raw heat transfer ($\dot{Q}$).
   * If $\dot{Q}$ denotes **heat rejected out of the gas path** through the diode walls/casing ($\dot{Q}_{\text{wall,loss}}$), its mechanical shaft-work penalty is scaled by cycle thermal efficiency: $\eta_{\text{th}}\,\dot{Q}_{\text{wall,loss}}$.
   * If it denotes **aerodynamic total-pressure / vortex dissipation** inside the diode (forward wake drag or reverse blowback trapping), that is an exergy / lost-work penalty reducing available turbine expansion work and must be written as a work rate $\Delta\dot{W}_{\text{diode,aero}}$, not $\dot{Q}$.
2. **Over-Penalizing $\bar{P}_{\text{elec,stator}}$:** Placing 100% of $\bar{P}_{\text{elec,stator}} / \eta_{\text{gen-bus}}$ on the cost side treats useful Euler compression work ($\dot{W}_{\text{stator,comp}}$) as dead waste. Only the *non-compression* portion of stator input power---electrical conversion losses across $\eta_{\text{gen-bus}}$, inverter/motor losses, bearing/windage drag ($b\omega^2$), and blowback impulse rejection---constitutes a true net penalty.
3. **Implicit Cooling-Bleed Recovery:** Any reduction in parasitic compressor cooling bleed must appear explicitly as a shaft-work credit ($\Delta\dot{W}_{\text{bleed,saved}}$).

### 10.2 Defensible Net Mechanical Shaft-Power Criterion

Expressing every term strictly in **Watts of net mechanical shaft power** relative to a baseline Brayton engine at the same overall pressure ratio (OPR):

$$\Delta\dot{W}_{t,\text{PGC}} + \Delta\dot{W}_{\text{bleed,saved}} - \Delta\dot{W}_{c,\text{loss}} - \Delta\dot{W}_{\text{diode,aero}} \;>\; \left(\frac{\bar{P}_{\text{elec,stator}}}{\eta_{\text{gen-bus}}} - \dot{W}_{\text{stator,comp}}\right) + \eta_{\text{th}}\,\dot{Q}_{\text{wall,loss}}$$

| Symbol | Physical Definition (All Terms in Watts of Shaft Power) |
| :--- | :--- |
| $\Delta\dot{W}_{t,\text{PGC}}$ | Net turbine expansion work gained from quasi-constant-volume Humphrey pressure rise (already net of unsteady turbine efficiency losses) |
| $\Delta\dot{W}_{\text{bleed,saved}}$ | Shaft work recovered from reduced parasitic compressor cooling bleed (Section 11) |
| $\Delta\dot{W}_{c,\text{loss}}$ | Upstream compressor off-design / leakage penalty from imperfect blowback sealing |
| $\Delta\dot{W}_{\text{diode,aero}}$ | Lost shaft work from diode aerodynamic total-pressure drop (forward solidity, flare, and trailing-cavity base drag) |
| $\dfrac{\bar{P}_{\text{elec,stator}}}{\eta_{\text{gen-bus}}} - \dot{W}_{\text{stator,comp}}$ | Net *non-useful* drive penalty on the main shaft: generator/bus/inverter/motor losses, drag $b\omega^2$, and $1.0\text{ ms}$ blowback impulse rejection |
| $\eta_{\text{th}}\,\dot{Q}_{\text{wall,loss}}$ | Mechanical shaft-work equivalent of thermal heat rejected through diode walls and casing |

*(Note: For a mechanically shaft-coupled full-scale architecture, $\bar{P}_{\text{elec,stator}} / \eta_{\text{gen-bus}}$ is replaced by $\bar{P}_{\text{mech,stator}} / \eta_{\text{gearbox}}$, dramatically shrinking the right-hand drive penalty.)*

---

## 11. Pulsed Blade Thermal Loading & Cooling-Bleed Defense

### 11.1 Convective Heat-Transfer-Weighted Blade Temperature

Because turbine blade metal has a thermal time constant on the order of seconds, downstream nozzle guide vanes and rotors cannot track $150\text{ Hz}$ ($T_p = 6.67\text{ ms}$) gas oscillations; they equilibrate to an effective mean gas temperature. However, convective heat transfer scales strongly with instantaneous mass flux ($h \propto (\rho V)^{0.8}$), so the blades integrate the **heat-transfer-weighted gas temperature**, not an unweighted $85\% / 15\%$ duty-cycle average:

$$T_{\text{eff}} \approx \frac{\int_0^{T_p} h(t)\,T_{\text{aw}}(t)\,dt}{\int_0^{T_p} h(t)\,dt}, \qquad h(t) \propto \big(\rho(t)\,V(t)\big)^{0.8}$$

During the $15\%$ hot blowdown pulse, gas density $\rho(t)$, velocity $V(t)$, and adiabatic wall temperature $T_{\text{aw}}(t)$ peak simultaneously. Consequently:
1. **At equal time-averaged fuel flow**, pulsing alone typically pulls $T_{\text{eff}}$ equal to or above a steady Brayton burner of the same mean enthalpy rather than automatically reducing blade heat load.
2. **Upstream diode stator thermal load:** Unlike a conventional final compressor stator (which never contacts combustion products), the spinning fluidic diode experiences $150\text{ Hz}$ hot blowback impingement on its concave trailing semi-loop ($B \rightarrow C$), partially offset by fresh compressor air during the $85\%$ refill phase, alongside higher discharge air temperature from its own Euler compression work.

### 11.2 Rigorous Framing for Cooling-Bleed Savings ($\Delta\dot{W}_{\text{bleed,saved}}$)

The cooling-bleed benefit is thermodynamically defensible when evaluated at **constant net shaft power**, not constant fuel flow:
* Because quasi-constant-volume Humphrey pressure gain extracts more expansion work per unit of fuel burned, the engine can operate at a **lower time-averaged fuel-to-air ratio** (lower mean turbine inlet temperature $T_4$) to deliver the same shaft power or thrust as a baseline Brayton engine.
* That reduction in mean $T_4$ legitimately enables lower parasitic compressor cooling bleed, recovering both wasted compression work and turbine film-cooling mixing losses.

---

## 12. Order-of-Magnitude Margin Budget & Viability Levers

### 12.1 Mid-OPR System Sensitivity Budget ($\text{OPR } 10\text{--}15$)

For a compact, mid-pressure-ratio gas turbine ($\text{OPR } 10\text{--}15$), where pressure-gain combustion offers strong thermodynamic leverage over a Brayton cycle, representative order-of-magnitude contributions as a percentage of baseline net shaft power are:

| Term in Net-Work Balance | Typical Impact (% of Baseline Net Shaft Power) | Dominant Physical Driver |
| :--- | :--- | :--- |
| **Humphrey pressure-gain boost** ($\Delta\dot{W}_{t,\text{PGC}}$) | $+5\%$ to $+12\%$ | Replaces $\sim 4\%$ Brayton combustor pressure drop with $\sim 5\%\text{--}15\%$ quasi-constant-volume pressure gain |
| **Useful stator compression & NGV pre-swirl** ($\dot{W}_{\text{stator,comp}}$) | Offsets $\sim 80\%+$ of stator input | $8.0\%$ diffusing passage ($W_{\text{out}}/W_{\text{in}} = 1.080$), Euler enthalpy rise ($+1.02\,C_x^2$), and $-30.1^{\circ}$ turbine NGV pre-swirl |
| **Cooling-bleed savings** ($\Delta\dot{W}_{\text{bleed,saved}}$) | $0\%$ to $+2\%$ *(conditional)* | Realized at constant shaft power via lower mean $T_4$ enabled by higher Humphrey cycle efficiency |
| **Drive conversion & blowback-rejection loss** | $-1.5\%$ to $-3.0\%$ *(electric)* / $-0.3\%$ to $-0.8\%$ *(mechanical)* | Round-trip losses across $\eta_{\text{gen-bus}}$, inverter/motor, drag $b\omega^2$, and $1.0\text{ ms}$ blowback impulse rejection |
| **Forward diode aero & cavity base drag** ($\Delta\dot{W}_{\text{diode,aero}}$) | $-1.5\%$ to $-4.0\%$ | High solidity ($\sigma = 2.43$), $1.45\times\text{--}1.60\times$ casing flare, and wake drag behind concave semi-loop ($B \rightarrow C$) |
| **Unsteady turbine & leakage losses** ($\Delta\dot{W}_{c,\text{loss}}$) | $-2.0\%$ to $-5.0\%$ | Off-design $150\text{ Hz}$ turbine incidence swings and imperfect fluidic blowback sealing |
| **Projected Net Envelope** | **$-4\%$ to $+6\%$** | **Conditionally positive; $+3\%\text{--}+5\%$ net efficiency gain is realistic if primary aero and drive losses are tightly controlled** |

### 12.2 Three Engineering Levers That Keep the Net Balance Positive

1. **Forward-Flow Concave-Cavity Base Drag ($B \rightarrow C$):** The deep aft pocket is ideal for scooping broadside blowback, but during the $85\%$ forward refill window it acts as a blunt trailing cavity prone to low-pressure recirculating wake drag. Keeping forward total-pressure loss low is the single largest aerodynamic sensitivity of the blade profile.
2. **Low-to-Moderate OPR Sweet Spot:** Constant-volume pressure gain shrinks at very high overall pressure ratios ($\text{OPR } 30\text{--}50$, typical of large airliners) because high compressor discharge temperature limits relative pressure rise during heat addition. The inequality stays positive most readily in compact, lower-to-mid-OPR cores ($\text{OPR } 5\text{--}15$, such as APUs, UAV propulsion turbines, or small industrial generators).
3. **Integrated Drive & Unsteady Turbine Matching:** Integrating the diode directly into the final stator row avoids the plumbing and pressure losses of an external stationary Tesla valve. Pairing direct mechanical shaft coupling (at full scale) with pulsating-admission turbine tuning or phase-staggered multi-sector firing preserves the $+3\%\text{--}+6\%$ net margin.

---

## 13. Addendum to Part I Section 7 (Baseline Table & Assumptions)

### 13.1 Additional Parameter Rows for Part I, Section 7

| Parameter | Value / Governing Relation | Source / Physical Basis |
| :--- | :--- | :--- |
| Steady Euler specific work $w$ | $+1.0205\,C_x^2$ ($\sim 65\%\text{--}85\%$ of a full compressor stage) | Euler turbomachinery eq., $U_{\text{stator}}\Delta C_{\theta}$ (Sec. 8.1) |
| Steady aerodynamic torque $\tau_{\text{aero},0}$ | $1.3815\,\dot{m}\,r_{m2}\,C_x$ | Baseline steady load in plant ODE & $I_{ss}$ (Sec. 9.1--9.2) |
| Steady MOSFET current $I_{ss}$ | $(\tau_{\text{aero},0} + b\omega_0)/K_t$ | Sets continuous conduction loss & DC-bus draw (Sec. 9.2) |
| Target engine OPR regime | $\text{OPR } 5\text{--}15$ (representative budget at $\text{OPR } 10\text{--}15$) | Peak Humphrey pressure-gain leverage (Sec. 12.2) |

### 13.2 Additional Model Limitations (Continuing Part I, Section 7.1)

5. **Forward Concave-Cavity Base Drag:** While the trailing semi-loop ($B \rightarrow C$) maximizes broadside blowback trapping, its blunt aft cavity introduces recirculating wake drag during the $85\%$ forward refill phase; quantifying forward total-pressure loss $\Delta\dot{W}_{\text{diode,aero}}$ requires unsteady 3D CFD.
6. **Unsteady Turbine Matching & OPR Sensitivity:** Feeding $150\text{ Hz}$ pressure spikes directly into an open turbine induces incidence swings, unsteady adiabatic efficiency penalties, and high-cycle thermal-mechanical fatigue unless mitigated by pulsating-admission tuning or multi-sector phase-staggered firing.
7. **Heat-Transfer-Weighted Thermal Loading:** Downstream turbine metal temperatures track the convective-heat-transfer-weighted gas temperature $T_{\text{eff}}$ rather than the unweighted duty-cycle average, and the upstream diode stator experiences $150\text{ Hz}$ hot blowback impingement on its trailing cavity (Section 11).