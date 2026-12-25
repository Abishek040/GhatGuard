# GHATGUARD — Mathematical Model & Collision Algorithm

Implementation: [gg_collision.h](../../firmware/core/collision/gg_collision.h), [gg_collision.c](../../firmware/core/collision/gg_collision.c)
Flowchart: [algorithm_flowchart.svg](../hardware/diagrams/algorithm_flowchart.svg)

## 1. Blind Ghat-Curve Conflict-Region Model

A blind hairpin bend is modeled in local **East-North-Up (ENU)** tangent coordinates centered at the conflict zone apex $(\phi_0, \lambda_0)$:

$$x_i = R_E (\lambda_i - \lambda_0)\frac{\pi}{180}\cos(\phi_0), \qquad y_i = R_E (\phi_i - \phi_0)\frac{\pi}{180}$$

where $R_E = 6{,}371{,}000\text{ m}$. Each approach leg $k \in \{A, B\}$ is represented by an inbound unit vector $\hat{u}_k = (\sin\theta_k, \cos\theta_k)$ pointing **into** the blind apex.

The signed route distance remaining to the conflict apex and perpendicular corridor offset are:

$$s_{i,k} = -(x_i u_{k,x} + y_i u_{k,y}), \qquad p_{i,k} = |x_i u_{k,y} - y_i u_{k,x}|$$

A node selects its matching leg by minimizing $p_{i,k}$ (heading tie-break within 2 m). It is considered:
- **Route-valid** iff $p_i \le p_{\max}$ (`25.0 m`).
- **Approaching** iff $s_i \ge -5.0\text{ m}$ and $|\text{angdiff}(\psi_i, \theta_k)| < 75^\circ$.
- **Departed / Past curve** iff $s_i < -5.0\text{ m}$.

This avoids the major flaw of naive straight-line GPS distance algorithms: two vehicles close on *adjacent separated hairpin legs* are not falsely flagged as colliding.

## 2. Uncertainty Propagation & Arrival-Time Intervals

For each vehicle $i \in \{\text{ego}, \text{peer}\}$ with nominal route distance $d_i = \max(0, s_i)$ and speed $v_i \ge 0$:

### 2.1 Spatial Position & Delay Uncertainty Margin

$$\sigma_{\text{pos},i} = \max\left(\sigma_{\text{meas},i},\ \sigma_{\text{UERE}},\ \text{HDOP}_i \cdot k_{\text{HDOP}}\right) + \delta_{\text{IMU},i}$$

where $\sigma_{\text{UERE}} = 2.5\text{ m}$ (NEO-6M standalone CEP baseline), $k_{\text{HDOP}} = 2.5\text{ m}$, and $\delta_{\text{IMU},i} = 1.5\text{ m}$ if `HARD_BRAKE` or `HIGH_YAW_RATE` is asserted.

Total effective spatial uncertainty radius incorporating vehicle footprint, conflict-zone length, packet age, and LoRa delay:

$$r_i = \sigma_{\text{pos},i} + \frac{L_{\text{veh}}}{2} + \frac{W_{\text{conflict}}}{2} + (\text{age}_i + \Delta_{\text{comm},i})\cdot v_i$$

where $L_{\text{veh}} = 4.2\text{ m}$, $W_{\text{conflict}} = 8.0\text{ m}$, $\Delta_{\text{comm,ego}} = 0$, and $\Delta_{\text{comm,peer}} = T_{\text{ToA}} + \Delta_{\text{margin}}$ ($T_{\text{ToA}} = 0.0822\text{ s}$, $\Delta_{\text{margin}} = 0.040\text{ s}$).

### 2.2 Speed Uncertainty Bounds

$$\sigma_{v,i} = \max(0.25\text{ m/s},\ 0.08\,v_i) + \begin{cases} 0.35\,v_i & \text{if hard\_brake}_i \\ 0 & \text{otherwise} \end{cases}$$

$$v_{\min,i} = \max(v_\epsilon,\ v_i - \sigma_{v,i}), \qquad v_{\max,i} = \max(v_\epsilon,\ v_i + \sigma_{v,i})$$

with floor $v_\epsilon = 0.35\text{ m/s}$ preventing division by zero.

### 2.3 Arrival-Time Interval $[t_{i,\text{low}}, t_{i,\text{high}}]$

$$t_{i,\text{low}} = \frac{\max(0,\ d_i - r_i)}{v_{\max,i}}, \qquad t_{i,\text{high}} = \min\!\left(60,\ \frac{\max(0,\ d_i + r_i)}{v_{\min,i}}\right)$$

## 3. Adaptive Stopping Horizon & Risk Classification

The ego vehicle's adaptive reaction-plus-braking-plus-communication time bound is:

$$T_{\text{stop}} = t_{\text{react}} + \frac{v_{\text{ego}}}{2\,a_{\text{brake}}} + T_{\text{ToA}} + \Delta_{\text{margin}}$$

with $t_{\text{react}} = 1.2\text{ s}$ and conservative wet-ghat deceleration $a_{\text{brake}} = 4.0\text{ m/s}^2$.

Define interval intersection boundaries:

$$t_{\text{ov,start}} = \max(t_{A,\text{low}}, t_{B,\text{low}}), \qquad t_{\text{ov,end}} = \min(t_{A,\text{high}}, t_{B,\text{high}})$$

$$\text{overlap} = t_{\text{ov,end}} - t_{\text{ov,start}}, \qquad \text{gap} = \max(0,\ t_{\text{ov,start}} - t_{\text{ov,end}})$$

Decision hierarchy (enforcing the **fail-safe rule: invalid, missing, stale, or overly uncertain data NEVER produces `SAFE`**):

1. **Gate 1 (Fail-Safe):** Missing peer, `age > 3.0 s`, invalid GPS, or invalid route projection $\Rightarrow$ **`CAUTION`**.
2. **Gate 2–3 (Departed / Non-Conflicting):** If either vehicle is past exit clearance ($s < -5\text{ m}$) or both are not approaching, and data is fresh with $\sigma_{\text{pos}} \le 15\text{ m}$ $\Rightarrow$ **`SAFE`** (else `CAUTION`).
3. **Gate 4 (Overlap $\Rightarrow$ `DANGER`):** If $\text{overlap} > 0$ and $t_{\text{ov,start}} \le T_H$ (`10.0 s`):
   - **`DANGER`** if $t_{\text{ov,start}} \le \max(3.5\text{ s}, T_{\text{stop}})$ OR both intervals enter before $T_{\text{stop}}$ OR ($\text{overlap} \ge 0.75\text{ s}$ and data is fresh).
   - Otherwise **`CAUTION`** (marginal early overlap).
4. **Gate 5 (Separated Intervals):**
   - If $\min(t_{A,\text{low}}, t_{B,\text{low}}) > T_H$ $\Rightarrow$ **`SAFE`** (unless high uncertainty or stale).
   - If $\text{gap} \le T_{\text{gap}}$ (`2.5 s`, `+1.0 s` if hard brake) $\Rightarrow$ **`CAUTION`**.
   - If $\max(\sigma_{\text{pos},A}, \sigma_{\text{pos},B}) > 15\text{ m}$ or stale or manual hazard $\Rightarrow$ **`CAUTION`**.
   - Otherwise $\Rightarrow$ **`SAFE`**.
5. **Hysteresis:** Escalations apply **immediately**; de-escalations hold for `1200 ms` to suppress boundary flicker.

## 4. Conventional Fixed-Threshold Baseline (Comparator)

Using Haversine straight-line distance $D_{AB}$ and closing speed $\dot{D}_{AB}$:
- If $D_{AB} \le 25\text{ m}$ and $\dot{D}_{AB} \ge -0.2\text{ m/s}$ $\Rightarrow$ `DANGER`
- Else if $D_{AB} \le 60\text{ m}$ $\Rightarrow$ `CAUTION`
- Else (or if peer missing) $\Rightarrow$ `SAFE`

This exposes three fundamental weaknesses: (i) silent `SAFE` under LoRa dropout, (ii) blind to GPS uncertainty and speed, and (iii) false `DANGER` alarms on adjacent non-conflicting hairpin legs.

## 5. Key Assumptions & Units

- Constant-speed kinematic projection over the 10 s horizon (extended conservatively via $\sigma_v$ and IMU hard-brake inflation).
- Single-lane / narrow-apex conflict model representing blind Western Ghats hairpin bends where overtaking or center-line encroachment occurs.
- All firmware calculations use SI units: meters (`m`), seconds (`s`), `m/s`, `m/s²`, degrees (`deg`).
