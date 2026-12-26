"""Field catalog of the Fly page, derived from the registry.

One section per group of fields.py (GROUPS), with the essential and the advanced settings in sight and the expert ones
folded away. When a field is shown follows from its own rule (`Field.when`, config/rules.py). What this file adds is
presentation: labels, controls, equations, and which fields the page does not offer, with the reason.
"""
import functools

from modular_uav import sims
from modular_uav.config import references, rules, vary
from modular_uav.config.fields import BY_NAME, CAGE_LAYOUTS, EFFECTS, FIELDS, GROUPS, LAYERS, MODEL_DEFAULTS, TILINGS
from modular_uav.config.rules import (
    ANALYTIC,
    BREAKABLE,
    COMPLIANT,
    LIGHTHOUSE,
    MOCAP,
    REGULARISED,
    aero,
    all_,
    any_,
    eq,
    is_set,
    motor,
    on,
    sensor,
)
from modular_uav.models import materials

# Not offered on the page. Values set in an imported YAML still show in its YAML box (and are kept).
HIDDEN_GROUPS = {
    "viewer": "runs from this page have no window of their own: watch them in the viewer instead",
    "replay": "a setting of the viewer, not of a flight",
    "experiments": "a setting of a study made of many flights, not of one flight",
    "benchmark": "task: physics_benchmark is started from the command line",
    "ros2": "task: ros2 is started from the command line, together with the outside program",
}
HIDDEN = {
    "cluster": "runs from this page fly on this computer; start a cluster run from the command line",
    "cluster_wait": "a cluster run is started from the command line",
    "cluster_collect": "a cluster run is started from the command line",
    "cluster_options": "a cluster run is started from the command line",
    "experiment": "the page writes out what the experiment changes, so that each of it can be changed again",
    "output_folder": "the server writes each run into its own folder under simulate_dir",
    "print_every": "the page reads the status lines to show progress, so it keeps the default",
    "summary_json": "the server writes summary.json into the run's folder",
    "results_prune": "task: results is started from the command line",
}
# Chapters of the page: heading -> groups
CHAPTERS = {"The flight": ("run", "drone", "assembly", "mission", "controller", "checks"),
            "The physics": ("realism", "air", "wind", "motors", "sensors", "joints", "flow"),
            "The recording": ("recording",)}


def hidden_reason(name):
    return HIDDEN.get(name) or HIDDEN_GROUPS.get(BY_NAME[name].group)


def _sections():
    names = lambda group, *levels: [f.name for level in levels for f in FIELDS if (f.group, f.level) == (group, level) and not hidden_reason(f.name)]
    out = []
    for tier, groups in enumerate(CHAPTERS.values(), 1):
        for g in groups:
            title, about = GROUPS[g]
            expert = names(g, "expert")
            out.append(dict(id=g, title=title, about=about, tier=tier, fields=names(g, "essential", "advanced"),
                            subs=[dict(id="expert", title="Expert settings", fields=expert)] if expert else []))
    return out


SECTIONS = _sections()


def placed():
    """Field names in page order (sections, then their expert part)."""
    return [n for s in SECTIONS for part in (s, *s["subs"]) for n in part["fields"]]


# ------------------------------------------------------------------ equations
# Governing equations per group, folded away below the settings of its section (LaTeX, typeset in the browser by the
# vendored KaTeX).
# `fields` are the settings that enter the equation (hovering one highlights it); `show` is a rule like Field.when.
# Each equation was checked against the code it describes; k is the module's Froude scale.
def E(tex, note, fields, show=None):
    return dict(tex=tex, note=note, fields=list(fields), show=show)


EQUATIONS = {
    "air": [
        E(r"T = k_f\,\omega^2\,\frac{C_T}{C_{T0}},\quad C_T = b\left[\theta\left(1+\tfrac32\mu^2\right) - \lambda_c - \lambda_i\right]",
          "Rotor thrust from blade-element and momentum theory: climb inflow lambda_c, edgewise ratio mu, induced inflow "
          "lambda_i solved from momentum theory; C_T0 = k_f / (rho pi R^4).",
          ["aero_blade_slope", "air_density"], aero("inflow")),
        E(r"\mathbf F_r = -k_d\,\omega\,\mathbf V_e,\qquad \boldsymbol\tau_{\mathrm{flap}} = -k_{\mathrm{flap}}\,\omega\,(\mathbf a \times \mathbf V)",
          "Rotor drag and flapping: drag against the edgewise air speed V_e (N), and the flapping moment about the rotor axis a (N m).",
          ["aero_rotor_drag_kd", "aero_flap_k"], aero("rotor_drag")),
        E(r"\frac{T}{T_\infty} = \frac{1}{\max\!\left(1-\left[D(\hat z)-D(\hat z_{\mathrm{range}})\right]_+,\ 1/G_{\mathrm{max}}\right)},\quad \hat z=\frac{z}{R}",
          "Ground effect: thrust gain of a rotor at height z above the floor (rotor radius R); none beyond the range.",
          ["ground_max", "ground_range"], aero("ground")),
        E(r"D(\hat z)=\frac{1}{16\hat z^2}+\frac{\hat z}{(\hat d^2+4\hat z^2)^{3/2}}+\frac{\hat z/2}{(2\hat d^2+4\hat z^2)^{3/2}}+\frac{2K_b\hat z}{(\hat d^2/2+4\hat z^2)^{3/2}}",
          "Sanchez-Cuevas multirotor ground term: rotor spacing d (in rotor radii) and fountain strength K_b.",
          ["ground_kb", "ground_spacing"], aero("ground")),
        E(r"\frac{T}{T_\infty}=\min\!\left(\tfrac12+\tfrac12\sqrt{1+\frac{1}{8\hat z^2}},\ C_{\mathrm{max}}\right),\quad \hat z=\frac{z_c-z}{R}",
          "Ceiling effect: thrust gain of a rotor at distance z_c - z below the ceiling.",
          ["ceiling_z", "ceiling_max"], all_(ANALYTIC, is_set("ceiling_z"))),
        E(r"\bar F \leftarrow \bar F + \left(1-e^{-\Delta t/\tau_j}\right)\left(F_m - \bar F\right),\quad "
          r"U_{\mathrm{conv}}=\sqrt{\bar F/(8\rho A)}",
          "Jet delay: the module's summed thrust F_m, smoothed with time tau_j (s), sets the speed U_conv at which "
          "its wake travels (rotor disc area A), hence how late it reaches a neighbour; the jet strength itself does not lag.",
          ["jet_speed_tau"], aero("jets", "jet_delay")),
        E(r"\mathbf F = \tfrac12\,\rho\,C_D\,A(\hat{\mathbf d})\,\lVert\mathbf V\rVert\,\mathbf V,\quad A=\sum_i A_i\,\lvert\hat d_i\rvert",
          "Frame drag: force from the air velocity V relative to the module; A_i is the frontal area along body axis i (m^2).",
          ["drag_frame_cd", "drag_frame_area", "air_density"], aero("body_drag")),
        E(r"\mathbf F = \tfrac12\,\rho\,C_D\,(2 r L)\,\lVert\mathbf V_n\rVert\,\mathbf V_n",
          "Cage rod drag: a cylinder of radius r and length L in the crossflow V_n normal to the rod.",
          ["drag_rod_cd", "air_density"], aero("body_drag")),
        E(r"F=\min(a,T)\,e^{-\frac12\left(d_{xy}/b'\right)^2}\min\!\left(\frac{\Delta z}{\Delta z_{\mathrm{ramp}}},1\right),\quad a=C_1\left(\frac{R}{4\Delta z}\right)^2,\ b'=\max(C_2\Delta z+C_3,\ w)",
          "Regularised downwash: force (N) on a module dz below and d_xy beside another whose thrust is T; C_1..C_3 are the "
          "published fit.",
          ["dw_thrust_cap", "dw_dz_ramp", "dw_min_width"], REGULARISED),
    ],
    "wind": [
        E(r"\mathbf u(\mathbf x,t)=\bar{\mathbf u}+\sigma_w\sqrt{\tfrac1M}\sum_{m=1}^{M}\left[A_m\cos(\mathbf k_m\!\cdot\!\mathbf x)+B_m\sin(\mathbf k_m\!\cdot\!\mathbf x)\right],\quad \mathbf k_m\sim\mathcal N(0,\,I/L^2)",
          "Spatially correlated indoor air motion (m/s): mean wind plus M random Fourier modes of correlation length L (m).",
          ["wind_mean", "wind_sigma", "wind_length", "wind_modes"], eq("wind", "ou")),
        E(r"A_m \leftarrow e^{-\Delta t/\tau_w}A_m+\sqrt{1-e^{-2\Delta t/\tau_w}}\;\xi,\quad \xi\sim\mathcal N(0,1)",
          "Wind mode dynamics: each mode amplitude is an Ornstein-Uhlenbeck process with time constant tau_w (s) and unit variance.",
          ["wind_tau"], eq("wind", "ou")),
        E(r"\sigma_w=0.1\,W_{20},\quad \sigma_u=\frac{\sigma_w}{(0.177+0.000823\,h)^{0.4}},\quad L_u=\frac{h}{(0.177+0.000823\,h)^{1.2}}",
          "Dryden gust scales: MIL-F-8785C low-altitude values at altitude h (ft) from the wind speed W_20 at 20 ft (m/s).",
          ["wind_w20"], eq("wind", "dryden")),
        E(r"\tau_u=\frac{L_u}{V},\quad V=\max\!\left(\lVert\bar{\mathbf u}-\mathbf v\rVert,\ V_{\mathrm{min}}\right)",
          "Gust filter time constant at air speed V; the floor V_min keeps it finite while hovering.",
          ["wind_dryden_vmin"], eq("wind", "dryden")),
    ],
    "motors": [
        E(r"T_{ss}=k^3\left(c_0+c_1V+c_2V^2+c_3V^3\right),\quad V=d\,v_{\mathrm{bat}}",
          "Thrust map: steady thrust (N) of one rotor at PWM duty d and battery voltage v_bat (V).",
          ["motor_thrust_coeffs"]),
        E(r"d=\min\!\left(\frac{V_{\mathrm{need}}}{v_{\mathrm{ref}}},\,1\right),\quad v_{\mathrm{ref}}=\begin{cases}v_{\mathrm{bat}}&\text{compensated}\\ V_{\mathrm{nom}}&\text{otherwise}\end{cases}",
          "PWM duty: the duty the firmware commands for the voltage V_need that gives the wanted thrust; with battery compensation it "
          "divides by the measured battery voltage.",
          ["pwm_battery_compensation", "pwm_v_nominal"]),
        E(r"d_q=\frac{1}{2^{b}}\left\lfloor\frac{\lfloor 65535\,d\rfloor}{2^{16-b}}\right\rfloor",
          "PWM quantisation: duty rounded to b bits (the firmware keeps a 16-bit ratio and shifts it down).",
          ["pwm_bits"], motor("pwm")),
        E(r"\omega\leftarrow\omega_{ss}+(\omega-\omega_{ss})\,e^{-\Delta t/(\tau_r\sqrt k)}",
          "Spin-up: first-order lag of time tau_r (s at k = 1) towards the steady speed omega_ss (rad/s).",
          ["motor_tau_rise"], motor("motor_lag")),
        E(r"\dot\omega=-c\left(\omega^2-\omega_{ss}^2\right)",
          "Spin-down: the rotor slows by drag only, with coefficient c (1/(rad/s)/s); coasting to a stop is dω/dt = -c ω^2.",
          ["motor_fall_coeff"], motor("motor_lag")),
        E(r"\lvert\dot\omega\rvert\le\dot\omega_{\mathrm{max}}/k",
          "Slew limit: how fast a rotor can change speed (rad/s^2 at k = 1).",
          ["motor_slew_max"], motor("motor_lag")),
        E(r"\omega_{\mathrm{out}}=\omega\sqrt{1+\sigma\,x},\quad x\leftarrow a\,x+\sqrt{1-a^2}\,\eta,\ a=e^{-\Delta t/(\tau_n\sqrt k)}",
          "Multiplicative thrust noise: x is a unit-variance Ornstein-Uhlenbeck process of correlation time tau_n (s), "
          "eta white noise.",
          ["motor_noise_std", "motor_noise_tau"], motor("thrust_noise")),
        E(r"v_{\mathrm{bat}}=\mathrm{OCV}(\mathrm{SoC})-r_0\,I-v_1,\quad \dot v_1=\frac{r_1I-v_1}{\tau_1},\quad \dot{\mathrm{SoC}}=-\frac{I}{Q}",
          "Battery sag at k = 1: open-circuit voltage minus an ohmic drop and an RC branch; the state of charge falls with "
          "the current I (A) and the capacity Q (A s).",
          ["battery_capacity_mah", "battery_soc0", "battery_r0", "battery_r1", "battery_tau1"], motor("battery")),
        E(r"I=I_{\mathrm{idle}}+\sum_{r=1}^{4}\frac{P(T_r)}{v_{\mathrm{bat}}},\quad P(T)=p_0+p_1T+p_2T^2",
          "Current drawn at k = 1: idle electronics plus the electrical power of each rotor at its thrust T_r (N).",
          ["battery_idle_current", "motor_power_coeffs"], motor("battery")),
    ],
    "joints": [
        E(r"\mathbf F=K\,\mathbf e+C\,\dot{\mathbf e},\quad K=\omega_b^2\,W^{-1},\quad C=2\zeta\,\omega_b\,W^{-1},\quad \omega_b=\frac{2\pi f}{\sqrt k}",
          "Compliant weld: a 6-axis spring-damper on the relative pose error e of the two modules; W is their effective "
          "inverse mass, f the first-mode frequency (Hz), zeta its damping ratio.",
          ["bushing_freq_hz", "bushing_damping_ratio"], COMPLIANT),
        E(r"\lVert\mathbf F\rVert>F_0\,k^3\quad\text{or}\quad\lVert\mathbf M\rVert>M_0\,k^4\ \Rightarrow\ \text{weld breaks}",
          "Weld breaking: a weld that carries more than its pull-off force F_0 (N) or moment M_0 (N m), scaled to the module size, breaks.",
          ["bushing_pull_off_force", "bushing_pull_off_moment"], all_(BREAKABLE, on("bushing_break"))),
    ],
    "sensors": [
        E(r"\sigma_d=\frac{n}{\sqrt{\Delta t}}",
          "IMU white noise: the per-sample standard deviation from the noise density n, sampled every dt.",
          ["imu_gyro_noise_density", "imu_acc_noise_density"], sensor("imu_noise")),
        E(r"\Delta b\sim\mathcal N\!\left(0,\ w^2\,\Delta t\right)",
          "Bias random walk: the bias changes by a Gaussian step each sample, std w sqrt(dt).",
          ["imu_gyro_bias_walk", "imu_acc_bias_walk"], sensor("imu_bias")),
        E(r"x_q=\mathrm{LSB}\cdot\mathrm{round}\!\left(\frac{\mathrm{clip}(x,\pm R)}{\mathrm{LSB}}\right),\quad \mathrm{LSB}=\frac{2R}{2^{b}}",
          "IMU quantisation: range clipping and b-bit rounding of each axis.",
          ["imu_gyro_range_dps", "imu_acc_range_g", "imu_bits"], sensor("imu_quantisation")),
        E(r"H(s)=\frac{1}{s^2/\omega_c^2+\sqrt2\,s/\omega_c+1},\quad \omega_c=2\pi f_c",
          "IMU low-pass: second-order Butterworth with cut-off f_c (Hz), as in the Crazyflie firmware.",
          ["imu_gyro_lpf_hz", "imu_acc_lpf_hz"], sensor("imu_filters")),
        E(r"\sigma_{\mathrm{axis}}=\frac{j}{\sqrt6}",
          "Positioning noise per axis (m): the jitter j is the RMS of successive 3-D differences.",
          ["mocap_jitter", "lighthouse_jitter"], all_(sensor("pos_noise"), any_(MOCAP, LIGHTHOUSE))),
        E(r"P_p\mathrel{+}=(q_{xy}\,\Delta t^2)^2,\quad P_v\mathrel{+}=(q_{xy}\,\Delta t)^2,\quad P_\theta\mathrel{+}=(q_{rp}\,\Delta t)^2",
          "EKF process noise: added to the position, velocity and attitude covariance each substep; z uses q_z, yaw uses q_psi.",
          ["ekf_proc_acc_xy", "ekf_proc_acc_z", "ekf_gyro_rp", "ekf_gyro_yaw"]),
    ],
    "controller": [
        E(r"\mathbf a=\mathbf a_d-K_P\,\mathbf e-K_D\,\dot{\mathbf e}-K_I\!\int\!\mathbf e\,dt,\quad K_P=\omega_p^2,\ K_D=2\zeta_p\omega_p,\ K_I=k_I\,\omega_p^3",
          "Position PID on the position error e: omega_p is pos_wn for an assembly and module_wn for a single module "
          "(both divided by sqrt(k) when pos_froude is on).",
          ["pos_wn", "module_wn", "pos_zeta", "ki_ratio", "pos_froude"]),
        E(r"\mathbf M=J\left(-K_R\,\mathbf e_R-K_W\,\boldsymbol\omega-K_{iR}\!\int\!\mathbf e_R\,dt\right)+\boldsymbol\omega\times J\boldsymbol\omega,\quad K_R=\omega_n^2,\ K_W=2\zeta\omega_n,\ K_{iR}=k_{iR}\,\omega_n^3",
          "Attitude loop: moment M (N m) from the attitude error e_R and body rate; omega_n is att_wn_rp (roll, pitch) or "
          "att_wn_yaw, divided by sqrt(k).",
          ["att_wn_rp", "att_wn_yaw", "att_zeta", "att_ki_ratio"]),
        E(r"\left\lvert K_{iR}\!\int\!\mathbf e_R\,dt\right\rvert\le K_R\,\theta_{\mathrm{max}}",
          "Anti-windup: the attitude integral may shift the equilibrium by at most theta_max.",
          ["att_i_max_deg"]),
        E(r"C(s)=\frac{\tau_c\,s+1}{\tau_c\,s/\alpha+1}",
          "Rotor-lag compensation on the thrust command: a lead that cancels a rotor of time constant tau_c (s at k = 1, "
          "times sqrt(k)); alpha caps the high-frequency gain.",
          ["motor_lag_comp", "motor_lag_comp_gain"]),
        E(r"\Delta_i=\frac{1}{d_{\mathrm{max}}}\sum_{j\in\mathcal N(i)}\left[k_p\,(\mathbf e_j-\mathbf e_i)+k_d\,(\dot{\mathbf e}_j-\dot{\mathbf e}_i)\right]",
          "Distributed coordination: each module adds Delta_i (m/s^2) to its acceleration reference, from the errors of "
          "its docked neighbours; d_max is the largest neighbour count.",
          ["coordination_kp", "coordination_kd"], eq("controller", "distributed")),
    ],
}

# Symbol of a setting in the equations above (LaTeX).
SYMBOLS = {
    "aero_blade_slope": "b", "air_density": r"\rho", "aero_rotor_drag_kd": "k_d", "aero_flap_k": r"k_{\mathrm{flap}}",
    "ground_kb": "K_b", "ground_spacing": r"\hat d", "ground_max": r"G_{\mathrm{max}}", "ground_range": r"\hat z_{\mathrm{range}}",
    "ceiling_z": "z_c", "ceiling_max": r"C_{\mathrm{max}}", "jet_speed_tau": r"\tau_j", "drag_frame_cd": "C_D",
    "drag_frame_area": "A_i", "drag_rod_cd": "C_D", "dw_thrust_cap": "T", "dw_dz_ramp": r"\Delta z_{\mathrm{ramp}}",
    "dw_min_width": "w",
    "wind_mean": r"\bar{\mathbf u}", "wind_sigma": r"\sigma_w", "wind_tau": r"\tau_w", "wind_length": "L",
    "wind_modes": "M", "wind_w20": "W_{20}", "wind_dryden_vmin": r"V_{\mathrm{min}}",
    "motor_thrust_coeffs": r"c_0\ldots c_3", "pwm_v_nominal": r"V_{\mathrm{nom}}", "pwm_bits": "b",
    "motor_tau_rise": r"\tau_r", "motor_fall_coeff": "c", "motor_slew_max": r"\dot\omega_{\mathrm{max}}",
    "motor_noise_std": r"\sigma", "motor_noise_tau": r"\tau_n", "battery_capacity_mah": "Q",
    "battery_soc0": r"\mathrm{SoC}_0", "battery_r0": "r_0", "battery_r1": "r_1", "battery_tau1": r"\tau_1",
    "battery_idle_current": r"I_{\mathrm{idle}}", "motor_power_coeffs": r"p_0\ldots p_2",
    "bushing_freq_hz": "f", "bushing_damping_ratio": r"\zeta", "bushing_pull_off_force": "F_0",
    "bushing_pull_off_moment": "M_0",
    "imu_gyro_noise_density": "n_g", "imu_acc_noise_density": "n_a", "imu_gyro_bias_walk": "w_g",
    "imu_acc_bias_walk": "w_a", "imu_gyro_range_dps": "R_g", "imu_acc_range_g": "R_a", "imu_bits": "b",
    "imu_gyro_lpf_hz": "f_{c,g}", "imu_acc_lpf_hz": "f_{c,a}", "mocap_jitter": "j", "lighthouse_jitter": "j",
    "ekf_proc_acc_xy": "q_{xy}", "ekf_proc_acc_z": "q_z", "ekf_gyro_rp": "q_{rp}", "ekf_gyro_yaw": r"q_\psi",
    "pos_wn": r"\omega_p", "module_wn": r"\omega_p", "pos_zeta": r"\zeta_p", "ki_ratio": "k_I",
    "att_wn_rp": r"\omega_n", "att_wn_yaw": r"\omega_n", "att_zeta": r"\zeta", "att_ki_ratio": "k_{iR}",
    "att_i_max_deg": r"\theta_{\mathrm{max}}", "motor_lag_comp": r"\tau_c", "motor_lag_comp_gain": r"\alpha",
    "coordination_kp": "k_p", "coordination_kd": "k_d",
}


def _check_equations():
    essential = {f.name for f in FIELDS if f.level == "essential"}
    for group, eqs in EQUATIONS.items():
        names = {f.name for f in FIELDS if f.group == group} | essential
        for e in eqs:
            assert e["tex"].strip() and e["note"].strip(), (group, e)
            assert set(e["fields"]) <= names, (group, set(e["fields"]) - names)
    assert all(n in BY_NAME for n in SYMBOLS), [n for n in SYMBOLS if n not in BY_NAME]


_check_equations()


# ------------------------------------------------------------------ presentation
LABELS = {
    "task": "Task", "sim": "Physics engine", "cage": "Cage", "fractal": "Fractal levels",
    "triangle_connect": "Triangles dock by", "tilt": "Rotor tilt", "drone_scale": "Drone scale",
    "failure": "Failure", "fail_modules": "Failing modules", "fail_z": "Failure height", "outage": "Thrust kept",
    "outage_t": "How long they fail", "circle": "Circle", "radius": "Radius", "laps": "Laps", "lap_t": "Time per lap",
    "waypoints": "Points of the path", "path_speed": "Speed on the path", "path_pause": "Wait at each point", "path_heading": "Its front points",
    "seed": "Seed of the noise", "experiment": "Experiment", "include": "Fly together", "include_gap": "Gap between structures", "include_order": "Take off", "realism": "Realism",
    "meet_z": "Docking height", "rise_t": "Rise time", "close_t": "Time to close in",
    "z0": "Start height", "snap_gap": "Snap when closer than",
    "hover_target": "Hover target", "hover_duration": "Hover duration", "hover_tol": "Hover tolerance",
    "hover_ctrl_freq": "Stock PID rate", "freq": "Control rate", "physics_hz": "Physics rate", "max_t": "Time limit",
    "ki_ratio": "Integral ratio",
    "pos_zeta": "Position damping", "att_wn_rp": "Attitude bandwidth, roll/pitch", "att_wn_yaw": "Attitude bandwidth, yaw",
    "att_zeta": "Attitude damping", "max_tilt_deg": "Max tilt",
    "module_collisions": "Module collisions",  "layers": "Replay layers",
    "replay_rate": "Replay frame rate", "save_log": "Save flight log", "log_rate": "Log rate",
    "cage_color": "Cage colour", "box_size": "Size of a box", "tetra_edge": "Edge of a tetrahedron", "triangle_edge": "Edge of a triangle",
    "hex_edge": "Edge of a hexagon", "dodeca_edge": "Edge of a dodecahedron", "tile_edge": "Edge of a tile", "prism_height": "Height of a cage", "cage_mass": "Weight of a cage",
    "cage_rod_radius": "Radius of the rods", "rod_wall": "Wall of the rods", "strut_radius": "Radius of the struts", "strut_plate_radius": "Radius of the middle plate", "strut_corners": "Corners with a strut",
    "cage_clearance": "Free space around the drone", "fill": "Keep", "layout": "Layout", "mocap_hz": "Camera rate", "lighthouse_hz": "Laser rate",
    "uwb_hz": "Radio rate", "bushing_freq_hz": "Joint stiffness", "check_hover_cm": "Off its place",
    "recover_pos_tol": "Back in place within", "recover_vel_tol": "Still below", "recover_tilt_deg": "Level within",
    "recover_rate_tol": "Turning below",
    "elastic_young": "Cage stiffness", "elastic_shear": "Cage twist stiffness", "elastic_damping": "Cage damping",
    "strut_young": "Strut stiffness", "strut_shear": "Strut twist stiffness",
    "elastic_dock_stiffness": "Stiffness of a latch", "elastic_dock_angular_stiffness": "Twist stiffness of a latch",
    "check_slot_cm": "Out of shape",
    "check_recover_margin": "Recovery height margin", "check_final_cm": "Off its place at the end", "check_path_cm": "Off the path",
    "check_circle_cm": "Off the circle", "check_land_cm": "Landed height", "check_land_tilt_deg": "Landed tilt",
    "check_land_speed": "Landed speed", "att_ki_ratio": "Attitude integral ratio", "att_i_max_deg": "Attitude integral cap",
    "motor_lag_comp": "Rotor-lag compensation", "motor_lag_comp_gain": "Rotor-lag compensation gain",
    "aero": "Air model", "structure": "What bends", "actuators": "Motor model", "sensing": "What the controllers know",
    "actuator_effects": "What it includes", "aero_effects": "What it includes", "sensor_effects": "What it includes",
    "pos_wn": "Assembly position bandwidth", "module_wn": "Module position bandwidth",
    "stage_gap": "Gap while waiting", "jet_gain": "Strength of the jets",
    "ceiling_z": "Ceiling height", "wind_mean": "Steady wind", "wind_sigma": "Draft strength",
    "wind_w20": "Gust wind speed", "motor_tau_rise": "Motor spin-up time", "battery_soc0": "Charge at take-off",
    "motor_noise_std": "Thrust noise", "spread_mass": "Weight differences", "spread_com_mm": "Off-centre mass",
    "spread_kf": "Thrust differences", "mocap_latency": "Camera delay", "mocap_dropout": "Missed camera updates",
    "lighthouse_bias": "Steady laser error", "uwb_std": "Radio noise", "bushing_break": "Joints can break",
    "bushing_pull_off_force": "Joint breaking force", "bushing_pull_off_moment": "Joint breaking twist",
    "ns_spacing": "Cell size", "ns_max_cells": "Most cells", "ns_backend": "Computed by", "ns_threads": "Threads",
    "ns_wake_length": "Grid below the rotors",
    "stage_spacing": "Spread while waiting", "stage_clearance": "Height above the floor while waiting", "start_spacing": "Spread on the floor", "climb_rate": "Speed to the failure height",
    "land_speed": "Speed of the descent", "land_speed_low": "Speed near the floor", "land_slow_below": "Slow below",
    # the numbers of a drone, which the Fly page lists one below the other
    "drone_mass": "Weight with battery", "drone_inertia": "Inertia", "drone_arm": "Middle to motor", "prop_radius": "Propeller radius", "rotor_kf": "Thrust over speed squared", "rotor_km": "Torque over speed squared",
    "rotor_max_thrust": "Most thrust of a motor", "body_radius": "Radius of the body", "body_height": "Height of the body", "motor_fall_coeff": "Motor spin-down", "motor_slew_max": "Fastest change of speed",
    "motor_thrust_coeffs": "Thrust over voltage", "motor_power_coeffs": "Power over thrust", "motor_noise_tau": "Length of the noise", "rotor_inertia_jr": "Inertia of a rotor", "imbalance_mue": "Imbalance of a rotor",
    "pwm_bits": "Steps of the motor driver", "pwm_battery_compensation": "Allows for a low battery", "pwm_v_nominal": "Voltage it expects", "battery_cells": "Battery cells", "battery_capacity_mah": "Battery capacity",
    "battery_r0": "Battery resistance", "battery_r1": "Battery resistance, slow part", "battery_tau1": "Delay of the slow part", "battery_idle_current": "Current of the electronics",
    "spread_km": "Torque differences", "spread_tilt_deg": "Crooked rotors",
    "aero_blade_slope": "Loss of thrust when climbing", "aero_rotor_drag_kd": "Drag of a rotor", "aero_flap_k": "Flapping of a rotor", "ground_spacing": "Motor to motor, in propeller radii", "jet_length": "Middle to a jet",
    "drag_frame_cd": "Drag coefficient of the body", "drag_frame_area": "Area of the body", "fitted_ground": "Ground effect, simple model", "fitted_drag": "Drag, simple model", "fitted_downwash": "Downwash, simple model",
    "imu_gyro_noise_density": "Gyroscope noise", "imu_acc_noise_density": "Accelerometer noise", "imu_gyro_bias_walk": "Gyroscope drift", "imu_acc_bias_walk": "Accelerometer drift", "imu_gyro_bias0": "Gyroscope offset",
    "imu_acc_bias0": "Accelerometer offset", "imu_scale_std": "Scale error", "imu_misalign_std": "Crooked axes", "imu_gyro_range_dps": "Gyroscope range", "imu_acc_range_g": "Accelerometer range", "imu_bits": "Steps of the sensor, in bits",
    "imu_gyro_lpf_hz": "Gyroscope filter", "imu_acc_lpf_hz": "Accelerometer filter",
    "cluster": "Fly on a cluster", "cluster_wait": "Wait for the cluster", "cluster_collect": "Job to collect",
    "cluster_options": "Options of the job", "print_every": "Time between status lines", "summary_json": "Extra summary file",
    "results_prune": "Runs to delete", "allocation": "How thrust is shared", "local_att_wn": "Attitude bandwidth of a docked module",
    "coordination_kp": "Evening out positions", "coordination_kd": "Evening out speeds", "pos_froude": "Slower for large modules",
    "assembly_rate": "Flown by the attitude of", "carry_integral": "Keep what the approach learnt", "assembly_rolloff_hz": "Filter against shaking joints", "module_rolloff_hz": "Filter against shaking in the cage",
    "yaw_rolloff_hz": "Filter of the heading commands", "ground_kb": "Air cushion near the ground", "ground_max": "Most extra lift near the ground",
    "ground_range": "Reach of the ground effect", "ceiling_max": "Most extra lift below a ceiling", "jet_bd": "Strength of a jet far below",
    "jet_z0": "Origin of a jet", "jet_spread": "Widening of a jet", "jet_merge_start": "Where the four jets begin to merge",
    "jet_merge": "Where the four jets are one", "jet_range": "Reach of a jet", "jet_cutoff": "Reach of a jet to the side",
    "jet_max_delay": "Memory of the wake", "jet_speed_tau": "Smoothing of the wake's speed", "jet_ti_axial": "Gusts along a jet",
    "jet_ti_lateral": "Gusts across a jet", "jet_time_scale": "Length of the gusts in a jet", "drag_rod_cd": "Drag coefficient of the rods",
    "drag_rod_segments": "Pieces of a rod for its drag", "dw_thrust_cap": "Limit of the downwash",
    "dw_dz_ramp": "Distance until the downwash is full", "dw_min_width": "Narrowest downwash", "wind_tau": "Duration of a draft",
    "wind_length": "Size of a draft", "wind_modes": "Waves the wind is built from", "wind_dryden_vmin": "Lowest air speed for gusts",
    "mocap_jitter": "Camera jitter", "mocap_att_std": "Camera error of angles", "lighthouse_latency": "Laser delay",
    "lighthouse_jitter": "Laser jitter", "lighthouse_att_std": "Laser error of angles",
    "lighthouse_bias_length": "Distance over which the laser error changes", "lighthouse_dropout": "Missed laser updates",
    "uwb_latency": "Radio delay", "ekf_acc_model": "Filter: use of the accelerometer", "ekf_acc_bias": "Filter: finds the accelerometer's error",
    "ekf_acc_bias_walk": "Filter: drift of that error", "ekf_init_acc_bias": "Filter: that error at take-off",
    "ekf_proc_acc_xy": "Filter: unexpected sideways push", "ekf_proc_acc_z": "Filter: unexpected vertical push",
    "ekf_gyro_rp": "Filter: gyro noise in roll and pitch", "ekf_gyro_yaw": "Filter: gyro noise in yaw",
    "ekf_pos_std": "Filter: doubt about positions", "ekf_quat_std": "Filter: doubt about angles",
    "ekf_init_pos_xy": "Filter: doubt at the start, sideways", "ekf_init_pos_z": "Filter: doubt at the start, height",
    "ekf_init_vel": "Filter: doubt at the start, speed", "ekf_init_att": "Filter: doubt at the start, angles",
    "ekf_att_reset": "Filter: when the angles restart", "bushing_damping_ratio": "Joint damping",
    "bushing_capture_t": "Time a joint takes to pull in", "elastic_modes": "Bending shapes of a cage",
    "elastic_strain_limit": "Most bending of a cage", "elastic_contact_stiffness": "Contact stiffness", "elastic_contact_damping": "Contact damping",
    "elastic_contact_friction": "Contact friction", "elastic_capture_t": "Time a latch takes to pull in",
    "ns_adaptive_domain": "Grid grows with the wake", "ns_farfield_ratio": "Larger cells far away", "ns_padding": "Extra grid around the modules",
    "ns_boundary_speed": "Air speed allowed at the edge", "ns_cfl": "Cells the air crosses in a step", "ns_max_substeps": "Most steps of the flow",
    "ns_timestep": "Choice of the time step", "ns_fft_threads": "Threads for the pressure", "ns_farfield_backend": "What computes the outer grid",
    "ns_regrid_ratio": "When the grid shrinks", "ns_regrid_interval": "Time between two shrinks", "ns_regrid_block": "Cells the grid grows by",
    "air_viscosity": "Viscosity of the air", "smoke_flow": "Air that carries the smoke", "smoke_rate": "Amount of smoke",
    "smoke_life": "Life of a puff of smoke", "smoke_max": "Most smoke particles", "arrow_length": "Length of a thrust arrow",
    "aero_arrow_length": "Length of an air-force arrow", "gui": "Live window", "plume": "Air drawn in the live window",
    "record": "Record the live window", "live_plot_rate": "Rate of the live plot", "plume_rate": "Rate of the drawn air",
    "plume_levels": "Forces at which lines are drawn", "replay_dir": "Folder to open", "replay_port": "Port of the viewer",
    "simulate_dir": "Folder of the Fly page's runs", "replay_video": "Video file", "replay_video_speed": "Speed of the video",
    "replay_video_panel": "Plots in the video", "replay_show": "What the video shows", "replay_video_size": "Size of the video",
    "replay_video_scale": "Sharpness of the video", "drone_test": "Test of a drone", "testbench_accept": "Accept this version",
    "gate_scenarios": "Files of the gate", "gate_variants": "Missions of the gate", "scorecard_only": "Entries to run",
    "scorecard_entries": "Entries of the scorecard", "batch_flights": "Flights in a batch", "batch_record": "Flights of a batch to record",
    "batch_device": "Where a batch is computed", "ablation_seeds": "Seeds of the ablation", "ablation_scenarios": "Files of the ablation",
    "ablation_backend": "Physics engine of the ablation", "ensemble_reuse": "Keep flights that still hold",
    "ensemble_workers": "Flights at the same time", "ensemble_limit": "Longest study on this computer",
    "ensemble_timeout": "Longest time of one flight", "ensemble_peak_rss_mb": "Memory of one flight",
    "ensemble_mem_reserve_mb": "Memory to leave free", "flights_folder": "Folder of the recorded flights",
    "flights_horizon": "Length of a prediction", "flights_stride": "Samples between predictions", "flights_cases": "Variants to compare",
    "physics_benchmark_duration": "Time that is measured", "physics_benchmark_warmup": "Time flown before measuring",
    "physics_benchmark_profile": "Save which functions take the time", "ros2_rate": "ROS 2: rate", "ros2_lockstep": "ROS 2: wait at every step",
    "ros2_timeout": "ROS 2: longest silence",
}
# One switch of `*_effects` each
EFFECT_LABELS = {
    "inflow": "Thrust changes with the air speed", "vrs": "Sinking into its own wash", "rotor_drag": "Drag of the rotors", "ground": "Ground effect", "jets": "Jets between modules",
    "jet_delay": "Jets arrive late", "turbulence": "Gusts in the jets", "body_drag": "Drag of cage and body",
    "motor_lag": "Motors need time", "thrust_noise": "Noise in the thrust", "pwm": "Steps of the motor driver", "battery": "Battery sags", "unit_spread": "Differences between drones", "imbalance": "Rotors out of balance",
    "rotor_inertia": "Rotors push back as they speed up",
    "imu_noise": "Noise of the motion sensor", "imu_bias": "Offset of the motion sensor", "imu_scale": "Scale and axes a little off", "imu_quantisation": "Steps of the motion sensor", "imu_vibration": "Shaking from the rotors",
    "imu_filters": "Filters of the motion sensor", "pos_noise": "Noise of the position", "pos_bias": "Offset of the position", "pos_latency": "Position arrives late", "pos_dropouts": "Position goes missing",
}
WORDS = {"imu": "IMU", "ekf": "EKF", "pwm": "PWM", "uwb": "UWB", "ns": "NS", "dw": "downwash",
         "cd": "Cd", "kd": "kd", "kf": "kf", "km": "km", "ti": "TI", "cfl": "CFL", "fft": "FFT", "lpf": "low-pass",
         "soc0": "SoC at start", "dps": "", "jr": "J_r", "hz": "", "mah": "", "mue": "m_u e", "com": "CoM",
         "rp": "roll/pitch", "vrs": "vortex ring state", "bd": "Bd", "z0": "z0", "r0": "R0", "r1": "R1",
         "tau1": "tau1", "w20": "W20", "xy": "xy", "deg": "", "cm": "", "mm": "", "mb": "", "g": "", "t": "time",
         "dz": "dz", "kp": "kp", "wn": "bandwidth", "vmin": "min speed"}


def label(name):
    if name in LABELS:
        return LABELS[name]
    words = [WORDS.get(w, w) for w in name.split("_")]
    text = " ".join(w for w in words if w)
    return text[:1].upper() + text[1:]


WIDGETS = {"cage": "select", "include": "files", "layers": "checklist", "fail_modules": "failure",
           "drone_scale": "scale", "seed": "seed", "ceiling_z": "ceiling", "rows": "rows", "waypoints": "path", "cage_color": "color", "sim": "engines", "drone": "select",
           **dict.fromkeys(EFFECTS, "checklist"),
           **dict.fromkeys(("hover_target", "box_size", "wind_mean", "drag_frame_area"), "vector")}
CHOICES_UI = {"task": ["dock", "hover"], "ns_farfield_ratio": [1, 2, 4, 8]}
RANGES = {"outage": (0, 1, 0.01), "battery_soc0": (0, 1, 0.01), "elastic_damping": (0, None, 0.001),
          "size": (1, None, 1), "fractal": (1, None, 1), "laps": (1, None, 1), "replay_rate": (1, None, 1)}


def widget(f):
    if f.name in WIDGETS:
        return WIDGETS[f.name]
    if choices := CHOICES_UI.get(f.name, f.choices):
        # Segments only when the labels fit one row of the form column (~30 characters); an `auto` option shows
        # its resolved value too ("Auto · Compliant"), so it counts longer. Otherwise a dropdown.
        width = sum(len(str(c)) + (12 if c == "auto" else 0) for c in choices) + 5 * f.nullable
        return "segments" if len(choices) + f.nullable <= 4 and width <= 30 else "select"
    if f.kind == "bool":
        return "segments" if f.nullable else "switch"
    if f.kind == "list":
        return "list"
    if f.elem_type in (int, float):
        return "slider" if f.name in RANGES and RANGES[f.name][1] is not None else "number"
    return "text"


def field_json(f):
    minimum, maximum, step = RANGES.get(f.name, (None, None, 1 if f.elem_type is int else "any"))
    return dict(name=f.name, default=f.default, default_text=rules.value_text(f.default), help=f.help, source=references.linked(f.source), group=f.group, level=f.level, choices=list(f.choices),
                kind=f.kind, type=f.elem_type.__name__, nullable=f.nullable, unit=f.unit, label=label(f.name),
                widget=widget(f), symbol=SYMBOLS.get(f.name), cages=list(f.cages), min=minimum, max=maximum, step=step,
                drone=bool(f.drone), grows=bool(f.grows), per_mission=f.per_mission, when=f.when, when_text=rules.text(f.when) if f.when else "",
                selection=list(EFFECTS.get(f.name, LAYERS if f.name == "layers" else ())),
                auto=dict(zip(("ideal", "full"), MODEL_DEFAULTS[f.name])) if f.name in MODEL_DEFAULTS else None)


def catalog():
    """The page's catalog: sections in order, hidden fields with reasons, and what the controls need."""
    return dict(sections=[{**s, "equations": EQUATIONS.get(s["id"], [])} for s in SECTIONS],
                groups=[dict(id=g, title=title, about=about, equations=EQUATIONS.get(g, [])) for g, (title, about) in GROUPS.items()],        # for the reference
                hidden={f.name: hidden_reason(f.name) for f in FIELDS if hidden_reason(f.name)},
                choices=CHOICES_UI, effects=EFFECT_LABELS, cage_layouts=CAGE_LAYOUTS, tilings=list(TILINGS), layers=list(LAYERS),
                # setting -> material -> its properties: a material of your own starts from the one picked before
                materials={pick: {name: {p: float(f"{m[of].value:.3g}") for p, of in own.items()}
                                  for name, m in materials.MATERIALS.items()} for pick, own in materials.OF.items()},
                tiers=dict(enumerate(CHAPTERS, 1)), vary=dict(can=vary.CAN, questions=vary.QUESTIONS),
                engines_missing={e: why for e in BY_NAME["sim"].choices if (why := sims.missing(e))})


def fields_payload():
    """GET /api/fields. The settings are the same as long as the program runs; their sources link to the list of works, which may change."""
    return _payload(references.LIST.stat().st_mtime_ns)


@functools.lru_cache(maxsize=1)
def _payload(_changed):
    return dict(fields=[field_json(f) for f in FIELDS], ui=catalog())
