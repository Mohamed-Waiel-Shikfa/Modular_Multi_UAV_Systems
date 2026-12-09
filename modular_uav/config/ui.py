"""Field catalog for the Simulate page and its declarative controls.

Every registered field appears in the form or has a reason in HIDDEN. Visibility
rules read effective model choices. Explicit values stay discoverable even when
their model is inactive.
"""
import re

from modular_uav.config.fields import BY_NAME, CAGE_LAYOUTS, EFFECTS, FIELDS, LAYERS, MODEL_DEFAULTS, TILINGS


def eq(f, v):
    return {"field": f, "eq": v}


def isin(f, *v):
    return {"field": f, "in": list(v)}


def all_(*rules):
    return {"all": [r for r in rules if r]}


def any_(*rules):
    return {"any": list(rules)}


DOCK = eq("task", "dock")
ON = lambda f: eq(f, True)                                     # noqa: E731
ELASTIC = eq("structure", "elastic")
NS = eq("aero", "navier_stokes")
SIZED = ("square", "triangle", "rhombus", "hexagon", "pyramid", "rings")

# Per-field show-if rules (fields absent here are shown whenever their section is).
SHOW = {
    # tier 1
    "tiling": eq("cage", "tiling"),
    "layout": DOCK,
    "size": all_(DOCK, isin("layout", *SIZED)),
    "rows": all_(DOCK, eq("layout", "rows")),
    "fill": DOCK,
    "fractal": all_(DOCK, {"field": "cage", "neq": "tiling"}),
    "triangle_connect": eq("cage", "triangle"),
    "tilt": eq("cage", "dodeca"),
    "drone_scale": DOCK,
    "failure": DOCK, "circle": DOCK,
    "fail_modules": all_(DOCK, ON("failure")), "fail_z": all_(DOCK, ON("failure")),
    "outage": all_(DOCK, ON("failure")), "outage_t": all_(DOCK, ON("failure")),
    "radius": all_(DOCK, ON("circle")), "laps": all_(DOCK, ON("circle")), "lap_t": all_(DOCK, ON("circle")),
    "include_gap": {"field": "include", "set": True},
    **{f: eq("task", "hover") for f in ("hover_target", "hover_duration", "hover_controller", "hover_ctrl_freq",
                                         "hover_tol")},
    "hover_ctrl_freq": all_(eq("task", "hover"), {"field": "hover_controller", "neq": "geometric"}),
    # tier 2
    "controller_workers": {"field": "controller_executor", "neq": "serial"},
    "coordination_kp": eq("controller", "distributed"), "coordination_kd": eq("controller", "distributed"),
    "tile_edge": eq("cage", "tiling"), "rod_density": eq("cage", "tiling"),
    **{f.name: isin("cage", *f.cages) for f in FIELDS if f.cages and f.group == "module" and f.name not in
       ("tiling", "triangle_connect", "tilt")},
    "prism_height": isin("cage", "triangle", "hex", "tiling"),
    "physics_workers": eq("physics_implementation", "optimised_threads"),
    # tier 5
    **{f: {"field": "layers", "neq": ["none"]} for f in ("replay_rate", "smoke_rate", "smoke_life", "smoke_max",
                                                         "smoke_flow", "arrow_length", "aero_arrow_length")},
    "log_rate": ON("save_log"),
}


def tuning(field, effect, *details, when=None):
    active = {"field": field, "includes": effect}
    return only(all_(when, active) if when else active, *details)


def only(rule, *names):
    for n in names:
        SHOW[n] = rule
    return list(names)


MOCAP, LIGHTHOUSE, UWB = (eq("positioning", p) for p in ("mocap", "lighthouse", "uwb"))
ANALYTIC = eq("aero", "analytic")
REGULARISED = eq("aero", "regularised")
COMPLIANT = eq("structure", "compliant")
CRAZYFLIE = eq("actuators", "crazyflie")
ONBOARD = eq("sensing", "onboard")
WIND = isin("wind", "mean", "ou", "dryden")
SHOW["physics_hz"] = any_(ANALYTIC, COMPLIANT, CRAZYFLIE, ONBOARD, WIND)


def S(id, title, about, tier, items, show=None, open=False, subs=None):
    return dict(id=id, title=title, about=about, tier=tier, fields=items, show=show, open=open, subs=subs or [])


def advanced(items, show=None):
    return dict(id="advanced", title="Advanced", fields=items, show=show)


SECTIONS = [
    S("scenario", "Scenario", "What flies, in which simulator, and the mission it flies.", 1, [
        "task", "cage", "tiling", "layout", "size", "rows", "fill", "fractal", "triangle_connect", "tilt",
        "drone_scale", "failure", "fail_modules", "fail_z", "outage", "outage_t", "circle", "radius", "laps", "lap_t",
        "hover_target", "hover_duration", "hover_controller", "hover_ctrl_freq", "hover_tol",
        "sim", "seed", "include", "include_gap"], open=True),
    S("models", "Model", "The preset and the five model choices it sets; each choice can be overridden.", 1,
      ["realism", *MODEL_DEFAULTS], open=True),
    S("approach", "Approach and docking", "Take-off, staging, convergence and the snap that welds neighbours.", 2, [
        "meet_z", "rise_t", "close_t", "hover_t", "start_spacing", "z0", "stage_spacing", "stage_gap",
        "stage_clearance", "snap_gap", "snap_timeout"], show=DOCK),
    S("failure", "Failure details", "Hold before the failure and what counts as recovered.", 2, [
        "hold_t", "final_t", "recover_pos_tol", "recover_vel_tol", "recover_tilt_deg", "recover_rate_tol"],
      show=all_(DOCK, ON("failure"))),
    S("land", "Climb and landing", "Climb to the failure height and the two-speed descent.", 2, [
        "climb_rate", "land_speed", "land_speed_low", "land_slow_below"], show=DOCK),
    S("controller", "Controller", "Geometric SE(3) PID: architecture, gains and worker execution.", 2, [
        "controller", "controller_executor", "controller_workers", "coordination_kp", "coordination_kd",
        "pos_wn", "module_wn", "pos_zeta", "pos_froude", "ki_ratio", "assembly_rate", "carry_integral",
        "att_wn_rp", "att_wn_yaw", "att_zeta", "att_ki_ratio", "motor_lag_comp", "motor_lag_comp_gain",
        "assembly_rolloff_hz", "att_i_max_deg", "allocation", "max_tilt_deg"]),
    S("checks", "Self-checks", "Pass/fail thresholds; the run exits 0 only if every check passes.", 2, [
        "check_hover_cm", "check_slot_cm", "check_upset_deg", "check_upset_drop", "check_recover_margin",
        "check_final_cm", "check_circle_cm", "check_land_cm", "check_land_tilt_deg", "check_land_speed"],
      show=DOCK),
    S("geometry", "Module and cage geometry", "Cage sizes, mass and rods of the chosen cage.", 2, [
        "box_size", "tetra_edge", "triangle_edge", "hex_edge", "dodeca_edge", "prism_height", "tile_edge",
        "rod_density", "cage_mass", "cage_rod_radius", "cage_clearance", "cage_color"]),
    S("aerodynamics", "Aerodynamics", "Rotor thrust and drag, ground and ceiling, jets between modules, frame and cage drag.", 3, [
        *only(ANALYTIC, "aero_effects", "ceiling_z"),
    ], show=any_(ANALYTIC, REGULARISED, NS, ELASTIC, WIND), subs=[advanced([
        *only(REGULARISED, "dw_thrust_cap", "dw_dz_ramp", "dw_min_width"),
        *only(any_(ANALYTIC, NS, ELASTIC, WIND), "air_density", "drag_frame_cd", "drag_frame_area", "drag_rod_cd"),
        *tuning("aero_effects", "inflow", "aero_blade_slope", when=ANALYTIC),
        *tuning("aero_effects", "rotor_drag", "aero_rotor_drag_kd", "aero_flap_k", when=ANALYTIC),
        *tuning("aero_effects", "ground", "ground_kb", "ground_spacing", "ground_max", "ground_range", when=ANALYTIC),
        *only(all_(ANALYTIC, {"field": "ceiling_z", "set": True}), "ceiling_max"),
        *tuning("aero_effects", "jets", "jet_length", "jet_bd", "jet_z0", "jet_spread", "jet_merge",
                "jet_merge_start", "jet_gain", "jet_range", "jet_cutoff", "aero_parallel_min", when=ANALYTIC),
        *tuning("aero_effects", "jet_delay", "jet_max_delay", "jet_speed_tau",
                when=all_(ANALYTIC, {"field": "aero_effects", "includes": "jets"})),
        *tuning("aero_effects", "turbulence", "jet_ti_axial", "jet_ti_lateral", "jet_time_scale",
                when=all_(ANALYTIC, {"field": "aero_effects", "includes": "jets"})),
        *tuning("aero_effects", "body_drag", "drag_rod_segments", when=all_(ANALYTIC, {"field": "structure", "neq": "elastic"})),
    ])]),
    S("wind", "Wind", "Ambient air motion the modules fly in.", 3, ["wind_mean"], show=WIND, subs=[advanced([
        *only(eq("wind", "ou"), "wind_sigma", "wind_tau", "wind_length", "wind_modes"),
        *only(eq("wind", "dryden"), "wind_w20", "wind_dryden_vmin"),
    ])]),
    S("actuators", "Actuators", "Motor lag, thrust map, noise, PWM and battery.", 3, ["actuator_effects"], show=CRAZYFLIE, subs=[advanced([
        *tuning("actuator_effects", "motor_lag", "motor_tau_rise", "motor_fall_coeff", "motor_slew_max"),
        "motor_thrust_coeffs", "motor_power_coeffs",
        *tuning("actuator_effects", "thrust_noise", "motor_noise_std", "motor_noise_tau"),
        *tuning("actuator_effects", "pwm", "pwm_bits"), "pwm_battery_compensation", "pwm_v_nominal",
        *tuning("actuator_effects", "battery", "battery_capacity_mah", "battery_soc0", "battery_r0", "battery_r1",
                "battery_tau1", "battery_idle_current"),
        *tuning("actuator_effects", "unit_spread", "spread_kf", "spread_km", "spread_tilt_deg", "spread_mass", "spread_com_mm"),
        *tuning("actuator_effects", "imbalance", "imbalance_mue"),
        *tuning("actuator_effects", "rotor_inertia", "rotor_inertia_jr"),
    ])]),
    S("structure", "Structure", "How docked modules are held together.", 3, [
        "module_collisions", *only(COMPLIANT, "bushing_break"),
    ], show=DOCK, subs=[advanced([
        *only(COMPLIANT, "bushing_freq_hz", "bushing_damping_ratio", "bushing_capture_t"),
        *only(all_(COMPLIANT, ON("bushing_break")), "bushing_pull_off_force", "bushing_pull_off_moment"),
        *only(ELASTIC, *(f.name for f in FIELDS if f.name.startswith("elastic_"))),
    ])]),
    S("sensing", "Sensing", "IMU, positioning system and onboard estimator.", 3, ["positioning", "sensor_effects"], show=ONBOARD, subs=[advanced([
        *tuning("sensor_effects", "imu_noise", "imu_gyro_noise_density", "imu_acc_noise_density"),
        *tuning("sensor_effects", "imu_bias", "imu_gyro_bias_walk", "imu_acc_bias_walk", "imu_gyro_bias0", "imu_acc_bias0"),
        *tuning("sensor_effects", "imu_scale", "imu_scale_std", "imu_misalign_std"),
        "imu_gyro_range_dps", "imu_acc_range_g", *tuning("sensor_effects", "imu_quantisation", "imu_bits"),
        *tuning("sensor_effects", "imu_filters", "imu_gyro_lpf_hz", "imu_acc_lpf_hz"),
        *only(MOCAP, "mocap_hz"), *tuning("sensor_effects", "pos_latency", "mocap_latency", when=MOCAP),
        *tuning("sensor_effects", "pos_noise", "mocap_jitter", "mocap_att_std", when=MOCAP),
        *tuning("sensor_effects", "pos_dropouts", "mocap_dropout", when=MOCAP),
        *only(LIGHTHOUSE, "lighthouse_hz"), *tuning("sensor_effects", "pos_latency", "lighthouse_latency", when=LIGHTHOUSE),
        *tuning("sensor_effects", "pos_noise", "lighthouse_jitter", "lighthouse_att_std", when=LIGHTHOUSE),
        *tuning("sensor_effects", "pos_bias", "lighthouse_bias", "lighthouse_bias_length", when=LIGHTHOUSE),
        *tuning("sensor_effects", "pos_dropouts", "lighthouse_dropout", when=LIGHTHOUSE),
        *only(UWB, "uwb_hz", "uwb_std"), *tuning("sensor_effects", "pos_latency", "uwb_latency", when=UWB),
        "ekf_acc_model", "ekf_acc_bias",
        *only(ON("ekf_acc_bias"), "ekf_acc_bias_walk", "ekf_init_acc_bias"),
        "ekf_proc_acc_xy", "ekf_proc_acc_z", "ekf_gyro_rp", "ekf_gyro_yaw", "ekf_pos_std", "ekf_quat_std",
        "ekf_init_pos_xy", "ekf_init_pos_z", "ekf_init_vel", "ekf_init_att", "ekf_att_reset",
    ])]),
    S("navier-stokes", "Navier–Stokes", "Grid-based air solver.", 3, ["ns_spacing", "ns_backend", "ns_max_cells"],
      show=NS, subs=[advanced([
          "air_viscosity", *(f.name for f in FIELDS if f.name.startswith("ns_")
                            and f.name not in {"ns_spacing", "ns_backend", "ns_max_cells"}),
      ])]),
    S("engine", "Engine and compute", "Control and physics rates and the downwash implementation.", 4, [
        "freq", "physics_hz", "max_t", "physics_implementation", "physics_workers",
    ]),
    S("recording", "Recording", "Replay layers the run records for the viewer, and the flight log.", 5, [
        "layers", "replay_rate", "smoke_rate", "smoke_life", "smoke_max", "smoke_flow", "arrow_length",
        "aero_arrow_length", "save_log", "log_rate"]),
]

# ------------------------------------------------------------------ equations
# Governing equations per section, shown at the top of its body (LaTeX, typeset in the browser by the vendored KaTeX).
# `fields` are the settings that enter the equation (hovering one highlights it); `show` is a show-if rule like SHOW.
# Each equation was checked against the code it describes; k is the module's Froude scale.
def E(tex, note, fields, show=None):
    return dict(tex=tex, note=note, fields=list(fields), show=show)


fx = lambda f, e: {"field": f, "includes": e}                  # noqa: E731
AERO = lambda e: all_(ANALYTIC, fx("aero_effects", e))         # noqa: E731
ACT = lambda e: fx("actuator_effects", e)                      # noqa: E731
SEN = lambda e: fx("sensor_effects", e)                        # noqa: E731

EQUATIONS = {
    "aerodynamics": [
        E(r"T = k_f\,\omega^2\,\frac{C_T}{C_{T0}},\quad C_T = b\left[\theta\left(1+\tfrac32\mu^2\right) - \lambda_c - \lambda_i\right]",
          "Rotor thrust from blade-element and momentum theory: climb inflow lambda_c, edgewise ratio mu, induced inflow "
          "lambda_i solved from momentum theory; C_T0 = k_f / (rho pi R^4).",
          ["aero_blade_slope", "air_density"], AERO("inflow")),
        E(r"\mathbf F_r = -k_d\,\omega\,\mathbf V_e,\qquad \boldsymbol\tau_{\mathrm{flap}} = -k_{\mathrm{flap}}\,\omega\,(\mathbf a \times \mathbf V)",
          "Rotor drag and flapping: drag against the edgewise air speed V_e (N), and the flapping moment about the rotor axis a (N m).",
          ["aero_rotor_drag_kd", "aero_flap_k"], AERO("rotor_drag")),
        E(r"\frac{T}{T_\infty} = \frac{1}{\max\!\left(1-\left[D(\hat z)-D(\hat z_{\mathrm{range}})\right]_+,\ 1/G_{\max}\right)},\quad \hat z=\frac{z}{R}",
          "Ground effect: thrust gain of a rotor at height z above the floor (rotor radius R); none beyond the range.",
          ["ground_max", "ground_range"], AERO("ground")),
        E(r"D(\hat z)=\frac{1}{16\hat z^2}+\frac{\hat z}{(\hat d^2+4\hat z^2)^{3/2}}+\frac{\hat z/2}{(2\hat d^2+4\hat z^2)^{3/2}}+\frac{2K_b\hat z}{(\hat d^2/2+4\hat z^2)^{3/2}}",
          "Sanchez-Cuevas multirotor ground term: rotor spacing d (in rotor radii) and fountain strength K_b.",
          ["ground_kb", "ground_spacing"], AERO("ground")),
        E(r"\frac{T}{T_\infty}=\min\!\left(\tfrac12+\tfrac12\sqrt{1+\frac{1}{8\hat z^2}},\ C_{\max}\right),\quad \hat z=\frac{z_c-z}{R}",
          "Ceiling effect: thrust gain of a rotor at distance z_c - z below the ceiling.",
          ["ceiling_z", "ceiling_max"], all_(ANALYTIC, {"field": "ceiling_z", "set": True})),
        E(r"\bar F \leftarrow \bar F + \left(1-e^{-\Delta t/\tau_j}\right)\left(F_m - \bar F\right),\quad "
          r"U_{\mathrm{conv}}=\sqrt{\bar F/(8\rho A)}",
          "Jet delay: the module's summed thrust F_m, smoothed with time tau_j (s), sets the speed U_conv at which "
          "its wake travels (rotor disc area A), hence how late it reaches a neighbour; the jet strength itself does not lag.",
          ["jet_speed_tau"], all_(AERO("jets"), fx("aero_effects", "jet_delay"))),
        E(r"\mathbf F = \tfrac12\,\rho\,C_D\,A(\hat{\mathbf d})\,\lVert\mathbf V\rVert\,\mathbf V,\quad A=\sum_i A_i\,\lvert\hat d_i\rvert",
          "Frame drag: force from the air velocity V relative to the module; A_i is the frontal area along body axis i (m^2).",
          ["drag_frame_cd", "drag_frame_area", "air_density"], AERO("body_drag")),
        E(r"\mathbf F = \tfrac12\,\rho\,C_D\,(2 r L)\,\lVert\mathbf V_n\rVert\,\mathbf V_n",
          "Cage rod drag: a cylinder of radius r and length L in the crossflow V_n normal to the rod.",
          ["drag_rod_cd", "air_density"], AERO("body_drag")),
        E(r"F=\min(a,T)\,e^{-\frac12\left(d_{xy}/b'\right)^2}\min\!\left(\frac{\Delta z}{\Delta z_{\mathrm{ramp}}},1\right),\quad a=C_1\left(\frac{R}{4\Delta z}\right)^2,\ b'=\max(C_2\Delta z+C_3,\ w)",
          "Regularised downwash: force (N) on a module dz below and d_xy beside another whose thrust is T; C_1..C_3 are the "
          "upstream fit.",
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
        E(r"\tau_u=\frac{L_u}{V},\quad V=\max\!\left(\lVert\bar{\mathbf u}-\mathbf v\rVert,\ V_{\min}\right)",
          "Gust filter time constant at air speed V; the floor V_min keeps it finite while hovering.",
          ["wind_dryden_vmin"], eq("wind", "dryden")),
    ],
    "actuators": [
        E(r"T_{ss}=k^3\left(c_0+c_1V+c_2V^2+c_3V^3\right),\quad V=d\,v_{\mathrm{bat}}",
          "Thrust map: steady thrust (N) of one rotor at PWM duty d and battery voltage v_bat (V).",
          ["motor_thrust_coeffs"]),
        E(r"d=\min\!\left(\frac{V_{\mathrm{need}}}{v_{\mathrm{ref}}},\,1\right),\quad v_{\mathrm{ref}}=\begin{cases}v_{\mathrm{bat}}&\text{compensated}\\ V_{\mathrm{nom}}&\text{otherwise}\end{cases}",
          "PWM duty: the duty the firmware commands for the voltage V_need that gives the wanted thrust; with battery compensation it "
          "divides by the measured battery voltage.",
          ["pwm_battery_compensation", "pwm_v_nominal"]),
        E(r"d_q=\frac{1}{2^{b}}\left\lfloor\frac{\lfloor 65535\,d\rfloor}{2^{16-b}}\right\rfloor",
          "PWM quantisation: duty rounded to b bits (the firmware keeps a 16-bit ratio and shifts it down).",
          ["pwm_bits"], ACT("pwm")),
        E(r"\omega\leftarrow\omega_{ss}+(\omega-\omega_{ss})\,e^{-\Delta t/(\tau_r\sqrt k)}",
          "Spin-up: first-order lag of time tau_r (s at k = 1) towards the steady speed omega_ss (rad/s).",
          ["motor_tau_rise"], ACT("motor_lag")),
        E(r"\dot\omega=-c\left(\omega^2-\omega_{ss}^2\right)",
          "Spin-down: the rotor slows by drag only, with coefficient c (1/(rad/s)/s); coasting to a stop is dω/dt = -c ω^2.",
          ["motor_fall_coeff"], ACT("motor_lag")),
        E(r"\lvert\dot\omega\rvert\le\dot\omega_{\max}/k",
          "Slew limit: how fast a rotor can change speed (rad/s^2 at k = 1).",
          ["motor_slew_max"], ACT("motor_lag")),
        E(r"\omega_{\mathrm{out}}=\omega\sqrt{1+\sigma\,x},\quad x\leftarrow a\,x+\sqrt{1-a^2}\,\eta,\ a=e^{-\Delta t/(\tau_n\sqrt k)}",
          "Multiplicative thrust noise: x is a unit-variance Ornstein-Uhlenbeck process of correlation time tau_n (s), "
          "eta white noise.",
          ["motor_noise_std", "motor_noise_tau"], ACT("thrust_noise")),
        E(r"v_{\mathrm{bat}}=\mathrm{OCV}(\mathrm{SoC})-r_0\,I-v_1,\quad \dot v_1=\frac{r_1I-v_1}{\tau_1},\quad \dot{\mathrm{SoC}}=-\frac{I}{Q}",
          "Battery sag at k = 1: open-circuit voltage minus an ohmic drop and an RC branch; the state of charge falls with "
          "the current I (A) and the capacity Q (A s).",
          ["battery_capacity_mah", "battery_soc0", "battery_r0", "battery_r1", "battery_tau1"], ACT("battery")),
        E(r"I=I_{\mathrm{idle}}+\sum_{r=1}^{4}\frac{P(T_r)}{v_{\mathrm{bat}}},\quad P(T)=p_0+p_1T+p_2T^2",
          "Current drawn at k = 1: idle electronics plus the electrical power of each rotor at its thrust T_r (N).",
          ["battery_idle_current", "motor_power_coeffs"], ACT("battery")),
    ],
    "structure": [
        E(r"\mathbf F=K\,\mathbf e+C\,\dot{\mathbf e},\quad K=\omega_b^2\,W^{-1},\quad C=2\zeta\,\omega_b\,W^{-1},\quad \omega_b=\frac{2\pi f}{\sqrt k}",
          "Compliant weld: a 6-axis spring-damper on the relative pose error e of the two modules; W is their effective "
          "inverse mass, f the first-mode frequency (Hz), zeta its damping ratio.",
          ["bushing_freq_hz", "bushing_damping_ratio"], COMPLIANT),
        E(r"\lVert\mathbf F\rVert>F_0\,k^3\quad\text{or}\quad\lVert\mathbf M\rVert>M_0\,k^4\ \Rightarrow\ \text{weld breaks}",
          "Weld breaking: a weld that carries more than its pull-off force F_0 (N) or moment M_0 (N m), scaled to the module size, breaks.",
          ["bushing_pull_off_force", "bushing_pull_off_moment"], all_(COMPLIANT, ON("bushing_break"))),
    ],
    "sensing": [
        E(r"\sigma_d=\frac{n}{\sqrt{\Delta t}}",
          "IMU white noise: the per-sample standard deviation from the noise density n, sampled every dt.",
          ["imu_gyro_noise_density", "imu_acc_noise_density"], SEN("imu_noise")),
        E(r"\Delta b\sim\mathcal N\!\left(0,\ w^2\,\Delta t\right)",
          "Bias random walk: the bias changes by a Gaussian step each sample, std w sqrt(dt).",
          ["imu_gyro_bias_walk", "imu_acc_bias_walk"], SEN("imu_bias")),
        E(r"x_q=\mathrm{LSB}\cdot\mathrm{round}\!\left(\frac{\mathrm{clip}(x,\pm R)}{\mathrm{LSB}}\right),\quad \mathrm{LSB}=\frac{2R}{2^{b}}",
          "IMU quantisation: range clipping and b-bit rounding of each axis.",
          ["imu_gyro_range_dps", "imu_acc_range_g", "imu_bits"], SEN("imu_quantisation")),
        E(r"H(s)=\frac{1}{s^2/\omega_c^2+\sqrt2\,s/\omega_c+1},\quad \omega_c=2\pi f_c",
          "IMU low-pass: second-order Butterworth with cut-off f_c (Hz), as in the Crazyflie firmware.",
          ["imu_gyro_lpf_hz", "imu_acc_lpf_hz"], SEN("imu_filters")),
        E(r"\sigma_{\mathrm{axis}}=\frac{j}{\sqrt6}",
          "Positioning noise per axis (m): the jitter j is the RMS of successive 3-D differences.",
          ["mocap_jitter", "lighthouse_jitter"], all_(SEN("pos_noise"), any_(MOCAP, LIGHTHOUSE))),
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
        E(r"\left\lvert K_{iR}\!\int\!\mathbf e_R\,dt\right\rvert\le K_R\,\theta_{\max}",
          "Anti-windup: the attitude integral may shift the equilibrium by at most theta_max.",
          ["att_i_max_deg"]),
        E(r"C(s)=\frac{\tau_c\,s+1}{\tau_c\,s/\alpha+1}",
          "Rotor-lag compensation on the thrust command: a lead that cancels a rotor of time constant tau_c (s at k = 1, "
          "times sqrt(k)); alpha caps the high-frequency gain.",
          ["motor_lag_comp", "motor_lag_comp_gain"]),
        E(r"\Delta_i=\frac{1}{d_{\max}}\sum_{j\in\mathcal N(i)}\left[k_p\,(\mathbf e_j-\mathbf e_i)+k_d\,(\dot{\mathbf e}_j-\dot{\mathbf e}_i)\right]",
          "Distributed coordination: each module adds Delta_i (m/s^2) to its acceleration reference, from the errors of "
          "its docked neighbours; d_max is the largest neighbour count.",
          ["coordination_kp", "coordination_kd"], eq("controller", "distributed")),
    ],
}

# Symbol of a setting in the equations above (LaTeX).
SYMBOLS = {
    "aero_blade_slope": "b", "air_density": r"\rho", "aero_rotor_drag_kd": "k_d", "aero_flap_k": r"k_{\mathrm{flap}}",
    "ground_kb": "K_b", "ground_spacing": r"\hat d", "ground_max": r"G_{\max}", "ground_range": r"\hat z_{\mathrm{range}}",
    "ceiling_z": "z_c", "ceiling_max": r"C_{\max}", "jet_speed_tau": r"\tau_j", "drag_frame_cd": "C_D",
    "drag_frame_area": "A_i", "drag_rod_cd": "C_D", "dw_thrust_cap": "T", "dw_dz_ramp": r"\Delta z_{\mathrm{ramp}}",
    "dw_min_width": "w",
    "wind_mean": r"\bar{\mathbf u}", "wind_sigma": r"\sigma_w", "wind_tau": r"\tau_w", "wind_length": "L",
    "wind_modes": "M", "wind_w20": "W_{20}", "wind_dryden_vmin": r"V_{\min}",
    "motor_thrust_coeffs": r"c_0\ldots c_3", "pwm_v_nominal": r"V_{\mathrm{nom}}", "pwm_bits": "b",
    "motor_tau_rise": r"\tau_r", "motor_fall_coeff": "c", "motor_slew_max": r"\dot\omega_{\max}",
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
    "att_i_max_deg": r"\theta_{\max}", "motor_lag_comp": r"\tau_c", "motor_lag_comp_gain": r"\alpha",
    "coordination_kp": "k_p", "coordination_kd": "k_d",
}


def _check_equations():
    for sid, eqs in EQUATIONS.items():
        sec = next(s for s in SECTIONS if s["id"] == sid)
        names = set(sec["fields"]).union(*(b["fields"] for b in sec["subs"]))
        for e in eqs:
            assert e["tex"].strip() and e["note"].strip(), (sid, e)
            assert set(e["fields"]) <= names, (sid, set(e["fields"]) - names)
    assert all(n in BY_NAME for n in SYMBOLS), [n for n in SYMBOLS if n not in BY_NAME]


_check_equations()


# Not offered on the page. Values set in an imported YAML still show in its YAML box (and are kept).
HIDDEN_PREFIXES = {
    "benchmark_": "controller benchmark study (task: benchmark), not a flight",
    "scale_": "scalability study (task: scalability), not a flight",
    "report_": "report consolidation (task: report)",
    "physics_benchmark_": "physics timing study (task: physics_benchmark)",
    "ensemble_": "ensemble scheduling of gate/scorecard/ablation runs, not one run",
    "scorecard_": "task: scorecard registry",
    "ablation_": "task: ablation study",
    "gate_": "task: gate (every scenario on both simulators)",
    "plume": "live overlay in the simulator window; runs from this page are headless",
    "live_plot": "opens a plot window; runs from this page are headless",
}
HIDDEN = {
    "profile_sample_ms": "profiling of benchmark studies",
    "gui": "runs from this page are headless (forced off); watch them in the viewer instead",
    "record": "simulator's own video recorder (needs gui on PyBullet); the replay layers replace it",
    "print_every": "status-line interval; the page reads those lines for progress, keep the default",
    "output_folder": "the server writes each run into its own folder under simulate_dir",
    "summary_json": "the server writes summary.json into the run folder",
    "plot": "opens a plot window at the end and blocks a headless run",
    "replay_dir": "viewer setting (task: replay), not part of a flight",
    "replay_port": "viewer setting (task: replay), not part of a flight",
    "replay_video": "viewer setting (task: replay), not part of a flight",
    "replay_video_speed": "viewer setting (task: replay), not part of a flight",
    "replay_video_size": "viewer setting (task: replay), not part of a flight",
    "replay_video_scale": "viewer setting (task: replay), not part of a flight",
    "replay_video_panel": "viewer setting (task: replay), not part of a flight",
    "replay_show": "viewer setting (task: replay), not part of a flight",
    "simulate_dir": "server setting: where this page writes runs",
}


def hidden_reason(name):
    if name in HIDDEN:
        return HIDDEN[name]
    return next((r for p, r in HIDDEN_PREFIXES.items() if name.startswith(p)), None)


def placed():
    """Field names in page order (sections, then their sub-sections)."""
    out = []
    for s in SECTIONS:
        out += s["fields"]
        for b in s["subs"]:
            out += b["fields"]
    return out


# ------------------------------------------------------------------ presentation
LABELS = {
    "task": "Task", "sim": "Simulator", "cage": "Cage", "fill": "Fill", "fractal": "Fractal levels",
    "triangle_connect": "Triangle docking", "tilt": "Rotor tilt", "drone_scale": "Drone scale",
    "failure": "Failure", "fail_modules": "Failing modules", "fail_z": "Failure height", "outage": "Thrust kept",
    "outage_t": "Failure duration", "circle": "Circle", "radius": "Radius", "laps": "Laps", "lap_t": "Time per lap",
    "seed": "Seed", "include": "Include scenarios", "include_gap": "Gap between scenarios", "realism": "Preset",
    "meet_z": "Docking height", "rise_t": "Rise time", "close_t": "Close-in time", "hover_t": "Hover after snap",
    "z0": "Start height", "snap_gap": "Snap gap", "hold_t": "Hold before failure", "final_t": "Final hover",
    "hover_target": "Hover target", "hover_duration": "Hover duration", "hover_tol": "Hover tolerance",
    "hover_ctrl_freq": "Stock PID rate", "freq": "Control rate", "physics_hz": "Physics rate", "max_t": "Time limit",
    "ki_ratio": "Integral ratio",
    "pos_zeta": "Position damping", "att_wn_rp": "Attitude bandwidth, roll/pitch", "att_wn_yaw": "Attitude bandwidth, yaw",
    "att_zeta": "Attitude damping", "max_tilt_deg": "Max tilt",
    "module_collisions": "Module collisions",  "layers": "Replay layers",
    "replay_rate": "Replay frame rate", "save_log": "Save flight log", "log_rate": "Log rate",
    "cage_color": "Cage colour", "box_size": "Box size", "mocap_hz": "Mocap rate", "lighthouse_hz": "Lighthouse rate",
    "uwb_hz": "UWB rate", "bushing_freq_hz": "Bushing first mode", "check_hover_cm": "Hover error",
    "check_slot_cm": "Slot error", "check_upset_deg": "Upset tilt, at least", "check_upset_drop": "Upset drop, or at least",
    "check_recover_margin": "Recovery height margin", "check_final_cm": "Final hover error",
    "check_circle_cm": "Circle tracking error", "check_land_cm": "Landed height", "check_land_tilt_deg": "Landed tilt",
    "check_land_speed": "Landed speed", "att_ki_ratio": "Attitude integral ratio", "att_i_max_deg": "Attitude integral cap",
    "motor_lag_comp": "Rotor-lag compensation", "motor_lag_comp_gain": "Rotor-lag compensation gain",
    "aero": "Aerodynamics", "structure": "Structure", "sensing": "Sensing", "actuator_effects": "Actuator effects",
    "aero_effects": "Aerodynamic effects", "sensor_effects": "Sensor effects",
    "pos_wn": "Assembly position bandwidth", "module_wn": "Module position bandwidth",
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


UNIT_WORDS = {"m", "s", "Hz", "cm", "mm", "deg", "rad", "N", "kg", "Pa", "V", "A", "ohm", "mAh", "MB", "W", "g",
              "m^2", "m/s", "m/s^2", "m/s^3", "rad/s", "rad/s^2", "kg/m", "kg/m^3", "m^2/s", "N/m", "N m", "kg m",
              "kg m^2", "N s/m", "N m/rad", "1/(N s)", "kg/rad", "kg m/rad", "deg/s", "rad/s/sqrt(Hz)",
              "m/s^2/sqrt(Hz)", "rad/s^2/sqrt(Hz)", "m/s^3/sqrt(Hz)", "1/(rad/s)/s", "s^-1", "s^-2", "s^-3"}
SUFFIX_UNITS = {"_deg": "deg", "_cm": "cm", "_hz": "Hz", "_mm": "mm", "_mb": "MB", "_dps": "deg/s", "_g": "g",
                "_mah": "mAh", "_ms": "ms"}


def unit(f):
    """Unit of a numeric field, read from the start of its help ("m, ...", "s at k = 1, ...") or its name."""
    if f.name in {"pos_wn", "module_wn", "att_wn_rp", "att_wn_yaw"}:
        return "rad/s"
    if f.kind == "bool" or f.elem_type not in (int, float):
        return None
    lead = re.split(r",|:| \(", f.help, 1)[0].strip()
    lead = re.sub(r" (at k = 1.*|of sim time.*|after .*|per .*)$", "", lead)
    if lead in UNIT_WORDS:
        return lead
    return next((u for s, u in SUFFIX_UNITS.items() if f.name.endswith(s)), None)


WIDGETS = {"cage": "cage", "include": "files", "layers": "checklist", "fail_modules": "failure",
           "drone_scale": "scale", "seed": "seed", "ceiling_z": "ceiling", "rows": "rows", "cage_color": "color",
           **dict.fromkeys(EFFECTS, "checklist"),
           **dict.fromkeys(("hover_target", "box_size", "wind_mean", "drag_frame_area"), "vector")}
CHOICES_UI = {"task": ["dock", "hover"], "ns_farfield_ratio": [1, 2, 4, 8]}
RANGES = {"outage": (0, 1, 0.01), "battery_soc0": (0, 1, 0.01), "elastic_damping": (0, 0.999, 0.001),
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
    return dict(name=f.name, default=f.default, help=f.help, group=f.group, choices=list(f.choices), kind=f.kind,
                type=f.elem_type.__name__, nullable=f.nullable, unit=unit(f), label=label(f.name),
                widget=widget(f), symbol=SYMBOLS.get(f.name), cages=list(f.cages), min=minimum, max=maximum, step=step,
                selection=list(EFFECTS.get(f.name, LAYERS if f.name == "layers" else ())),
                auto=dict(zip(("ideal", "full"), MODEL_DEFAULTS[f.name])) if f.name in MODEL_DEFAULTS else None)


def catalog():
    """The page's catalog: sections (tier, order, show-if), per-field rules, hidden fields with reasons."""
    hidden = {f.name: hidden_reason(f.name) for f in FIELDS if hidden_reason(f.name) and f.name not in placed()}
    sections = [{**s, "equations": EQUATIONS.get(s["id"], [])} for s in SECTIONS]
    return dict(sections=sections, show=SHOW, hidden=hidden, choices=CHOICES_UI, cage_layouts=CAGE_LAYOUTS,
                tilings=list(TILINGS), layers=list(LAYERS),
                tiers={1: "Scenario", 2: "Mission details", 3: "Model settings", 4: "Engine and compute", 5: "Recording"})


def fields_payload():
    """GET /api/fields."""
    return dict(fields=[field_json(f) for f in FIELDS], ui=catalog())


assert all(n in BY_NAME for n in SHOW), [n for n in SHOW if n not in BY_NAME]
