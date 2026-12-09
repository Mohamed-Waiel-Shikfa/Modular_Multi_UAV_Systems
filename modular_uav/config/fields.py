"""Every run parameter, in one registry.

Each Field is one key of a scenario YAML file and the CLI flag of the same name
(`meet_z: 1.2` in YAML is `--meet_z 1.2` on the command line). master.yaml is
generated from this list (python -m modular_uav.config.master), and a test checks
that the two agree. To add a parameter: add a Field here, use cfg.<name> in the
code, regenerate master.yaml.

Units: m, s, rad unless the name says otherwise (_deg, _cm, _hz). World frame: z up.
"""
from dataclasses import dataclass, field
from modular_uav.benchmarks.variants import BENCHMARK, SCALABILITY


@dataclass(frozen=True)
class Field:
    name: str
    default: object
    help: str
    group: str
    choices: tuple = ()
    type: type = None            # element type; inferred from the default when None
    nullable: bool = False       # null / none allowed (meaning given in help)
    cages: tuple = ()            # cages this field matters for (scenarios/<cage>/master.yaml); () = all
    is_list: bool = False        # a list even when the default is null
    extra: dict = field(default_factory=dict)

    @property
    def kind(self):
        """'bool', 'list' or 'scalar'."""
        if isinstance(self.default, bool) or self.type is bool:
            return "bool"
        return "list" if self.is_list or isinstance(self.default, (list, tuple)) else "scalar"

    @property
    def elem_type(self):
        if self.type is not None:
            return self.type
        v = self.default[0] if self.kind == "list" else self.default   # only reached without `type`
        return type(v)


EFFECTS = {
    "actuator_effects": ("motor_lag", "thrust_noise", "pwm", "battery", "unit_spread", "imbalance", "rotor_inertia"),
    "aero_effects": ("inflow", "vrs", "rotor_drag", "ground", "jets", "jet_delay", "turbulence", "body_drag"),
    "sensor_effects": ("imu_noise", "imu_bias", "imu_scale", "imu_quantisation", "imu_vibration", "imu_filters",
                       "pos_noise", "pos_bias", "pos_latency", "pos_dropouts"),
}

# Each pair gives the automatic choice for the ideal and full presets.
MODEL_DEFAULTS = {
    "aero": ("regularised", "analytic"),
    "structure": ("rigid", "compliant"),
    "actuators": ("ideal", "crazyflie"),
    "sensing": ("truth", "onboard"),
    "wind": ("off", "ou"),
}

GROUPS = {
    "run": "What to run and how to show it",
    "world": "Several scenarios in one simulation, side by side",
    "physics": "Engine, structure and aerodynamic solver parameters",
    "realism": "Model preset and physical effects; docs/dev/realism/README.md",
    "module": "The caged module (a CF2X inside a rod cage)",
    "layout": "The structure the modules dock into",
    "approach": "Approach, snap (docking) and first hover",
    "failure": "Failure segment: chosen modules lose thrust mid-flight",
    "circle": "Circle segment: the assembly flies laps of a horizontal circle",
    "land": "Climb and landing",
    "controller": "Geometric SE(3) PID architecture, gains and worker execution",
    "checks": "Pass/fail thresholds of the self-checks (the run exits 0 only if all pass)",
    "hover": "task: hover (one module on the simulator's stock PID)",
    "plume": "Live air overlay in the viewer (needs gui): wake smoke, force arrows, isolines",
    "logging": "Flight log and plots",
}

# Layouts each cage docks into; the first is the default of scenarios/<cage>/master.yaml.
# Flat shapes (rows ... hexagon) need a flat lattice, pyramid needs a 3-D one (tetra, dodeca).
FLAT = ("rows", "square", "triangle", "rhombus", "hexagon")
CAGE_LAYOUTS = {
    "box": ("square",) + FLAT[:1] + FLAT[2:],
    "tetra": ("pyramid",),
    "triangle": ("triangle",) + FLAT[:2] + FLAT[3:],
    "hex": ("hexagon",) + FLAT[:4],
    "dodeca": ("rhombus",) + FLAT[:3] + FLAT[4:] + ("pyramid",),
    "tiling": ("rings",),
}
TILINGS = ("3.4.6.4", "4.4.4.4", "3.3.3.3.3.3", "6.6.6", "3.6.3.6", "3.3.3.4.4", "3.3.4.3.4", "4.8.8",
           "4.6.12", "3.12.12")   # dock/tilings.py
# Replay layers (field `layers`, viz/export.py), in frame order; core is always recorded when anything is.
LAYERS = ("core", "estimate", "rotors", "forces", "smoke", "flow", "welds", "sensors", "power")

FIELDS = [
    # ---------------------------------------------------------------- run
    Field("task", "dock", "dock: modules take off, dock into `layout` and fly the mission. "
          "hover: one module on the stock PID; benchmark/scalability: controller studies; "
          "physics_benchmark: sustained assembled control/physics timing with deadline checks; "
          "report: organise existing evidence without simulations; "
          "scorecard/ablation/gate: realism evidence (scenarios/realism/, docs/dev/realism/realism-evidence.md); "
          "replay: serve the 3-D replay viewer for the runs in replay_dir (every dock and hover run records one, see layers), or render it to replay_video",
          "run", ("dock", "hover", "benchmark", "scalability", "physics_benchmark", "report",
                  "scorecard", "ablation", "gate", "replay")),
    Field("sim", "pybullet", "simulator backend: pybullet (gym-pybullet-drones), mujoco (MuJoCo-drones-gym), "
          "or both: run the scenario in each, then plot how far apart the two runs are over time "
          "(diff_<name>.png in output_folder)", "run", ("pybullet", "mujoco", "both")),
    Field("gui", False, "open the simulator viewer and run in real time", "run"),
    Field("freq", None, "Hz, control rate of the dock task. null = 480 when a substep model runs (any of aero: analytic, structure: compliant, actuators: "
          "crazyflie, sensing: onboard, wind on: the nearest multiple of the 48/240 Hz clocks to the Crazyflie firmware's 500 Hz "
          "attitude loop), else 240 "
          "(one physics step per control step, the upstream setup)", "run", type=int, nullable=True),
    Field("max_t", 900.0, "s of sim time, hard stop of a run", "run"),
    Field("print_every", 0.5, "s of sim time between status lines (0 = no status lines)", "run"),
    Field("record", False, "save video with the simulator's own recorder into output_folder (PyBullet: mp4, needs gui; MuJoCo: PNG frames)", "run"),
    Field("output_folder", "results", "folder for logs, plots and recordings", "run"),
    Field("physics_benchmark_warmup", 2.0, "s, untimed assembled closed-loop hover before physics_benchmark timing", "run"),
    Field("physics_benchmark_duration", 10.0, "s, measured assembled closed-loop hover; includes control and all physics", "run"),
    Field("physics_benchmark_profile", False, "after timing, save a separate one-second cProfile capture", "run"),
    Field("report_sources", ["results/controller-benchmark", "results/scalability-centralised"],
          "completed study folders to consolidate under output_folder/studies for task: report; old locations remain aliases", "run", type=str),
    Field("report_exploratory_sources", ["results/scalability-pilot"],
          "pilot folders to retain separately under output_folder/exploratory, excluded from conclusions", "run", type=str),
    Field("report_archive", True, "task: report also creates one portable ZIP beside the report folder", "run"),
    Field("benchmark_repeats", 3, "timed repetitions per case; one untimed warm-up precedes each case", "run"),
    Field("benchmark_variants", list(BENCHMARK), "named controller/physics combinations in task: benchmark; centralised-regular is the reference", "run", choices=tuple(BENCHMARK), type=str),
    Field("benchmark_seed", 20261121, "seed controlling interleaved benchmark/scalability trial order", "run"),
    Field("benchmark_ablation_seed", 21112026, "seed for the separate all-serial full-flight follow-up", "run"),
    Field("benchmark_micro_counts", [4, 9, 25, 64], "module counts in the independent PID executor microbenchmark", "run"),
    Field("benchmark_selection_count", 9, "microbenchmark module count used to select the parallel executor", "run"),
    Field("profile_sample_ms", 1.0, "sampling interval in milliseconds for separate pyinstrument recordings", "run"),
    Field("benchmark_scenarios", ["scenarios/box/3x3/circle.yaml", "scenarios/tetra/4.yaml"],
          "scenario files for task: benchmark; run selected backends and benchmark_variants", "run", type=str),
    Field("benchmark_backends", ["pybullet", "mujoco"], "backends for task: benchmark", "run", type=str),
    Field("benchmark_baseline", "../controller-worktrees/centralised-regular", "checkout of the unchanged control sample for "
          "task: benchmark; empty string uses this checkout with explicit centralised/regular settings", "run"),
    Field("benchmark_executors", ["serial", "threads", "mpi"], "executors to compare in the controller microbenchmark", "run", type=str),
    Field("benchmark_ticks", 120, "PID ticks per executor microbenchmark repetition", "run"),
    Field("benchmark_profiles", True, "after timing: independent cProfile and 1 ms sampling runs for each variant "
          "and backend on the first benchmark scenario; export flame charts, call tables and latency plots", "run"),
    Field("benchmark_ablations", True, "after profiling: fresh serial circle flights to isolate physics batching "
          "from controller choice and MPI overhead, including a fresh original control sample", "run"),
    Field("scale_counts", [9, 25, 64, 144, 256], "square module counts for task: scalability", "run"),
    Field("scale_variants", list(SCALABILITY), "named controller/executor/physics combinations in the scalability timing sweep", "run", choices=tuple(SCALABILITY), type=str),
    Field("scale_accuracy_variants", ["centralised-optimised", "centralised-threads", "distributed-optimised-serial", "decentralised-optimised-serial"],
          "variants for the separate longer accuracy sweep", "run", choices=tuple(SCALABILITY), type=str),
    Field("scale_kernel_counts", [9, 25, 64, 144, 256, 512, 1024, 2048], "snapshot sizes in the downwash-only microbenchmark", "run"),
    Field("scale_ticks", 48, "timed post-dock physics ticks per scalability trial, at the unchanged freq", "run"),
    Field("scale_warmup_ticks", 24, "untimed hover ticks before each post-dock timing window", "run"),
    Field("scale_accuracy_s", 8.0, "seconds in the separate post-dock step-response accuracy runs", "run"),
    Field("scale_step_m", 0.1, "horizontal step in the post-dock scalability experiment, metres", "run"),
    Field("scale_height", 2.0, "assembled centre height for post-dock scalability tests, metres", "run"),
    Field("scale_slot_tol_m", 0.005, "maximum allowed slot error in scalability validity checks, metres", "run"),
    Field("scale_tracking_tol_m", 0.1, "maximum allowed step-response RMSE, metres", "run"),
    Field("scale_final_tol_m", 0.05, "maximum allowed final error in longer step-response tests, metres", "run"),
    Field("scale_min_z_m", 0.1, "minimum allowed module centre height in step-response tests, metres", "run"),
    Field("scale_profile_count", 64, "square module count for the primary separate profiling runs", "run"),
    Field("scale_profile_ticks", 96, "minimum compute-window ticks in the primary separate profiles", "run"),
    Field("scale_native_rate", 250, "Hz, external native/thread stack sampling rate", "run"),
    Field("scale_native_profiles", True, "also collect external native/thread profiles (py-spy needs child inspection permission)", "run"),
    Field("scale_memory_probes", True, "collect separate short /proc VmHWM memory probes", "run"),
    Field("scale_profiles", True, "collect separate profiles at scale_profile_count and the largest swept size; keep instrumentation out of timing trials", "run"),
    Field("scale_full_flights", True, "also compare the three centralised paths on the original nine-module full circle mission", "run"),
    Field("scale_full_flight_scenario", "scenarios/box/3x3/circle.yaml", "complete mission used for the centralised full-flight comparison", "run"),
    Field("scale_resume", True, "reuse completed scalability trials only when their source hash and complete specification match", "run"),
    # ---------------------------------------------------------------- world
    Field("include", [], "scenario files to run together in this simulation, side by side (each keeps its own "
          "fields; this file's other fields and the flags override them all; run, physics, plume and logging "
          "fields come from here only). Empty: just this scenario", "world", type=str),
    Field("include_gap", 0.5, "m, clear space between the footprints of included scenarios (their staging, "
          "circles and assemblies), which are laid out on a square-ish grid, so they share the space without "
          "touching or feeling each other's downwash",
          "world"),
    # ---------------------------------------------------------------- physics
    Field("elastic_young", 2.0e9, "Pa, isotropic cage Young modulus; illustrative polymer, calibrate to the actual cage", "physics"),
    Field("elastic_poisson", 0.35, "cage Poisson ratio (-1 < nu < 0.5)", "physics"),
    Field("elastic_damping", 0.04, "modal damping ratio of cage beams", "physics"),
    Field("elastic_modes", 24, "retained lowest cage vibration modes per module; increase for convergence", "physics"),
    Field("elastic_mounts", [], "clamped cage vertex indices; empty selects the lowest cage vertices (assumed frame mounts)", "physics", type=int),
    Field("elastic_strain_limit", 0.05, "stop if maximum beam axial strain or displacement/span exceeds this small-deformation validity limit", "physics"),
    Field("elastic_contact_stiffness", 2000.0, "N/m, compliant cage contact stiffness", "physics"),
    Field("elastic_contact_damping", 1.0, "N s/m, compliant cage contact damping", "physics"),
    Field("elastic_contact_friction", 0.4, "Coulomb friction coefficient for elastic cage contacts", "physics"),
    Field("elastic_dock_stiffness", 1000.0, "N/m, translational stiffness of elastic cage docking connectors", "physics"),
    Field("elastic_dock_angular_stiffness", 0.05, "N m/rad, angular stiffness of elastic cage docking connectors", "physics"),
    Field("air_density", 1.204, "kg/m^3, air density at 20 C and 101.325 kPa, shared by analytic aero and CFD", "physics"),
    Field("air_viscosity", 1.5e-5, "m^2/s, kinematic air viscosity", "physics"),
    Field("ns_spacing", 0.025, "m, fixed CFD cell spacing; never silently coarsened to meet a budget", "physics"),
    Field("ns_backend", "native", "native: compiled FP64 CPU kernels; numpy: reference; opencl: explicit FP32 GPU operators with FP64 solid dynamics", "physics", ("native", "numpy", "opencl")),
    Field("ns_threads", 1, "CPU worker threads for native CFD stencils; benchmark more threads before selecting them", "physics"),
    Field("ns_fft_threads", 1, "CPU workers for direct pressure transforms, separately from native stencil workers", "physics"),
    Field("ns_timestep", "checked", "checked: plan substeps and verify actual CFL, retrying if necessary; conservative: original acceleration bound", "physics", ("checked", "conservative")),
    Field("ns_farfield_ratio", 1, "outer Navier–Stokes spacing / ns_spacing: 1 uniform; 2,4,8 use a conservative-flux nested fine patch around modules", "physics", type=int),
    Field("ns_farfield_backend", "same", "nested outer grid solver: same as ns_backend, or explicit FP64 native CPU (useful for small outer grids with a GPU fine patch)", "physics", ("same", "native")),
    Field("ns_regrid_ratio", 2.0, "retain grid capacity until it exceeds this multiple of the required volume; avoids repeated grow/shrink near cell thresholds", "physics"),
    Field("ns_regrid_interval", 1.0, "s, minimum interval between domain shrinks; required growth is immediate", "physics"),
    Field("ns_regrid_block", 4, "grow outer-grid capacity in blocks of this many cells to amortize allocation/remapping; 1 disables reserve capacity", "physics", type=int),
    Field("ns_wake_length", 0.6, "m, downstream CFD extent beyond each rotor; verify boundary speed and enlarge for wake convergence", "physics"),
    Field("ns_padding", 0.15, "m, upstream and lateral CFD padding around modules and their wakes", "physics"),
    Field("ns_max_cells", 300000, "hard total CFD cell budget; fail explicitly when exceeded", "physics"),
    Field("ns_max_substeps", 16, "maximum CFD accuracy substeps per physics tick; exceeding the CFL budget is an error", "physics"),
    Field("ns_cfl", 1.0, "maximum advective travel in cells per CFD substep", "physics"),
    Field("ns_boundary_speed", 0.5, "m/s, warn when disturbance at an open CFD boundary exceeds this; increase domain extent", "physics"),
    Field("ns_adaptive_domain", True, "retain and expand around wake above ns_boundary_speed; explicit cell budget still applies", "physics"),
    Field("physics_implementation", "regular", "regular: existing scalar stepping. optimised: cached exact "
          "downwash and coefficient handling; optimised_threads: same math with physics_workers receiver-row threads. Same timestep, contacts and solver", "physics",
          ("regular", "optimised", "optimised_threads")),
    Field("physics_workers", 4, "persistent NumPy downwash worker threads for optimised_threads; engine calls stay on the owner thread", "physics"),
    Field("dw_thrust_cap", True, "regularised only: cap the downwash peak at the upper module's thrust", "physics"),
    Field("dw_dz_ramp", 0.05, "m, regularised only: downwash fades in linearly over this height below the "
          "upper rotor plane (0 = no ramp)", "physics"),
    Field("dw_min_width", None, "m, regularised only: floor on the plume width beta. null = the module's arm "
          "length L; 0 = no floor", "physics", type=float, nullable=True),
    Field("module_collisions", "undocked", "contact between modules: off (none), all (every pair; docked "
          "cages touch, so contact fights the welds) or undocked (every pair except those whose cages touch in "
          "the docked structure)", "physics", ("off", "all", "undocked")),
    # ---------------------------------------------------------------- realism
    Field("realism", "full", "preset: the value of every model choice left at auto (aero, structure, actuators, "
          "sensing, wind). full: analytic aero, compliant welds, Crazyflie actuators, onboard sensing, OU wind "
          "(docs/dev/realism/README.md). ideal: the pre-realism simulator, bit for bit (regularised downwash with "
          "upstream ground effect and drag, rigid welds, commanded rotor speeds, true state, no wind). Controller and "
          "timing autos (freq, motor_lag_comp, att_ki_ratio, pos_froude, hover_t, assembly_rate, hover_controller) "
          "follow the resolved models", "realism", ("full", "ideal")),
    Field("aero", "auto", "air model: none, upstream ground/drag/downwash, regularised downwash with upstream ground/drag, "
          "analytic per-rotor aerodynamics, or local actuator-disk CFD. Auto: regularised (ideal), analytic (full)", "realism",
          ("auto", "none", "upstream", "regularised", "analytic", "navier_stokes")),
    Field("structure", "auto", "rigid engine weld, compliant breakable joint, or elastic cages and connectors. "
          "Auto: rigid (ideal), compliant (full)", "realism", ("auto", "rigid", "compliant", "elastic")),
    Field("actuators", "auto", "ideal commanded rotor speeds or Crazyflie battery, PWM and rotor dynamics. "
          "Auto: ideal (ideal), crazyflie (full)", "realism", ("auto", "ideal", "crazyflie")),
    Field("sensing", "auto", "engine truth or onboard IMU, positioning and EKF. Auto: truth (ideal), onboard (full)",
          "realism", ("auto", "truth", "onboard")),
    Field("wind", "auto", "ambient air: off, constant mean, spatial Ornstein-Uhlenbeck (indoor), or Dryden (outdoor). "
          "Auto: off (ideal), ou (full)", "realism", ("auto", "off", "mean", "ou", "dryden")),
    Field("actuator_effects", ["all"], "Crazyflie actuator effects: " + ", ".join(EFFECTS["actuator_effects"])
          + ". Use all, none, a list or -exclusions", "realism"),
    Field("aero_effects", ["all"], "Analytic aero effects: " + ", ".join(EFFECTS["aero_effects"])
          + ". Use all, none, a list or -exclusions", "realism"),
    Field("sensor_effects", ["all"], "Onboard sensor effects: " + ", ".join(EFFECTS["sensor_effects"])
          + ". Use all, none, a list or -exclusions", "realism"),
    Field("seed", 0, "seed of every random stream of the realism layer (named, independent streams; "
          "utils/rng.py). null = draw one and print it", "realism", type=int, nullable=True),
    Field("physics_hz", 960, "Hz, physics rate when using substep models (an integer multiple of freq); "
          "motor lag, IMU sampling and positioning clocks run on it", "realism"),
    # --- realism:actuators begin ---
    Field("motor_tau_rise", 0.072, "s, spin-up time constant at k = 1, x sqrt(k) when Froude-scaled (Eschmann 2024, "
          "arXiv 2404.07837, MAP estimate for the Crazyflie; 0.073 s from Bitcraze's step response)", "realism"),
    Field("motor_fall_coeff", 5.0e-3, "1/(rad/s)/s, spin-down d omega/dt = -c (omega^2 - omega_ss^2): the brushed "
          "driver cannot brake, rotor drag slows it; about 63 ms linearised near hover; scale-free. derived: the "
          "Crazyflow 2026 (arXiv 2606.01478, cf2x_L250) spin-down/spin-up ratio applied to Eschmann 2024's 72 ms "
          "spin-up (the earlier 2.646e-3, Crazyflow's rotor_dyn_coef mapped at equal thrust, gave about 0.12 s and "
          "blocked docking); *unverified*", "realism"),
    Field("motor_slew_max", 1.0e5, "rad/s^2, rotor acceleration limit at k = 1 (x 1/k). derived: stall torque about "
          "3.5 mN m (full-thrust drag torque 1.04 mN m, firmware THRUST2TORQUE x 0.142 N, at an assumed 70 % of "
          "no-load speed) / rotor_inertia_jr; *unverified*", "realism"),
    Field("motor_thrust_coeffs", [-5.4467e-3, 3.7476e-2, -7.4398e-3, 3.3053e-3], "N, steady thrust per motor "
          "c0 + c1 V + c2 V^2 + c3 V^3 of its voltage V = duty x v_bat at k = 1 (x k^3), the firmware's form "
          "(platform_defaults_cf2.h). derived: fit to Bitcraze's PWM-to-thrust bench (2015 table; thrust from its "
          "whole-vehicle thrust(rpm) fit / 4, V = PWM x supply voltage), within 2.8 % over 12.5-93.75 % PWM. The "
          "firmware's own legacy-propeller fit (2021 stand) is about 20 % lower at hover", "realism"),
    Field("motor_power_coeffs", [0.0500, 23.51, 4.589], "W, electrical power per motor p0 + p1 T + p2 T^2 of its "
          "thrust T (N) at k = 1 (x k^3.5). derived: fit to the Bitcraze 2015 bench (supply V x (current - idle) / 4), "
          "residual < 0.03 W", "realism"),
    Field("motor_noise_std", 0.015, "stationary 1-sigma relative thrust noise (*unverified*; the form's papers use "
          "1-2 %)", "realism"),
    Field("motor_noise_tau", 0.03, "s, correlation time of the thrust noise at k = 1, x sqrt(k) (*unverified*)", "realism"),
    Field("pwm_bits", 8, "bits of the motor PWM timer (crazyflie-firmware motors.h, MOTORS_PWM_BITS 8)", "realism"),
    Field("pwm_battery_compensation", True, "firmware battery compensation: duty = V_needed / v_bat, so thrust holds "
          "as the battery sags (crazyflie-firmware Kconfig ENABLE_THRUST_BAT_COMPENSATED, default y). false: duty = "
          "V_needed / pwm_v_nominal", "realism"),
    Field("pwm_v_nominal", 3.7, "V, supply the thrust-to-duty map assumes without battery compensation, and the "
          "constant supply when the battery effect is off (nominal 1S LiPo voltage)", "realism"),
    Field("battery_capacity_mah", 250.0, "mAh at k = 1, x k^4 (derived) (Crazyflie 2.1 stock 1S LiPo, Bitcraze "
          "datasheet)", "realism"),
    Field("battery_soc0", 1.0, "state of charge at take-off (1 = full). OCV(SoC): crazyflie-firmware pm_stm32f4.c "
          "LiPoTypicalChargeCurve (3.00 V at 0 % ... 4.10 V at 90 %) plus 4.20 V at 100 %", "realism"),
    Field("battery_r0", 0.11, "ohm, series resistance at k = 1, x k^-3.5. derived: battery_r0 + battery_r1 = "
          "0.163 ohm, the slope of the Bitcraze 2015 bench (4.03 V at no load, 3.30 V at 4.44 A); the split is "
          "*unverified*", "realism"),
    Field("battery_r1", 0.053, "ohm, RC-branch resistance at k = 1, x k^-3.5 (see battery_r0; split *unverified*)",
          "realism"),
    Field("battery_tau1", 1.0, "s, RC-branch time constant at k = 1, x sqrt(k); short of the bench's 4 s holds, so "
          "the bench sees r0 + r1 (*unverified*)", "realism"),
    Field("battery_idle_current", 0.24, "A, electronics current at k = 1, x k^3.5 (Bitcraze 2015 bench, 0 % PWM row)",
          "realism"),
    Field("spread_kf", 0.05, "relative 1-sigma spread of each motor's thrust coefficient (*unverified*, spec 6.3)",
          "realism"),
    Field("spread_km", 0.05, "relative 1-sigma spread of each motor's torque coefficient (*unverified*)", "realism"),
    Field("spread_tilt_deg", 1.0, "deg, 1-sigma tilt of each rotor axis about each body horizontal axis "
          "(*unverified*)", "realism"),
    Field("spread_mass", 0.02, "relative 1-sigma module mass spread, emulated as a force (the engine mass stays "
          "nominal) (*unverified*)", "realism"),
    Field("spread_com_mm", 1.0, "mm at k = 1 (x k), 1-sigma centre-of-mass offset per horizontal axis, emulated as "
          "a torque (*unverified*)", "realism"),
    Field("imbalance_mue", 2.25e-8, "kg m, imbalance mass x eccentricity per rotor at k = 1, x k^4. identified: "
          "in-hover accelerometer std about 3 m/s^2 per horizontal axis for a 30 g module (AirSim MPU6000 model, "
          "one hover dataset; not Crazyflie-specific, *unverified*)", "realism"),
    Field("rotor_inertia_jr", 3.452e-8, "kg m^2, propeller + motor rotor inertia at k = 1, x k^5 (Crazyflow 2026, "
          "cf2x_L250 prop_inertia). derived check: 0.3 g propeller (Bitcraze 47-17 page) as a tapered blade "
          "m R^2 / 6 at R = 23.1 mm, 2.7e-8, plus a 0.9 g coreless rotor at 3 mm, 0.8e-8 (*unverified*)", "realism"),
    # --- realism:actuators end ---
    # --- realism:connectors begin ---
    Field("bushing_freq_hz", 80.0, "Hz, first mode of a docked pair at k = 1, x k^-1/2 (structure: compliant). Each "
          "weld is a 6-DOF spring-damper K = (2 pi f)^2 W^-1, C = 2 zeta (2 pi f) W^-1 at the midpoint between the two "
          "CoMs, W = the pair's inverse inertia there with each module's inertia shared among its welds, so every "
          "relative mode of a pair sits at f and no mode of any structure exceeds f (explicit wrench stable at "
          "physics_hz). derived: K = M_eff (2 pi f)^2; well above a 10-20 Hz attitude loop, below physics_hz / 10",
          "realism"),
    Field("bushing_damping_ratio", 0.3, "damping ratio of every docked-pair mode (*unverified*, plan choice)", "realism"),
    Field("bushing_break", True, "welds break above bushing_pull_off_force or bushing_pull_off_moment (logged in "
          "the flight diagnostics)", "realism"),
    Field("bushing_pull_off_force", 9.8, "N at k = 1, x k^3: transmitted force that breaks a weld (reference "
          "magnitude only: ModQuad's magnetic faces, Saldana 2018; *unverified* for these cages)", "realism"),
    Field("bushing_pull_off_moment", 0.29, "N m at k = 1, x k^4: transmitted moment that breaks a weld (derived: "
          "bushing_pull_off_force at a 3 cm lever; *unverified*)", "realism"),
    Field("bushing_capture_t", 0.1, "s at k = 1, x sqrt(k): the latch pulls the snap error (up to snap_gap) out over "
          "this time (smootherstep), so the capture itself loads the weld far below pull-off (derived: about "
          "0.3 N for a 3 cm gap); 0 = the spring takes the whole error at once", "realism"),
    # --- realism:connectors end ---
    # --- realism:aero begin ---
    # analytic aerodynamics (physics/aero.py, jet.py, wind.py; docs/dev/realism/realism_aero.md). Lengths x k, times x sqrt(k)
    # for Froude-scaled modules (derived).
    Field("aero_blade_slope", 0.14, "b = sigma a / 4 of the blade-element thrust model (one parameter; theta follows "
          "from hover). identified: Kiran 2025 stacked pair, lower module at dz = 13 cm keeps 65% (docs/dev/realism/realism_aero.md); "
          "physically plausible for the CF 2.x prop (sigma ~ 0.12-0.15, a ~ 4.5-5 per rad at Re ~ 1e4, derived, "
          "*unverified*)", "realism"),
    Field("aero_rotor_drag_kd", 1.025e-6, "kg/rad, rotor drag coefficient k_d at k = 1, x k^3 (RotorPy "
          "crazyflie_params.py, Folk 2023; *unverified*: RotorPy calls its drag values partly made up)", "realism"),
    Field("aero_flap_k", 0.0, "kg m/rad, flapping-moment coefficient k_flap at k = 1, x k^4 (RotorPy "
          "crazyflie_params.py, Folk 2023: 0 for the Crazyflie)", "realism"),
    Field("aero_parallel_min", 2000, "point x source-module pairs above which the jet kernel runs on all numba "
          "threads (measured on an i7-1360P, 8 threads: 464 pairs equal, 1856 pairs 63 vs 39 us; docs/dev/realism/realism_aero.md)", "realism"),
    Field("ground_kb", 2.0, "fountain coefficient K_b of the Sanchez-Cuevas model (Sanchez-Cuevas 2017; Carter 2021 "
          "confirms K_b = 2 for the Crazyflie)", "realism"),
    Field("ground_spacing", 3.9, "rotor distance / rotor radius in the Sanchez-Cuevas model (Carter 2021: l = 90 mm, "
          "r = 23 mm)", "realism"),
    Field("ground_max", 1.25, "cap on the ground-effect thrust gain (Carter 2021 measured up to +20% and bounded the "
          "model the same way; derived)", "realism"),
    Field("ground_range", 20.0, "z/r beyond which the ground effect is exactly 0; the model's value there is "
          "subtracted so the curve stays continuous (derived; Carter 2021: < 1% above z/r ~ 8)", "realism"),
    Field("ceiling_z", None, "m, height of a ceiling plane; null = no ceiling. Ceiling effect per rotor: "
          "1/2 + 1/2 sqrt(1 + 1/(8 (z/r)^2)) (Hsiao and Chirarattananon 2018, Carter 2021 Eq. 3; *unverified*: "
          "equation read from a text extraction)", "realism", type=float, nullable=True),
    Field("ceiling_max", 1.6, "cap on the ceiling-effect gain (Carter 2021: up to +60% measured)", "realism"),
    Field("jet_length", 0.0325, "m, jet length scale l at k = 1, x k: Crazyflie body centre to motor (Kiran 2025)",
          "realism"),
    Field("jet_bd", 9.508, "centreline decay constant Bd: u_c = U_i Bd / (z/l - z0) (Kiran 2025, Table I)", "realism"),
    Field("jet_z0", -6.0585, "virtual origin z0 / l of the merged jet (Kiran 2025, Table I)", "realism"),
    Field("jet_spread", 0.0667, "half-width spreading rate S: r_half = S (z/l - z0) l (Kiran 2025, Table I)", "realism"),
    Field("jet_merge", 6.5, "z/l where the four rotor jets have merged (Kiran 2025)", "realism"),
    Field("jet_merge_start", 4.2, "z/l where merging starts (Bauersfeld 2024: 1.5 motor distances; derived with the "
          "92 mm Crazyflie motor distance)", "realism"),
    Field("jet_range", 34.0, "z/l beyond which a jet is ignored (Kiran 2025 measured to dz = 1.1 m = 34 l)", "realism"),
    Field("jet_gain", 1.0, "multiplier on the velocity of the rotor jets between modules (near and far field), for "
          "sensitivity studies; 1 = the calibrated model. Velocity-based effects (inflow, thrust loss) scale ~gain, "
          "momentum-based forces (drag on frames and rods) ~gain^2; 0 = jets off for receivers; a module's own "
          "thrust and the `jets` effect switch are untouched", "realism"),
    Field("jet_cutoff", 5.0, "radial cutoff in jet half-widths (derived: the Kiran profile is < 1% of the centreline "
          "beyond 5)", "realism"),
    Field("jet_max_delay", 1.0, "s, longest stored wake history (derived: the delay at jet_range at hover is ~0.65 s)",
          "realism"),
    Field("jet_speed_tau", 0.1, "s, low-pass time constant of the source thrust that convects the wake (derived: "
          "about the delay at 30 cm, so a motor cut does not freeze the jet in mid-air)", "realism"),
    Field("jet_ti_axial", 0.25, "axial turbulence intensity u'/u_c in a jet (round jet, self-similar region: "
          "Hussein, Capp and George 1994; Pope 2000; *unverified* for rotor wakes, Kiran 2025 report none)", "realism"),
    Field("jet_ti_lateral", 0.20, "lateral turbulence intensity v'/u_c in a jet (Hussein, Capp and George 1994; "
          "*unverified*)", "realism"),
    Field("jet_time_scale", 1.0, "integral time scale of the wake turbulence in units of r_half / u_c (derived: "
          "large-eddy turnover time; *unverified*)", "realism"),
    Field("drag_frame_cd", 1.18, "frame drag coefficient (flat plate; Jain 2019)", "realism"),
    Field("drag_frame_area", [4e-4, 4e-4, 1.2e-3], "m^2, frame projected areas along body x, y, z at k = 1, x k^2 "
          "(derived: ~35 x 12 mm side, ~35 x 35 mm top of a CF 2.x body; *unverified*)", "realism", type=float),
    Field("drag_rod_cd", 1.2, "cage-rod drag coefficient (circular cylinder, Re ~ 1e2-1e3; standard drag curve, "
          "e.g. White 2011)", "realism"),
    Field("drag_rod_segments", 2, "segments per cage rod for the distributed rod loads (2 keeps 64 caged modules "
          "under 5 ms per substep on one thread, measured; more resolves partial overlap along a rod finer)", "realism"),
    Field("wind_mean", [0.0, 0.0, 0.0], "m/s, mean wind, world", "realism", type=float),
    Field("wind_sigma", 0.1, "m/s, std of each wind component (ou). Engineering judgement for an indoor arena "
          "(Bauersfeld 2024 measured 0.06-0.12 m/s ambient motion; *unverified*)", "realism"),
    Field("wind_tau", 1.0, "s, OU time constant of the wind (engineering judgement, *unverified*)", "realism"),
    Field("wind_length", 1.0, "m, spatial correlation length of the wind field (engineering judgement, *unverified*)",
          "realism"),
    Field("wind_modes", 32, "random Fourier modes of the ou wind field", "realism"),
    Field("wind_w20", 7.72, "m/s, wind speed at 20 ft for dryden (MIL-F-8785C light turbulence, 15 kt)", "realism"),
    Field("wind_dryden_vmin", 1.0, "m/s, floor on the airspeed in the Dryden filters (they degenerate in hover; "
          "derived)", "realism"),
    # --- realism:aero end ---
    # --- realism:sensing begin ---
    # IMU: Bosch BMI088 on the Crazyflie 2.1, sampled every physics substep, then the firmware's filters
    # (sensing/imu.py, docs/dev/realism/realism_sensing.md). Effect selection is controlled by sensor_effects.
    Field("imu_gyro_noise_density", 2.4e-4, "rad/s/sqrt(Hz), gyro white noise; discretised sigma_d = density "
          "sqrt(physics_hz) (Bosch BMI088 flyer, 0.014 deg/s/sqrt(Hz))", "realism"),
    Field("imu_acc_noise_density", 2.3e-3, "m/s^2/sqrt(Hz), accelerometer white noise (Bosch BMI088 flyer, as "
          "cited in the spec; datasheet per-axis value *unverified*)", "realism"),
    Field("imu_gyro_bias_walk", 3.8785e-5, "rad/s^2/sqrt(Hz), gyro bias random walk (RotorS ADIS16448 default, "
          "Furrer 2016; conservative reference, no BMI088 figure)", "realism"),
    Field("imu_acc_bias_walk", 6.0e-3, "m/s^3/sqrt(Hz), accelerometer bias random walk (RotorS ADIS16448 "
          "default, Furrer 2016; conservative reference)", "realism"),
    Field("imu_gyro_bias0", 3.4e-4, "rad/s, 1-sigma residual gyro bias after the firmware's start-up "
          "calibration (derived: the firmware averages 512 samples at 1 kHz, sensors_bmi088_bmp3xx.c, so the "
          "residual is 2.4e-4 sqrt(1000/512))", "realism"),
    Field("imu_acc_bias0", 0.196, "m/s^2, 1-sigma accelerometer turn-on bias per axis, before the firmware's "
          "1 g magnitude calibration (RotorS ADIS16448 default 20 mg, Furrer 2016; BMI088 zero-g offset "
          "+-20 mg *unverified*)", "realism"),
    Field("imu_scale_std", 0.01, "1-sigma scale-factor error per axis (BMI088 sensitivity tolerance about "
          "1% *unverified*)", "realism"),
    Field("imu_misalign_std", 0.01, "rad, 1-sigma axis misalignment / cross-axis sensitivity (BMI088 cross-axis "
          "about 1% *unverified*)", "realism"),
    Field("imu_gyro_range_dps", 2000.0, "deg/s, gyro full scale (sensors_bmi088_bmp3xx.c: "
          "BMI088_GYRO_RANGE_2000_DPS)", "realism"),
    Field("imu_acc_range_g", 24.0, "g, accelerometer full scale (sensors_bmi088_bmp3xx.c: "
          "BMI088_ACCEL_RANGE_24G)", "realism"),
    Field("imu_bits", 16, "ADC word length; LSB = 2 range / 2^bits (int16 registers, sensors_bmi088_bmp3xx.c)",
          "realism"),
    Field("imu_gyro_lpf_hz", 80.0, "Hz, firmware gyro low-pass cut-off (GYRO_LPF_CUTOFF_FREQ, "
          "sensors_bmi088_bmp3xx.c)", "realism"),
    Field("imu_acc_lpf_hz", 30.0, "Hz, firmware accelerometer low-pass cut-off (ACCEL_LPF_CUTOFF_FREQ, "
          "sensors_bmi088_bmp3xx.c)", "realism"),
    # Positioning (sensing/positioning.py): what the module receives, timestamped at measurement time,
    # delivered after the latency, on the simulated clock.
    Field("positioning", "mocap", "external positioning fused by the estimator. mocap: motion capture pose "
          "broadcast (Crazyswarm). lighthouse: onboard Lighthouse pose. uwb: Loco UWB position only. none: IMU "
          "dead reckoning only (drifts)", "realism", ("mocap", "lighthouse", "uwb", "none")),
    Field("mocap_hz", 100.0, "Hz, motion-capture pose broadcast rate (Crazyswarm, Preiss 2017)", "realism"),
    Field("mocap_latency", 0.017, "s, capture to estimator (Gronauer 2022, arXiv 2201.01369: 15-20 ms end to "
          "end; derived: 17 ms inside that band) *unverified*", "realism"),
    Field("mocap_jitter", 1.0e-4, "m, position jitter as RMS of successive 3-D differences (Taffanel 2021, "
          "arXiv 2104.11523, Table III: Qualisys 0.1 mm); per-axis white sigma = jitter / sqrt(6) (derived)",
          "realism"),
    Field("mocap_att_std", 1.5e-3, "rad, 1-sigma attitude noise per axis (derived: per-axis marker noise "
          "0.04 mm / about 4 cm marker baseline, x sqrt(2)) *unverified*", "realism"),
    Field("mocap_dropout", 0.01, "probability that a module misses one broadcast frame (occlusion, radio loss) "
          "*unverified*", "realism"),
    Field("lighthouse_hz", 30.0, "Hz, Lighthouse pose rate (Taffanel 2021, Table III: crossing beam 30 +- 2.4 Hz "
          "LH1, 34 +- 18 Hz LH2)", "realism"),
    Field("lighthouse_latency", 0.0, "s, sweep to estimator (onboard decoding, no radio link) *unverified*",
          "realism"),
    Field("lighthouse_jitter", 3.0e-4, "m, position jitter as RMS of successive 3-D differences (Taffanel 2021, "
          "Table III: LH2 crossing beam 0.3 mm; LH1 0.6 mm)", "realism"),
    Field("lighthouse_att_std", 4.0e-3, "rad, 1-sigma attitude noise per axis (derived: per-axis jitter "
          "0.12 mm / about 3 cm sensor spacing on the deck, x sqrt(2)) *unverified*", "realism"),
    Field("lighthouse_bias", 0.02, "m, RMS of the slowly varying, position-dependent bias (Taffanel 2021: mean "
          "Euclidean error 2-4 cm, about 1 cm on average)", "realism"),
    Field("lighthouse_bias_length", 2.0, "m, spatial wavelength of the Lighthouse bias field *unverified*",
          "realism"),
    Field("lighthouse_dropout", 0.0, "probability that a module misses one Lighthouse pose *unverified*",
          "realism"),
    Field("uwb_hz", 100.0, "Hz, UWB position rate *unverified*", "realism"),
    Field("uwb_latency", 0.0, "s, UWB to estimator (onboard) *unverified*", "realism"),
    Field("uwb_std", 0.1, "m, 1-sigma UWB position noise per axis (Bitcraze Loco positioning: about 10 cm)",
          "realism"),
    # Estimator (sensing/estimator.py): per-module error-state EKF on the firmware's default noises.
    Field("ekf_acc_model", "full", "EKF accelerometer model. full: the whole measured specific force (the "
          "firmware's on-ground branch, kalman_core.c predictDt; right for docked modules, whose welds push them "
          "sideways). thrust_axis: only the body-z accelerometer (the firmware's in-flight branch, quadIsFlying; "
          "assumes a lone quadrotor and fails for tilted docked modules)", "realism", ("full", "thrust_axis")),
    Field("ekf_acc_bias", True, "EKF also estimates the accelerometer bias (3 more states, as PX4 EKF2 does; not in "
          "the Crazyflie firmware). Needed with ekf_acc_model: full, where an uncalibrated 20 mg offset otherwise "
          "biases the velocity estimate. false: the firmware's 9-state filter", "realism"),
    Field("ekf_acc_bias_walk", 6.0e-3, "m/s^3/sqrt(Hz), EKF process noise on the accelerometer bias (derived: matched "
          "to imu_acc_bias_walk)", "realism"),
    Field("ekf_init_acc_bias", 0.196, "m/s^2, initial accelerometer-bias std (derived: matched to imu_acc_bias0)",
          "realism"),
    Field("ekf_proc_acc_xy", 0.5, "m/s^2, EKF process noise on horizontal acceleration, added as (q dt^2)^2 and "
          "(q dt)^2 each substep (kalman_core_params_defaults.h procNoiseAcc_xy)", "realism"),
    Field("ekf_proc_acc_z", 1.0, "m/s^2, EKF process noise on vertical acceleration (kalman_core_params_defaults.h "
          "procNoiseAcc_z)", "realism"),
    Field("ekf_gyro_rp", 0.1, "rad/s, EKF gyro noise on roll and pitch (kalman_core_params_defaults.h "
          "measNoiseGyro_rollpitch)", "realism"),
    Field("ekf_gyro_yaw", 0.1, "rad/s, EKF gyro noise on yaw (kalman_core_params_defaults.h measNoiseGyro_yaw)",
          "realism"),
    Field("ekf_pos_std", 0.01, "m, position std the EKF assumes for mocap and Lighthouse poses "
          "(crtp_localization_service.c extPosStdDev); UWB uses uwb_std", "realism"),
    Field("ekf_quat_std", 4.5e-3, "rad, attitude std the EKF assumes for poses (crtp_localization_service.c "
          "extQuatStdDev)", "realism"),
    Field("ekf_init_pos_xy", 100.0, "m, initial horizontal position std (kalman_core_params_defaults.h "
          "stdDevInitialPosition_xy)", "realism"),
    Field("ekf_init_pos_z", 1.0, "m, initial vertical position std (stdDevInitialPosition_z)", "realism"),
    Field("ekf_init_vel", 0.01, "m/s, initial velocity std (stdDevInitialVelocity)", "realism"),
    Field("ekf_init_att", 0.01, "rad, initial attitude std (stdDevInitialAttitude_rollpitch/_yaw)", "realism"),
    Field("ekf_att_reset", 0.5, "rad, re-initialise a module's attitude from a pose whose attitude disagrees by more "
          "than this (simulation guard for set_attitude, which turns modules instantly; not in the firmware)",
          "realism"),
    # --- realism:sensing end ---
    # --- realism:viz begin ---
    Field("smoke_rate", 1500.0, "1/(N s), wake smoke (plume: smoke or air, replay layer smoke): tracers released per second "
          "per newton of rotor thrust, lowered for every rotor alike when smoke_max would not hold smoke_life s of "
          "smoke. Visual only (viz/smoke.py)", "realism"),
    Field("smoke_life", 0.8, "s, lifetime of a smoke tracer", "realism"),
    Field("smoke_max", 1500, "smoke tracers in flight at most, live and in each replay frame", "realism"),
    Field("smoke_flow", "aero", "what carries the smoke. aero: the realism layer's air velocity (Aero.velocity_at: "
          "jets and wind, the air the physics uses when available). jet: a stand-alone rotor-jet field "
          "from the rotor thrusts (Kiran 2025 centreline law, viz/smoke.py), visual only", "realism", ("aero", "jet")),
    Field("arrow_length", 0.06, "m, rotor-thrust arrow at hover thrust (a quarter of its module's weight) on a "
          "scale-1 module; x Froude scale k", "realism"),
    Field("aero_arrow_length", 0.1, "m, aero-force arrow per 10% of its module's weight", "realism"),
    Field("layers", ["all"], "replay layers to record into output_folder (replay.json + replay.bin, viz/export.py; "
          "task: replay shows them). all (default), none (write nothing), a list of layers (rotors,flow) or a list of "
          "exclusions (-smoke,-flow: all but those). Layers: " + ", ".join(LAYERS) + "; core (time, true pose, "
          "setpoints) is always recorded when anything is. Layers a run cannot provide are skipped with a note "
          "(estimate and sensors need onboard sensing; power needs Crazyflie actuators; smoke and flow need an air model). benchmark, scalability "
          "and physics_benchmark runs, and the runs of scorecard/ablation/gate ensembles, record nothing unless "
          "layers is set explicitly. With sim: both, one folder per backend under output_folder. Visual only: "
          "never changes the physics (docs/dev/realism/realism_viz.md)", "realism", type=str),
    Field("replay_rate", 30, "Hz of sim time, replay frame rate (a divisor of freq)", "realism"),
    Field("replay_dir", [], "task: replay: replay folder(s) written by a run (layers); two are shown side by side "
          "on one clock (e.g. realism: ideal and full); a folder that holds runs at any depth opens the gallery of them "
          "(docs/dev/realism/realism_viz.md)", "realism", type=str),
    Field("replay_port", 8765, "task: replay: port of the viewer on localhost", "realism"),
    Field("simulate_dir", "results/simulate", "task: replay: where runs launched from the replay server's Simulate "
          "page are written, one folder per run (scenario.yaml + replay + summary.json + stdout.log); the gallery "
          "lists them too", "realism"),
    Field("replay_video", None, "task: replay: render the replay to this MP4 (replay_video_size x replay_video_scale "
          "pixels, 30 fps, headless Chromium + ffmpeg) and exit, instead of serving it. null = serve", "realism",
          type=str, nullable=True),
    Field("replay_video_speed", 1.0, "task: replay: playback speed of replay_video (0.5 = half speed)", "realism"),
    Field("replay_video_size", [1920, 1080], "task: replay: replay_video page size [width, height] in CSS pixels "
          "(the layout the viewer sees)", "realism"),
    Field("replay_video_scale", 1, "task: replay: replay_video pixels per CSS pixel (device scale factor); 2 renders "
          "every frame at twice the size for sharp lines and text (about 4x slower)", "realism"),
    Field("replay_video_panel", True, "task: replay: show the plot column and the layer legend in replay_video; "
          "false gives the 3-D view the whole frame (viewer URL: charts=0&panel=0)", "realism"),
    Field("replay_show", [], "task: replay: what the viewer and replay_video show, as the viewer's layers= list "
          "(bodies, target, est, thrust, speed, rforce, air, total, weld, smoke, slice, ground, arrows, strain, "
          "sensors, power; a layer name turns on all its views). [] = the viewer's defaults (bodies, slice, "
          "thrust, strain)", "realism", type=str),
    # --- realism:viz end ---
    # --- realism:evidence begin ---
    # Evidence harness (tasks/scorecard.py, ablation.py, gate.py; benchmarks/ensemble.py). extra evidence=True:
    # these fields steer the harness itself and are never forwarded to, or recorded as, a run's realism setting.
    Field("summary_json", None, "path of a JSON summary written at the end of task: dock and task: hover runs "
          "(checks, mission values, phases, wall time, seed, realism fields and diagnostics). null = none",
          "realism", type=str, nullable=True, extra={"evidence": True}),
    Field("ensemble_workers", None, "parallel runs in scorecard/ablation/gate ensembles. null = min(hardware "
          "threads, MemAvailable / measured per-run peak RSS); a number caps that (the memory rule still holds)",
          "realism", type=int, nullable=True, extra={"evidence": True}),
    Field("ensemble_peak_rss_mb", None, "MB, per-run peak memory used to size ensembles. null = measure it on "
          "the first run, run alone as a probe (/proc VmHWM and wait4)", "realism", type=float, nullable=True,
          extra={"evidence": True}),
    Field("ensemble_mem_reserve_mb", 256.0, "MB of MemAvailable an ensemble never plans to use (headroom for "
          "the desktop)", "realism", extra={"evidence": True}),
    Field("ensemble_timeout", 1800.0, "s, wall-clock limit per run in an ensemble; a run over it is killed "
          "and counted as failed", "realism", extra={"evidence": True}),
    Field("scorecard_entries", [], "task: scorecard registry: one mapping per virtual experiment (name, kind "
          "bench|flight, call or scenario/overrides/metric, target, band, unit, source, real_test). Empty = the "
          "entries of scenarios/realism/scorecard.yaml", "realism", type=dict, is_list=True,
          extra={"evidence": True}),
    Field("scorecard_only", [], "task: scorecard: run only these entry names (empty = all)", "realism",
          type=str, extra={"evidence": True}),
    Field("ablation_seeds", 8, "task: ablation: seeds per cell (seed, seed+1, ...; spec section 10 asks >= 8)",
          "realism", extra={"evidence": True}),
    Field("ablation_scenarios", ["scenarios/hover/tetra.yaml", "scenarios/realism/stacked_pair.yaml",
                                 "scenarios/tetra/4.yaml", "scenarios/box/3x3/fail.yaml",
                                 "scenarios/dodeca/quad/circle.yaml"],
          "task: ablation: scenarios flown in every cell (a missing file is skipped with a note)", "realism",
          type=str, extra={"evidence": True}),
    Field("ablation_backend", "mujoco", "task: ablation: simulator of every run", "realism",
          ("mujoco", "pybullet"), extra={"evidence": True}),
    Field("gate_scenarios", ["scenarios/*/*.yaml"],
          "task: gate: glob patterns (** allowed) of the scenarios to run; masters and the examples/, "
          "physics/, realism/, studies/ files are always left out", "realism", type=str,
          extra={"evidence": True}),
    Field("gate_variants", ["base", "circle", "fail"],
          "task: gate: variants every layout file (scenarios/<cage>/<layout>.yaml) runs: base as the file is, "
          "circle with circle: true, fail with failure: true; world/ and hover/ files run once", "realism",
          type=str, choices=("base", "circle", "fail"), extra={"evidence": True}),
    Field("gate_backends", ["mujoco", "pybullet"], "task: gate: simulators to run every scenario on", "realism",
          type=str, choices=("mujoco", "pybullet"), extra={"evidence": True}),
    # --- realism:evidence end ---
    # ---------------------------------------------------------------- module
    Field("cage", "box", "cage around each CF2X: box (docked face to face, or half a face between offset "
          "rows), tetra (regular tetrahedron, docked vertex to vertex), triangle (triangular prism, see "
          "triangle_connect), hex (hexagonal prism, docked face to face), dodeca (regular dodecahedron, docked as "
          "in the Dodecacopter: two shared vertices, coplanar faces), tiling (a mix of polygon prisms, see "
          "`tiling`) or none (bare CF2X, task: hover only)",
          "module", ("box", "tetra", "triangle", "hex", "dodeca", "tiling", "none")),
    Field("tiling", "3.4.6.4", "tiling cages: an edge-to-edge tiling of regular polygons, named by the polygons "
          "round each vertex. 3.4.6.4 triangles + squares + hexagons, 3.6.3.6 triangles + hexagons, 3.3.3.4.4 "
          "and 3.3.4.3.4 triangles + squares, 4.8.8 squares + octagons, 4.6.12 squares + hexagons + 12-gons, "
          "3.12.12 triangles + 12-gons; 4.4.4.4, 3.3.3.3.3.3, 6.6.6 one polygon. Every tile is a module, an "
          "n-gon prism docked face to face", "module", TILINGS, cages=("tiling",)),
    Field("tile_edge", 0.23, "m, tiling cages: polygon edge shared by every tile (0.23 fits a CF2X in a "
          "triangle)", "module", cages=("tiling",)),
    Field("rod_density", 0.0026, "kg/m, tiling cages: rod mass per metre (a 120 mm box cage of 3 g has 2.6 g/m)",
          "module", cages=("tiling",)),
    Field("drone_scale", "1", "drone size, as a Froude scale k of the CF2X: lengths x k, mass x k^3, thrust "
          "coefficient x k^4 (same thrust-to-weight). A number, or fit: each module type gets the largest "
          "drone that clears its cage by cage_clearance (so big tiles carry big drones)", "module", type=str),
    Field("cage_color", None, "cage RGBA, e.g. 0.9,0.9,0.9,1. null: one colour per module type (amber, teal, "
          "pink, ...), so mixed modules stand out", "module", type=float, nullable=True, is_list=True),
    Field("box_size", [0.12, 0.12, 0.05], "m, box cage x, y, z size (x and y are also the slot pitch)", "module",
          cages=("box",)),
    Field("tetra_edge", 0.31, "m, tetra cage edge (also the neighbour distance in a pyramid)", "module",
          cages=("tetra",)),
    Field("triangle_edge", 0.23, "m, triangle cage edge", "module", cages=("triangle",)),
    Field("triangle_connect", "edge", "edge: every module points the same way (one vertex on +y) and "
          "neighbours share a vertical cage edge, one edge length apart. face: modules alternate pointing +y "
          "and -y (turned 180 deg about z) and neighbours share a full face, edge / sqrt(3) apart",
          "module", ("edge", "face"), cages=("triangle",)),
    Field("hex_edge", 0.07, "m, hex cage edge (neighbour distance = sqrt(3) x edge, flat to flat)", "module",
          cages=("hex",)),
    Field("prism_height", 0.05, "m, height of the triangle and hex prisms", "module", cages=("triangle", "hex")),
    Field("dodeca_edge", 0.06, "m, dodeca cage edge (neighbour distance = sqrt(2) x golden ratio x edge)",
          "module", cages=("dodeca",)),
    Field("tilt", "none", "dodeca: none (every rotor axis vertical) or alternate: each module off the "
          "assembly's vertical axis turns onto a cage symmetry that tilts its rotor axis 41.8 deg onto a "
          "neighbouring cage vertex, picked so that the tangential tilt alternates in sign around the centre "
          "(the 6-DOF hexarotor of Garanger et al. 2026). Modules dock upright and are turned at the snap",
          "module", ("none", "alternate"), cages=("dodeca",)),
    Field("cage_mass", 0.003, "kg, whole cage, spread over the rods by length", "module"),
    Field("cage_rod_radius", 0.001, "m, rod radius (visual and collision)", "module"),
    Field("cage_clearance", 0.005, "m, the cage must clear every CF2 mesh vertex by at least this", "module"),
    # ---------------------------------------------------------------- layout
    Field("layout", "square", "shape the modules dock into, `size` sets how big. Flat: rows (the `rows` "
          "field), square (size x size), triangle (side size), rhombus (side size), hexagon (side size). "
          "3-D (tetra, dodeca): pyramid (tetrahedral stack, size layers). Tilings: rings (the centre tile and "
          "`size` rings of docked neighbours)", "layout",
          ("rows", "square", "triangle", "rhombus", "hexagon", "pyramid", "rings")),
    Field("size", 3, "layout size: side length in modules, or layers of a pyramid", "layout"),
    Field("rows", [2, 3, 2], "layout rows: modules per row, top (+y) row first, every row centred. Box: rows "
          "of equal parity line up (full faces), others sit half a cage off (half faces). Triangular "
          "lattices (hex, dodeca, triangle): rows always sit half a slot off; a row with the parity of the "
          "one above shifts half a slot to +x. Face-docked triangles: counts are triangles per row",
          "layout"),
    Field("fill", "solid", "which modules of the shape to keep: solid (all), hollow (those on the convex "
          "hull's boundary: a flat shape's outline, a 3-D shape's surface) or frame (those on the hull's edges: "
          "the outline, or a 3-D shape's edge skeleton). hexagon 2 + frame = ring of 6. Tilings: hollow and frame "
          "both keep a docked outline (interior tiles dropped while the rest stays connected)", "layout",
          ("solid", "hollow", "frame")),
    Field("fractal", 1, "levels of self-similar repetition of the (filled) shape: each level puts a copy at "
          "every module, scaled up just enough not to overlap. triangle 2 -> Sierpinski triangle (3^L), "
          "pyramid 2 -> Sierpinski tetrahedron (4^L), square 3 + frame -> Sierpinski carpet (8^L)", "layout"),
    # ---------------------------------------------------------------- approach
    Field("start_spacing", 0.5, "m, ground distance between neighbouring module centres at the start", "approach"),
    Field("z0", None, "m, start height of the module CoMs. null = resting on the cage bottom "
          "(box, triangle, hex 0.03; tetra 0.07; dodeca 0.09)", "approach", type=float, nullable=True),
    Field("stage_spacing", 0.01, "m, distance between neighbouring module centres at the staging points, where "
          "the modules hold before they close in to dock (the layout scaled up). Never less than stage_gap "
          "between the cages' bounding spheres, so the default is the tightest spread stage_gap allows",
          "approach"),
    Field("stage_gap", 0.05, "m, least clearance between neighbouring cages' bounding spheres at the staging "
          "points; raise it for a wider spread, lower it (even 0) for a tighter one", "approach"),
    Field("meet_z", 1.0, "m, docking height of the assembly CoM", "approach"),
    Field("stage_clearance", 0.3, "m, lowest cage height at the staging points", "approach"),
    Field("rise_t", 3.0, "s, climb from the ground to the staging points", "approach"),
    Field("close_t", 4.0, "s, contract from the staging points to the slots", "approach"),
    Field("snap_gap", 0.03, "m, every docked pair within this of its slot offset triggers the welds (the one docking rule, "
          "for every structure: rigid, compliant and elastic)", "approach"),
    Field("snap_timeout", 5.0, "s after rise_t + close_t without a snap: the run stops and fails", "approach"),
    Field("hover_t", None, "s, hover at meet_z after the snap (the assembly hover check is taken at its end). null = "
          "3 with aero: analytic, else 1: closing the formation adds the neighbours' jet and wake "
          "loads at the snap, a thrust deficit the assembly integral needs 2-3 s to learn (hex/7: 5.7 cm at 1 s, "
          "4.0 cm at 2 s; docs/dev/realism/realism_control.md)", "approach", type=float, nullable=True),
    # ---------------------------------------------------------------- failure
    Field("failure", False, "add the failure segment: climb to fail_z, hold, failure, recover, final hover",
          "failure"),
    Field("fail_modules", "edge", "failing module IDs in map order, starting at 0; [] selects none. "
          "edge selects the -x edge of the bottom layer", "failure", type=int),
    Field("fail_z", 1.0, "m, climb or descend here before the failure", "failure"),
    Field("hold_t", 1.0, "s, hover at fail_z before the failure", "failure"),
    Field("outage", 0.5, "fraction of commanded thrust a failing module keeps (0 = motors off)", "failure"),
    Field("outage_t", 0.5, "s, failure duration", "failure"),
    Field("final_t", 3.0, "s, hover after recovery, before landing", "failure"),
    Field("recover_pos_tol", 0.05, "m, 'stable' after a failure: position error below this", "failure"),
    Field("recover_vel_tol", 0.05, "m/s, 'stable': speed below this", "failure"),
    Field("recover_tilt_deg", 3.0, "deg, 'stable': tilt below this", "failure"),
    Field("recover_rate_tol", 0.1, "rad/s, 'stable': body rate below this", "failure"),
    # ---------------------------------------------------------------- circle
    Field("circle", False, "add the circle segment after the hover (and after the failure segment)", "circle"),
    Field("radius", 1.0, "m, circle radius", "circle"),
    Field("laps", 2.0, "laps around the circle", "circle"),
    Field("lap_t", 10.0, "s, average time per lap (speed follows 1 - cos, peak = 2 x average)", "circle"),
    # ---------------------------------------------------------------- land
    Field("climb_rate", 1.0, "m/s, climb or descent to fail_z", "land"),
    Field("land_speed", 1.0, "m/s, descent speed above land_slow_below", "land"),
    Field("land_speed_low", 0.3, "m/s, descent speed below land_slow_below", "land"),
    Field("land_slow_below", 1.0, "m, height where the descent slows down", "land"),
    # ---------------------------------------------------------------- controller
    Field("controller", "centralised", "after docking: centralised assembly wrench allocation; distributed: retained "
          "module PIDs with neighbour error exchange; decentralised: retained module PIDs using only own state and assigned trajectory",
          "controller", ("centralised", "distributed", "decentralised")),
    Field("controller_executor", "serial", "per-module PID execution: serial, persistent threads or mpi4py workers "
          "(pip install mpi4py). Physics stays in the owning process", "controller", ("serial", "threads", "mpi")),
    Field("controller_workers", 4, "maximum workers for per-module PID computation (one batch per worker per tick)", "controller"),
    Field("coordination_kp", 4.0, "s^-2, distributed neighbour position-error consensus gain after docking", "controller"),
    Field("coordination_kd", 2.0, "s^-1, distributed neighbour velocity-error consensus gain after docking", "controller"),
    Field("pos_wn", 2.5, "rad/s, assembly position loop natural frequency", "controller"),
    Field("module_wn", 4.0, "rad/s, per-module position loop during approach and retained after docking in local modes (pushes into "
          "the downwash of modules above)", "controller"),
    Field("pos_zeta", 0.9, "position loop damping ratio", "controller"),
    Field("pos_froude", None, "Froude-scale the position loop like the attitude loop (pos_wn, module_wn x k^-1/2 for "
          "drones of scale k), so a big module keeps the attitude/position bandwidth ratio of a CF2X (20 / 4). "
          "Unscaled, a k = 4.6 octagon module has attitude 9.3 vs position 4 rad/s and, behind its 0.15 s rotor, "
          "oscillates to 43 deg tilt (module_wn 2.5: 4 deg; docs/dev/realism/realism_control.md). null = true with actuators: "
          "crazyflie (lagging rotors), else false (upstream behaviour)", "controller", type=bool, nullable=True),
    Field("ki_ratio", 0.256, "integral gain KI = ki_ratio wn^3 (s^-3), removes the steady downwash sag. "
          "0 = PD only", "controller"),
    Field("assembly_rate", None, "body rate the assembly controller damps with. first: module 0's gyro (estimate); "
          "mean: the mass-weighted mean of every module's, in the assembly frame, which averages out the relative "
          "modes of compliant welds (80 Hz bushings) instead of feeding one module's vibration to every rotor. "
          "null = mean with structure: compliant, else first (rigid welds, upstream behaviour)",
          "controller", ("first", "mean"), type=str, nullable=True),
    Field("carry_integral", True, "at the snap, start the assembly integral at the mean module integral "
          "(keeps the downwash already learnt)", "controller"),
    Field("att_wn_rp", 20.0, "rad/s, attitude loop natural frequency, roll and pitch", "controller"),
    Field("att_wn_yaw", 8.0, "rad/s, attitude loop natural frequency, yaw", "controller"),
    Field("att_zeta", 0.8, "attitude loop damping ratio", "controller"),
    Field("att_ki_ratio", None, "attitude integral gain KiR = att_ki_ratio wn^3 (s^-3) on the body-frame attitude "
          "error, rejects constant torque biases (CoM offset, rotor tilt, kf/km spread) the way the Crazyflie "
          "firmware's attitude and rate integrals do (pid_attitude: roll/pitch KI 3, rate KI 500). null = 0 with "
          "actuators: ideal (upstream behaviour) and 0.1 with actuators: crazyflie (spread units)", "controller", type=float, nullable=True),
    Field("motor_lag_comp", None, "s, rotor-lag compensation in the geometric controller: each rotor is commanded "
          "t + tau dt/dt (clipped to [0, f_max]) so a first-order rotor of time constant tau delivers t, as "
          "motor-dynamics-aware controllers do (Faessler 2017, INDI: Smeur 2016, Tal 2021); x sqrt(k) when "
          "Froude-scaled. With the lag uncompensated the attitude loop tau s^3 + s^2 + 2 zeta wn s + wn^2 is stable "
          "only for wn < 2 zeta / tau (22 rad/s at 72 ms), so att_wn_rp = 20 tumbles. null = 0 with actuators: "
          "ideal (instant rotors) and motor_tau_rise with actuators: crazyflie (the nominal spin-up the firmware would "
          "be tuned for; 0 = off)", "controller", type=float, nullable=True),
    Field("motor_lag_comp_gain", 4.0, "high-frequency gain cap of the rotor-lag compensation: it is the lead-lag "
          "(tau s + 1) / (tau s / gain + 1), exact up to gain / tau (56 rad/s at 72 ms) and no more than gain x above "
          "it, so gyro noise and the compliant-weld modes are not amplified without bound", "controller"),
    Field("assembly_rolloff_hz", 20.0, "Hz at k = 1 (x k^-1/2), first-order roll-off after the assembly controller's "
          "rotor-lag compensation, keeping its high-frequency gain off the structural modes of compliant welds "
          "(bushing_freq_hz and below); single modules have none and keep the plain lead-lag. 0 = none. 20 Hz: 30 Hz still "
          "chatters at the ~75 Hz bushing mode on tetra/recursive (11.6 cm sag), 10 and 20 Hz hold it to 0.5 cm",
          "controller"),
    Field("att_i_max_deg", 10.0, "deg, anti-windup: the attitude integral may shift the attitude equilibrium by at "
          "most this angle (|KiR i| <= KR x this), about 4x the 2.7 deg trim of a 1 mm CoM offset on a bare CF2X at wn = 20",
          "controller"),
    Field("allocation", "capacity", "how the assembly controller shares thrust when rotors differ (mixed drone "
          "sizes, tilted rotors): capacity (each rotor in proportion to its maximum thrust, so all saturate "
          "together) or equal (least-norm thrusts). Identical upright modules keep the prioritised allocation",
          "controller", ("capacity", "equal")),
    Field("max_tilt_deg", 35.0, "deg, cap on the commanded tilt", "controller"),
    # ---------------------------------------------------------------- checks
    Field("check_hover_cm", 5.0, "cm, hover position error after the snap", "checks"),
    Field("check_slot_cm", 0.5, "cm, worst slot error (assembly stays rigid)", "checks"),
    Field("check_upset_deg", 2.0, "deg, the failure must tilt the assembly more than this ...", "checks"),
    Field("check_upset_drop", 0.05, "m, ... or drop it more than this", "checks"),
    Field("check_recover_margin", 0.1, "m, lowest CoM during recovery stays this far above the ground rest "
          "height", "checks"),
    Field("check_final_cm", 5.0, "cm, final hover error after recovery", "checks"),
    Field("check_circle_cm", 10.0, "cm, worst circle tracking error", "checks"),
    Field("check_land_cm", 2.5, "cm, landed CoM height above the ground rest height", "checks"),
    Field("check_land_tilt_deg", 5.0, "deg, landed tilt", "checks"),
    Field("check_land_speed", 0.05, "m/s, landed speed", "checks"),
    # ---------------------------------------------------------------- hover task
    Field("hover_target", [0.0, 0.0, 1.0], "m, hover task: target position", "hover"),
    Field("hover_duration", 10.0, "s, hover task: flight time", "hover"),
    Field("hover_controller", None, "hover task controller. stock: the simulator's own PID, gains untouched "
          "(DSLPIDControl / PIDControl) at hover_ctrl_freq; geometric: the project's controller (dock/controller.py) "
          "at freq on the onboard estimate. null = geometric with actuators: crazyflie or sensing: onboard, else stock "
          "(the stock PID has no roll/pitch integral and runs at 48 Hz: it drifts metres on unit spread behind the "
          "rotor lag, docs/dev/realism/realism_control.md)", "hover", ("stock", "geometric"), type=str, nullable=True),
    Field("hover_ctrl_freq", 48, "Hz, hover task: stock PID rate (physics runs at freq)", "hover"),
    Field("hover_tol", 0.05, "m, hover task: final position error check", "hover"),
    # ---------------------------------------------------------------- plume
    Field("plume", "auto", "live aero overlay in the viewer (needs gui). smoke: wake tracers coloured by air speed; "
          "forces: rotor-thrust arrows and each module's aero-force arrow; air: both (viz/overlay.py). "
          "Isolines of equal force (viz/plume.py): dw (downwash), gnd (ground effect), drag, all. "
          "auto: air for a sampled air field, forces otherwise, off without gui. Bare --plume means air",
          "plume", ("auto", "off", "air", "smoke", "forces", "dw", "gnd", "drag", "all")),
    Field("plume_rate", 30.0, "Hz of sim time, redraw rate of the live overlay (isolines, smoke, arrows); the "
          "smoke is advected at this rate", "plume"),
    Field("plume_levels", [0.02, 0.1, 0.5], "isoline levels, multiples of one module's weight W, weakest first",
          "plume"),
    # ---------------------------------------------------------------- logging
    Field("plot", False, "plot the flight log at the end (shared Logger, opens a window)", "logging"),
    Field("live_plot", False, "open a window that plots the run as it flies: height, horizontal error and tilt "
          "of each assembly, against their targets", "logging"),
    Field("live_plot_rate", 5.0, "Hz of sim time, live plot refresh rate", "logging"),
    Field("save_log", False, "save the flight log as .npy into output_folder", "logging"),
    Field("log_rate", 48, "Hz, flight log sample rate (used by plot and save_log)", "logging"),

]

BY_NAME = {f.name: f for f in FIELDS}
assert len(BY_NAME) == len(FIELDS), "duplicate field name"
assert all(f.group in GROUPS for f in FIELDS)
assert all(set(f.cages) <= set(CAGE_LAYOUTS) for f in FIELDS)
