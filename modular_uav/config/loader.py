"""Build the run config: field defaults < scenario YAML < command line.

    cfg = load(["--scenario", "scenarios/box/3x3.yaml", "--sim", "mujoco"])

A scenario YAML is a flat mapping of field names (see fields.py / master.yaml).
Unknown keys and wrong types are errors, so a typo never silently falls back to a default.
"""
import argparse
import math
import sys
from pathlib import Path
from types import SimpleNamespace

import yaml

from modular_uav.config import help as helpscreen
from modular_uav.config.fields import BY_NAME, CAGE_LAYOUTS, EFFECTS, FIELDS, GROUPS, LAYERS, MODEL_DEFAULTS
from modular_uav.utils.utils import str2bool

NULLS = ("null", "none", "~")
# Fields removed by the field schema v2 (2026-12-07) -> what replaces them; named in the error, never aliased.
RENAMED = {
    "physics": "aero (none | upstream | regularised | analytic | navier_stokes)",
    "downwash_model": "aero (original -> upstream, regularised, navier_stokes)",
    "aero_fidelity": "aero (analytic; ideal -> none)", "cage_model": "structure (rigid | elastic)",
    "dock_model": "structure (weld -> rigid, compliant)", "estimator": "sensing (ekf -> onboard, true -> truth)",
    "wind_on": "wind (off | mean | ou | dryden)", "wind_model": "wind (off | mean | ou | dryden)",
    "actuator_noise": "actuator_effects (0 -> -thrust_noise)",
    "sensor_noise": "sensor_effects (0 -> -imu_noise,-imu_bias,-imu_scale,-pos_noise,-pos_bias)",
    "aero_rho": "air_density", "air_wind": "wind_mean", "aero_rod_cd": "drag_rod_cd",
    "aero_body_cd": "drag_frame_cd", "fail_mask": "fail_modules (module ids, e.g. [0, 3, 6], or edge)",
    "save_replay": "layers (true -> all, false -> none)",
    **{f"contact_{k}": f"elastic_contact_{k}" for k in ("stiffness", "damping", "friction")},
    **{f"dock_{k}": f"elastic_dock_{k}" for k in ("stiffness", "angular_stiffness")},
    # 2026-12-08: elastic docking uses snap_gap like every structure; no extra gap, speed or angle gates
    **{f"{p}capture_{k}": "snap_gap (every structure docks within it; the elastic-only capture gates were removed)"
       for p in ("dock_", "elastic_dock_") for k in ("gap", "speed", "angle")},
    **{old: f"actuator_effects ({new})" for old, new in (("motor_lag", "motor_lag"), ("motor_noise", "thrust_noise"),
        ("pwm_quantisation", "pwm"), ("battery_sag", "battery"), ("spread_units", "unit_spread"),
        ("imbalance_force", "imbalance"), ("rotor_inertia_torques", "rotor_inertia"))},
    **{old: f"aero_effects ({new})" for old, new in (("aero_inflow", "inflow"), ("aero_vrs", "vrs"),
        ("aero_rotor_drag", "rotor_drag"), ("ground_effect", "ground"), ("jet_downwash", "jets"),
        ("jet_delay", "jet_delay"), ("jet_turbulence", "turbulence"), ("drag_body", "body_drag"))},
    **{old: f"sensor_effects ({new})" for old, new in (("imu_noise", "imu_noise"), ("imu_bias", "imu_bias"),
        ("imu_scale", "imu_scale"), ("imu_quantisation", "imu_quantisation"), ("imu_vibration", "imu_vibration"),
        ("imu_lpf", "imu_filters"), ("positioning_noise", "pos_noise"), ("positioning_bias", "pos_bias"),
        ("positioning_latency", "pos_latency"), ("positioning_dropouts", "pos_dropouts"))},
}


def _unknown(names):
    """Message for unknown field names, with the replacement of each removed one."""
    hints = [f"{n} (now {RENAMED[n]})" for n in names if n in RENAMED and n not in BY_NAME]
    rest = [n for n in names if n not in RENAMED or n in BY_NAME]
    return ", ".join(hints + rest)
SELECTIONS = {"layers": LAYERS, **EFFECTS}


class ConfigError(ValueError):
    pass


def _convert(f, v, where):
    """Coerce one value (from YAML or a CLI string) to the field's type."""
    if v is None or (f.nullable and isinstance(v, str) and v.lower() in NULLS):   # cage: none is a choice, not null
        if f.nullable:
            return None
        raise ConfigError(f"{where}: {f.name} cannot be null")
    try:
        if f.name == "fail_modules":
            items = [x for s in (v if isinstance(v, (list, tuple)) else [v])
                     for x in (str(s).replace(",", " ").split() if isinstance(s, str) else [s])]
            if list(items) == ["edge"]:                    # YAML `edge` or the flag `--fail_modules edge`
                return "edge"
            if list(items) == ["[]"]:
                return []
            ids = [int(x) for x in items]
            if any(isinstance(x, bool) or i != float(x) or i < 0 for i, x in zip(ids, items)):
                raise ValueError
            if len(ids) != len(set(ids)):
                raise ConfigError(f"{where}: fail_modules needs distinct module IDs")
            return sorted(ids)
        if f.kind == "bool":
            return str2bool(v)
        if f.kind == "list":
            # "3,3,3", "3 3 3", ["3,3,3"] (one quoted CLI word) and [3, 3, 3] all mean the same list
            items = [x for w in (v if isinstance(v, (list, tuple)) else [v])
                     for x in (str(w).replace(",", " ").split() if isinstance(w, str) else [w])]
            out = [f.elem_type(x) for x in items]
            if f.elem_type is int and any(float(x) != int(float(x)) for x in items):
                raise ValueError
            if f.name in SELECTIONS:
                _selection(f.name, tuple(out))
                return [x.lower() for x in out]
            if f.choices and any(x not in f.choices for x in out):
                raise ConfigError(f"{where}: {f.name} entries must be from {', '.join(map(str, f.choices))}")
            return out
        if f.elem_type is int:
            if float(v) != int(float(v)):
                raise ValueError
            return int(float(v))
        out = f.elem_type(v)
    except ConfigError:
        raise
    except (ValueError, TypeError, OverflowError, argparse.ArgumentTypeError):
        raise ConfigError(f"{where}: {f.name} = {v!r} is not a valid {f.elem_type.__name__}"
                          + (" list" if f.kind == "list" else "")) from None
    if f.choices and out not in f.choices:
        raise ConfigError(f"{where}: {f.name} = {out!r}, choose from {', '.join(f.choices)}")
    return out


LEGACY_CAGES = ("box", "tetra", "triangle", "hex", "dodeca", "tiling")
LEGACY_VARIANTS = {"base": {}, "circle": {"circle": True}, "fail": {"failure": True}}


def legacy_scenario(path):
    """Old layout path scenarios/<cage>/<layout>/<variant>.yaml -> (new_path, overrides), or None.

    The three variant files of a layout were merged into scenarios/<cage>/<layout>.yaml (2026-12-08); the variant is
    now a flag (circle: true / failure: true). Only a path that no longer exists, whose layout file does, maps."""
    p = Path(path)
    new = p.parent.parent / f"{p.parent.name}.yaml"
    if p.is_file() or p.stem not in LEGACY_VARIANTS or p.suffix != ".yaml" or p.parent.parent.name not in LEGACY_CAGES \
            or not new.is_file():
        return None
    return str(new), dict(LEGACY_VARIANTS[p.stem])


def scenario_file(path):
    """The file that really holds a scenario: the path itself, or the layout file an old variant path maps to."""
    old = legacy_scenario(path)
    return Path(old[0]) if old else Path(path)


def read_yaml(path):
    """Scenario file -> {field: value}, checked against the registry. An old per-variant path still loads (legacy_scenario)."""
    path = Path(path)
    extra = {}
    if (old := legacy_scenario(path)) is not None:
        new, extra = old
        flag = "".join(f" with {k}: {str(v).lower()}" for k, v in extra.items())
        print(f"note: {path} is now {new}{flag}", file=sys.stderr)
        path = Path(new)
    if not path.is_file():
        raise ConfigError(f"scenario file not found: {path}")
    data = {**(yaml.safe_load(path.read_text()) or {}), **extra}
    if not isinstance(data, dict):
        raise ConfigError(f"{path}: expected a mapping of field: value")
    unknown = sorted(set(data) - set(BY_NAME))
    if unknown:
        raise ConfigError(f"{path}: unknown field(s) {_unknown(unknown)} (see scenarios/master.yaml)")
    return {k: _convert(BY_NAME[k], v, str(path)) for k, v in data.items()}


def parser():
    p = argparse.ArgumentParser(
        prog="simulate.py", usage=helpscreen.USAGE, add_help=False,   # -h / --help: config/help.py
        description="Master script. Every field can come from a scenario YAML (--scenario) or a flag of the "
                    "same name; a flag wins over the file, the file wins over the default. "
                    "All fields with explanations: scenarios/master.yaml.",
        argument_default=argparse.SUPPRESS, allow_abbrev=False)
    p.add_argument("--scenario", metavar="YAML", help="scenario file, e.g. scenarios/box/3x3.yaml")
    p.add_argument("--print_config", action="store_true", help="print the merged config as YAML and exit")
    groups = {g: p.add_argument_group(g, desc) for g, desc in GROUPS.items()}
    for f in FIELDS:
        h = f"{f.help} (default: {f.default})".replace("%", "%%")
        kw = dict(help=h, metavar=f.elem_type.__name__.upper())
        if f.kind == "bool":
            kw.update(nargs="?", const="true", metavar="BOOL")     # --gui  or  --gui false
        elif f.name == "fail_modules":
            kw.update(nargs="+", metavar="ID")
        elif f.kind == "list" and f.name not in SELECTIONS:
            kw.update(nargs="+")
        elif f.choices:
            kw.update(metavar="{" + ",".join(f.choices) + "}")
        if f.name == "plume":
            kw.update(nargs="?", const="air")
        groups[f.group].add_argument(f"--{f.name}", **kw)
    return p


def load(argv=None):
    """Merged, validated config as a namespace with one attribute per field."""
    argv = list(sys.argv[1:] if argv is None else argv)
    if helpscreen.show(argv):
        sys.exit(0)
    removed = [w[2:].split("=")[0] for w in argv if w.startswith("--") and w[2:].split("=")[0] in RENAMED
               and w[2:].split("=")[0] not in BY_NAME]
    if removed:
        sys.exit(f"config error: unknown flag(s) {_unknown(removed)}")
    args = vars(parser().parse_args(_join_selections(argv)))
    values = {f.name: f.default for f in FIELDS}
    try:
        source = {k: "default" for k in values}
        scenario = args.pop("scenario", None)
        if scenario:
            from_file = read_yaml(scenario)
            values.update(from_file)
            source.update({k: "scenario" for k in from_file})
        printing = args.pop("print_config", False)
        for k, v in args.items():
            values[k] = _convert(BY_NAME[k], v, "command line")
            source[k] = "cli"
        cfg = SimpleNamespace(**values, scenario=scenario)
        cfg._source = source
        resolve(cfg)
        validate(cfg)
    except ConfigError as e:
        sys.exit(f"config error: {e}")
    if printing:
        print(dump(cfg))
        sys.exit(0)
    return cfg


WORLD_GROUPS = ("run", "world", "physics", "realism", "plume", "logging")   # one value for the whole simulation


def derive(cfg, path):
    """Config of an included scenario: defaults < its file < the including file's own fields and the
    flags (`include` itself aside). Fields of WORLD_GROUPS always come from the including config."""
    values = {f.name: f.default for f in FIELDS}
    try:
        values.update(read_yaml(path))
        for f in FIELDS:
            if f.group in WORLD_GROUPS or cfg._source.get(f.name, "default") != "default":
                values[f.name] = getattr(cfg, f.name)
        values["include"] = []
        out = SimpleNamespace(**values, scenario=str(path))
        resolve(out)
        validate(out)
    except ConfigError as e:
        sys.exit(f"config error: {path}: {e}")
    out._source = {f.name: "derived" for f in FIELDS}
    return out


def _join_selections(argv):
    """Join list words and -exclusions before argparse treats them as flags."""
    out, i = [], 0
    while i < len(argv):
        flag = argv[i]
        if flag.removeprefix("--") not in SELECTIONS or not flag.startswith("--"):
            out.append(flag)
            i += 1
            continue
        j = i + 1
        while j < len(argv) and not argv[j].startswith("--") and argv[j] != "-h":
            j += 1
        out.append(flag + "=" + ",".join(argv[i + 1:j]) if j > i + 1 else flag)
        i = j
    return out


QUIET_TASKS = ("benchmark", "scalability", "physics_benchmark")    # recording would distort their timings


def _selection(field, value):
    """Resolve all/none, inclusion lists and exclusion lists in registry order."""
    choices = SELECTIONS[field]
    words = tuple(x.lower() for x in value)
    if words == ("all",):
        return choices
    if words == ("none",):
        return ()
    if not words or "all" in words or "none" in words:
        raise ConfigError(f"{field}: use all, none, a list of names or a list of -exclusions")
    excluding = words[0].startswith("-")
    if any(x.startswith("-") != excluding for x in words):
        raise ConfigError(f"{field}: use either names or -exclusions")
    names = {x[1:] if excluding else x for x in words}
    if bad := names.difference(choices):
        item = "layer" if field == "layers" else "effect"
        raise ConfigError(f"{field}: unknown {item}(s) {', '.join(sorted(bad))}; choose from {', '.join(choices)}")
    if field == "layers":
        if excluding and "core" in names:
            raise ConfigError("layers: core is always recorded when anything is (use layers: none to record nothing)")
        return tuple(x for x in choices if x == "core" or (x in names) != excluding)
    return tuple(x for x in choices if (x in names) != excluding)


def effects(cfg, field):
    """Enabled effect names for a model, independent of whether its axis is active."""
    return frozenset(_selection(field, cfg_value(cfg, field)))


def cfg_value(cfg, field):
    value = getattr(cfg, field)
    return tuple(value.replace(",", " ").split() if isinstance(value, str) else value)


def recorded_layers(cfg):
    """Replay layers in frame order. Timing tasks default to no recording."""
    layers = _selection("layers", cfg_value(cfg, "layers"))
    if getattr(cfg, "_source", {}).get("layers", "default") == "default" and cfg.task in QUIET_TASKS:
        return ()
    return layers


def needs_substeps(cfg):
    return (cfg.aero == "analytic" or cfg.structure == "compliant" or cfg.actuators == "crazyflie"
            or cfg.sensing == "onboard" or cfg.wind != "off")


def dump(cfg):
    """Config as flat YAML, in registry order."""
    return yaml.safe_dump({f.name: getattr(cfg, f.name) for f in FIELDS}, sort_keys=False)


def _positive(text):
    try:
        return float(text) > 0
    except ValueError:
        return False


def resolve(c):
    """Fill fields whose null default depends on other fields (before validate)."""
    for name, choices in MODEL_DEFAULTS.items():
        if getattr(c, name) == "auto":
            setattr(c, name, choices[c.realism == "full"])
            if name == "wind" and c.aero == "none":
                c.wind = "off"                      # thrust only: no air model for the wind to act through
    # Each automatic setting follows the model it compensates for, not the preset label, so any mix of the axes
    # gets a matching controller; the two presets resolve exactly as before (docs/dev/realism/realism_control.md).
    lag = c.actuators == "crazyflie"                # first-order rotor lag, unit spread, imbalance
    if c.freq is None:
        c.freq = 480 if needs_substeps(c) else 240  # near the firmware's 500 Hz loop on the 48/240 Hz clocks
    if c.motor_lag_comp is None:
        c.motor_lag_comp = c.motor_tau_rise if lag else 0.0
    if c.att_ki_ratio is None:
        c.att_ki_ratio = 0.1 if lag else 0.0      # constant torque biases of spread units
    if c.pos_froude is None:
        c.pos_froude = lag                         # big modules' slow rotors: keep the CF2X bandwidth ratio
    if c.hover_t is None:
        c.hover_t = 3.0 if c.aero == "analytic" else 1.0   # jet and wake loads arrive with the snap
    if c.assembly_rate is None:
        c.assembly_rate = "mean" if c.structure == "compliant" else "first"   # average out the bushing modes
    if c.hover_controller is None:
        c.hover_controller = "geometric" if lag or c.sensing == "onboard" else "stock"
    if c.plume == "auto":
        has_air_field = c.aero in ("analytic", "navier_stokes") or c.wind != "off"
        c.plume = "off" if not c.gui else "air" if has_air_field else "forces"


def validate(c):
    """Cross-field checks. Per-layout checks (fail_modules bounds) happen once the layout is built."""
    def need(ok, msg):
        if not ok:
            raise ConfigError(msg)
    if c.task == "dock":
        need(c.cage != "none", f"task: dock needs a cage ({', '.join(CAGE_LAYOUTS)})")
        need(c.layout in CAGE_LAYOUTS[c.cage],
             f"layout {c.layout} does not fit cage {c.cage}: "
             + "; ".join(f"{k} takes {' or '.join(v)}" for k, v in CAGE_LAYOUTS.items()))
    need(c.plume == "off" or c.gui, "plume draws in the viewer: set gui: true")
    need(c.plume not in ("dw", "gnd", "drag", "all") or c.aero in ("upstream", "regularised"),
         "fitted plume isolines require aero: upstream or regularised; use plume: air for sampled flow")
    need(c.aero != "none" or c.wind == "off",
         "wind needs an air model: aero none is thrust only; set wind: off or pick another aero")
    need(c.structure != "elastic" or c.tilt == "none",
         "elastic cages require tilt: none; instantaneous attitude changes at docking are not physical")
    need(c.ns_farfield_ratio in (1,2,4,8), "ns_farfield_ratio must be 1, 2, 4 or 8")
    need(c.ns_regrid_block>=1,"ns_regrid_block must be positive")
    need(math.isfinite(c.physics_benchmark_warmup) and c.physics_benchmark_warmup>=0 and
         math.isfinite(c.physics_benchmark_duration) and c.physics_benchmark_duration>0,
         "physics benchmark warmup must be nonnegative and duration positive")
    if c.task=='physics_benchmark':
        need(c.sim!='both' and not c.gui and not c.include,
             "physics_benchmark needs one headless backend and a single assembly")
    need(math.isfinite(c.ns_regrid_ratio) and c.ns_regrid_ratio>1 and math.isfinite(c.ns_regrid_interval) and c.ns_regrid_interval>=0,
         "ns_regrid_ratio must exceed 1 and ns_regrid_interval must be finite and nonnegative")
    need(all(math.isfinite(x) and x > 0 for x in
             (c.elastic_young, c.elastic_strain_limit, c.elastic_contact_stiffness, c.elastic_dock_stiffness,
              c.elastic_dock_angular_stiffness,
              c.air_density, c.air_viscosity, c.ns_spacing,
              c.ns_wake_length, c.ns_padding, c.ns_cfl, c.ns_boundary_speed)),
         "elastic, contact and CFD material/length/budget values must be finite and positive")
    need(-1 < c.elastic_poisson < 0.5 and 0 <= c.elastic_damping < 1,
         "elastic_poisson must be in (-1, 0.5), elastic_damping in [0, 1)")
    need(c.elastic_modes >= 1 and c.ns_max_cells >= 64 and c.ns_max_substeps >= 1 and c.ns_threads >= 1 and c.ns_fft_threads>=1,
         "elastic_modes, ns_max_cells and ns_max_substeps must be positive (at least 64 cells)")
    need(all(x >= 0 for x in c.elastic_mounts) and len(set(c.elastic_mounts)) == len(c.elastic_mounts),
         "elastic_mounts must be distinct nonnegative vertex indices")
    need(all(math.isfinite(x) and x >= 0 for x in
             (c.elastic_contact_damping, c.elastic_contact_friction, c.drag_rod_cd, c.drag_frame_cd)),
         "contact damping/friction and aerodynamic drag coefficients must be finite and nonnegative")
    need(len(c.wind_mean) == 3 and all(math.isfinite(x) for x in c.wind_mean),
         "wind_mean must have three finite world velocity components")
    # upstream f83fbdd: headless frames go through Image.fromarray on an int64 array, which current Pillow rejects
    need(not (c.record and c.sim == "pybullet" and not c.gui),
         "record on pybullet needs gui: true (PyBullet then writes an mp4; its headless PNG path crashes upstream)")
    need(len(c.box_size) == 3 and min(c.box_size) > 0, "box_size needs 3 positive values (x, y, z)")
    need(len(c.hover_target) == 3, "hover_target needs 3 values (x, y, z)")
    need(len(c.rows) >= 1 and min(c.rows) >= 1, "rows needs positive counts")
    need(c.size >= 1, "size must be 1 or more")
    need(c.tilt == "none" or c.cage == "dodeca", "tilt: alternate needs dodeca cages (cage symmetries)")
    need(c.fractal >= 1, "fractal is a number of levels, 1 or more (1 = the shape itself)")
    need(c.cage != "tiling" or c.fractal == 1, "fractal does not apply to tilings (they are not lattices)")
    need(c.drone_scale == "fit" or _positive(c.drone_scale), f"drone_scale is a number > 0 or fit, got {c.drone_scale!r}")
    need(c.task != "hover" or c.drone_scale == "1", "task: hover flies the stock PID, tuned for the CF2X: drone_scale 1")
    need(c.tile_edge > 0 and c.rod_density > 0 and c.include_gap >= 0, "tile_edge, rod_density > 0, include_gap >= 0")
    need(c.cage_color is None or (len(c.cage_color) == 4 and all(0 <= x <= 1 for x in c.cage_color)),
         "cage_color is r,g,b,a in 0..1, or null")
    for f in c.include:
        need(Path(f).is_file() or legacy_scenario(f), f"include: scenario file not found: {f}")
    need(c.live_plot_rate > 0, "live_plot_rate must be > 0")
    need(bool(c.benchmark_variants) and 'centralised-regular' in c.benchmark_variants,
         "benchmark_variants needs the centralised-regular reference")
    need(bool(c.scale_variants) and all(v in c.scale_variants for v in
         ('centralised-regular', 'centralised-optimised', 'centralised-threads')),
         "scale_variants needs the three centralised reference configurations")
    need(bool(c.benchmark_micro_counts) and min(c.benchmark_micro_counts) >= 1 and
         c.benchmark_selection_count in c.benchmark_micro_counts, "benchmark_selection_count must occur in positive benchmark_micro_counts")
    need(bool(c.scale_kernel_counts) and min(c.scale_kernel_counts) >= 1, "scale_kernel_counts must be positive")
    need(c.scale_profile_count >= 1 and int(c.scale_profile_count ** .5) ** 2 == c.scale_profile_count,
         "scale_profile_count must be a positive square count")
    need(min(c.scale_profile_ticks, c.scale_native_rate) >= 1 and c.profile_sample_ms > 0, "profiling ticks/rates/interval must be positive")
    need(min(c.scale_slot_tol_m,c.scale_tracking_tol_m,c.scale_final_tol_m,c.scale_min_z_m) > 0,
         "scalability validity thresholds must be positive")
    need(c.physics_workers >= 1 and c.scale_ticks >= 1 and c.scale_warmup_ticks >= 1, "worker/tick counts must be positive")
    need(c.scale_accuracy_s > 0 and c.scale_height > 0 and c.scale_step_m > 0, "scale times and distances must be positive")
    need(bool(c.scale_counts) and all(n >= 1 and int(n ** .5) ** 2 == n for n in c.scale_counts), "scale_counts must be positive square counts")
    need(c.controller_workers >= 1 and c.benchmark_repeats >= 1 and c.benchmark_ticks >= 1,
         "controller_workers, benchmark_repeats and benchmark_ticks must be >= 1")
    need(c.coordination_kp >= 0 and c.coordination_kd >= 0, "coordination gains must be >= 0")
    need(c.controller == "centralised" or c.tilt == "none", "module PID variants currently need upright rotor axes (tilt: none)")
    need(all(x in ("pybullet", "mujoco") for x in c.benchmark_backends) and bool(c.benchmark_backends),
         "benchmark_backends needs pybullet and/or mujoco")
    need(all(x in ("serial", "threads", "mpi") for x in c.benchmark_executors), "unknown benchmark executor")
    need(c.freq > 0 and c.hover_ctrl_freq > 0 and c.freq % c.hover_ctrl_freq == 0,
         "freq must be a positive multiple of hover_ctrl_freq")
    need(c.log_rate > 0 and c.freq % c.log_rate == 0, "freq must be a multiple of log_rate")
    need(not needs_substeps(c) or (c.physics_hz > 0 and c.physics_hz % c.freq == 0),
         "active models need physics_hz to be a positive multiple of freq")
    need(0 <= c.outage <= 1, "outage is a fraction of thrust, 0 to 1")
    need(c.dw_dz_ramp >= 0 and (c.dw_min_width is None or c.dw_min_width >= 0), "dw_* values must be >= 0")
    need(all(x > 0 for x in (c.tetra_edge, c.triangle_edge, c.hex_edge, c.prism_height, c.dodeca_edge, c.cage_mass, c.cage_rod_radius, c.start_spacing, c.rise_t,
                             c.close_t, c.snap_gap, c.lap_t, c.climb_rate, c.land_speed, c.land_speed_low,
                             c.pos_wn, c.module_wn, c.att_wn_rp, c.att_wn_yaw, c.plume_rate)),
         "geometry, times, speeds, rates and gains must be > 0")
    need(list(c.plume_levels) == sorted(c.plume_levels) and min(c.plume_levels) > 0,
         "plume_levels must be positive and ascending")
    need(c.smoke_rate > 0 and c.smoke_life > 0 and c.smoke_max > 0 and c.arrow_length > 0
         and c.aero_arrow_length > 0 and c.replay_video_speed > 0, "smoke_*, *arrow_length and replay_video_speed must be > 0")
    need(not recorded_layers(c) or (c.replay_rate > 0 and c.freq % c.replay_rate == 0), "replay_rate must divide freq")
    if c.task == "replay":
        need(1 <= len(c.replay_dir) <= 2, "task: replay needs one or two replay_dir folders (a run with layers writes them)")
