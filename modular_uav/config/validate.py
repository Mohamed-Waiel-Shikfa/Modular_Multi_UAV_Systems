"""Checks across the fields of a resolved config, one function per topic. All raise ConfigError.

Types and choices are checked when a value is read (loader.convert). Checks that need the layout, such as the
bounds of fail_modules, happen once it is built (dock/layouts.py).
"""
import math
from pathlib import Path

from modular_uav import sims
from modular_uav.config import vary
from modular_uav.config.fields import CAGE_LAYOUTS, ConfigError
from modular_uav.config.resolve import needs_substeps, recorded_layers


def validate(c):
    for check in (_task, _drone, _layout, _models, _cages, _flow, _clocks, _mission, _control, _viewer, _recording):
        check(c)


def need(ok, message):
    if not ok:
        raise ConfigError(message)


def _above(c, limit, names, inclusive=False):
    """Every named field is finite and above (or, inclusive, at least) limit."""
    for name in names.split():
        v = getattr(c, name)
        ok = v >= limit if inclusive else v > limit
        need(math.isfinite(v) and ok, f"{name} must be {'at least' if inclusive else 'greater than'} {limit}, got {v}")


def _task(c):
    need(c.engines and c.seeds and len(set(c.seeds)) == len(c.seeds), "engines and seeds need at least one entry each, all different")
    if c.task == "batch":
        need(c.batch_flights > 0 and not c.include, "task: batch flies one structure, at least once: batch_flights > 0, no include")
        need(c.batch_record == 0 or 4 <= c.batch_record <= 1024, "batch_record is a number of flights from 4 to 1024, or 0 for none")
        need(c.aero != "navier_stokes" and (c.wind == "off" or c.aero == "analytic"),
             "task: batch flies with aero: analytic, regularised, upstream or none, and wind only with analytic")
        vary.check(c)
    if c.task in ("dock", "ros2", "batch"):
        need(c.cage != "none", f"task: {c.task} needs a cage ({', '.join(CAGE_LAYOUTS)})")
        need(c.layout in CAGE_LAYOUTS[c.cage],
             f"layout {c.layout} does not fit cage {c.cage}: "
             + "; ".join(f"{k} takes {' or '.join(v)}" for k, v in CAGE_LAYOUTS.items()))
    if c.task == "hover":
        need(c.drone_scale == "1", "task: hover is tuned for a Crazyflie: drone_scale 1")
    if c.task == "ros2":
        need(isinstance(c.sim, str) and not (c.include or c.failure or c.circle or c.waypoints),
             "task: ros2 flies one structure on one engine, and the mission comes from outside: no second engine, include, "
             "failure, circle or waypoints")
        need(c.ros2_rate > 0 and c.freq % c.ros2_rate == 0, "freq must be a multiple of ros2_rate")
    if c.task == "replay":
        need(1 <= len(c.replay_dir) <= 2,
             "task: replay needs one or two replay_dir folders (a run with layers writes them)")
    if c.task == "physics_benchmark":
        need(isinstance(c.sim, str) and not c.gui and not c.include,
             "physics_benchmark needs one headless backend and a single assembly")
    _above(c, 0, "physics_benchmark_duration ros2_timeout flights_horizon")
    _above(c, 1, "flights_stride", inclusive=True)
    _above(c, 0, "physics_benchmark_warmup", inclusive=True)
    for f in c.include:
        need(Path(f).is_file(), f"include: scenario file not found: {f}")
    need(len(c.hover_target) == 3, "hover_target needs 3 values (x, y, z)")


def _drone(c):
    from modular_uav.config.describe import check
    check(vars(c))                                            # again: a scenario and a flag may change what the drone file says


def _layout(c):
    need(len(c.box_size) == 3 and min(c.box_size) > 0, "box_size needs 3 positive values (x, y, z)")
    need(len(c.rows) >= 1 and min(c.rows) >= 1, "rows needs positive counts")
    _above(c, 1, "size fractal", inclusive=True)
    _above(c, 0, "tetra_edge triangle_edge hex_edge prism_height dodeca_edge tile_edge cage_density cage_rod_radius "
                 "strut_radius strut_density strut_plate_radius start_spacing" + (" cage_mass" if c.cage_mass is not None else "") + (" rod_wall" if c.rod_wall is not None else ""))
    _above(c, 0, "include_gap", inclusive=True)
    need(c.tilt == "none" or c.cage == "dodeca", "tilt: alternate needs dodeca cages (cage symmetries)")
    need(c.cage != "tiling" or c.fractal == 1, "fractal does not apply to tilings (they are not lattices)")
    need(c.drone_scale == "fit" or _positive_number(c.drone_scale),
         f"drone_scale is a number > 0 or fit, got {c.drone_scale!r}")
    need(c.cage_color is None or (len(c.cage_color) == 4 and all(0 <= x <= 1 for x in c.cage_color)),
         "cage_color is r,g,b,a in 0..1, or null")


def _positive_number(text):
    try:
        return float(text) > 0
    except ValueError:
        return False


def _models(c):
    need(c.aero != "none" or c.wind == "off",
         "wind needs an air model: aero none is thrust only; set wind: off or pick another aero")
    need(c.structure != "elastic" or c.tilt == "none",
         "elastic cages need tilt: none, because tilted modules turn at the snap; use structure: compliant")
    need(len(c.wind_mean) == 3 and all(math.isfinite(x) for x in c.wind_mean),
         "wind_mean must have three finite world velocity components")
    _above(c, 0, "air_density air_viscosity")
    _above(c, 0, "drag_rod_cd drag_frame_cd dw_dz_ramp", inclusive=True)
    need(c.dw_min_width is None or c.dw_min_width >= 0, "dw_min_width must be at least 0, or null")


def _cages(c):
    _above(c, 0, "elastic_young elastic_strain_limit elastic_contact_stiffness elastic_dock_stiffness "
                 "elastic_dock_angular_stiffness elastic_shear strut_young strut_shear")
    _above(c, 0, "elastic_contact_damping elastic_contact_friction elastic_capture_t", inclusive=True)
    _above(c, 1, "elastic_modes", inclusive=True)
    need(0 <= c.elastic_damping < 1, "elastic_damping must be at least 0 and below 1")
    need(all(x >= 0 for x in c.strut_corners) and len(set(c.strut_corners)) == len(c.strut_corners),
         "strut_corners must be distinct nonnegative vertex indices")


def _flow(c):
    _above(c, 0, "ns_spacing ns_wake_length ns_padding ns_cfl ns_boundary_speed")
    _above(c, 1, "ns_max_substeps ns_threads ns_fft_threads ns_regrid_block", inclusive=True)
    _above(c, 64, "ns_max_cells", inclusive=True)
    _above(c, 1, "ns_regrid_ratio")
    _above(c, 0, "ns_regrid_interval", inclusive=True)
    need(c.ns_farfield_ratio in (1, 2, 4, 8), "ns_farfield_ratio must be 1, 2, 4 or 8")
    need(c.ns_backend != "cuda" or c.ns_farfield_backend == "same", "ns_backend: cuda computes both grids on the card, so "
         "ns_farfield_backend must be same")


def _clocks(c):
    need(c.freq > 0 and c.hover_ctrl_freq > 0 and c.freq % c.hover_ctrl_freq == 0,
         "freq must be a positive multiple of hover_ctrl_freq")
    need(c.log_rate > 0 and c.freq % c.log_rate == 0, "freq must be a multiple of log_rate")
    need(not needs_substeps(c) or (c.physics_hz > 0 and c.physics_hz % c.freq == 0),
         "active models need physics_hz to be a positive multiple of freq")


def _mission(c):
    _above(c, 0, "rise_t close_t snap_gap lap_t climb_rate land_speed land_speed_low path_speed")
    _above(c, 0, "path_pause", inclusive=True)
    need(0 <= c.outage <= 1, "outage is a fraction of thrust, 0 to 1")


def _control(c):
    _above(c, 0, "pos_wn module_wn att_wn_rp att_wn_yaw local_att_wn")
    _above(c, 0, "coordination_kp coordination_kd yaw_rolloff_hz module_rolloff_hz", inclusive=True)
    need(c.controller == "centralised" or c.tilt == "none",
         "module PID variants currently need upright rotor axes (tilt: none)")


def _viewer(c):
    need(c.plume == "off" or c.gui, "plume draws in the viewer: set gui: true")
    need(c.plume not in ("dw", "gnd", "drag", "all") or c.aero in ("upstream", "regularised"),
         "fitted plume isolines require aero: upstream or regularised; use plume: air for sampled flow")
    need(list(c.plume_levels) == sorted(c.plume_levels) and min(c.plume_levels) > 0,
         "plume_levels must be positive and ascending")
    _above(c, 0, "live_plot_rate plume_rate smoke_rate smoke_life smoke_max arrow_length aero_arrow_length")


def _recording(c):
    need(not (c.record and "pybullet" in sims.named(c) and not c.gui),
         "record on pybullet needs gui: true (it films its own window; the replay viewer renders video without one)")
    need("isaac" not in sims.named(c) or not (c.gui or c.record), "isaac runs without a window: watch its replay instead of gui or record")
    need(not (c.cluster and (c.gui or c.live_plot or c.plot)), "cluster: true has no screen: leave gui, live_plot and plot off")
    need(not c.cluster or c.output_folder is None or Path(c.output_folder).parts[:1] == ("results",),
         "cluster: true copies back results/ only: output_folder must be inside it")
    need(not recorded_layers(c) or (c.replay_rate > 0 and c.freq % c.replay_rate == 0), "replay_rate must divide freq")
    _above(c, 0, "replay_video_speed")
