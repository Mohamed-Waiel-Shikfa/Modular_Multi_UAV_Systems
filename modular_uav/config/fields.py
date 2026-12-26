"""Every run parameter, in one registry.

Each Field is one key of a scenario YAML file and the CLI flag of the same name
(`meet_z: 1.2` in YAML is `--meet_z 1.2` on the command line). The help screens, the Fly page,
scenarios/**/master.yaml and the Settings page are all built from this list (python -m modular_uav.config.master
writes the last two), and a test checks that they agree. To add a parameter: add a Field here, use cfg.<name> in
the code, regenerate master.yaml.

The numbers of the drone itself are not here but in its file, drones/crazyflie.yaml, with their units and sources: this
list explains them (of_drone). `drone` picks another file.

Units: m, s, rad unless the name says otherwise (_deg, _cm, _hz). World frame: z up.
"""
from dataclasses import dataclass, field

from modular_uav.config import drones
from modular_uav.config.rules import (
    ABLATION,
    ANALYTIC,
    ASSEMBLY,
    BATCH,
    BENCHMARK,
    BREAKABLE,
    COMPLIANT,
    CRAZYFLIE,
    DOCK,
    DRONE,
    ELASTIC,
    ENSEMBLE,
    FITTED,
    FLIGHTS,
    GATE,
    HOVER,
    JUDGED,
    LIGHTHOUSE,
    MOCAP,
    NS,
    ONBOARD,
    RECORDS,
    REGULARISED,
    REPLAY,
    ROS2,
    SCORECARD,
    TESTBENCH,
    UWB,
    WELDS,
    WIND,
    aero,
    all_,
    any_,
    eq,
    is_set,
    isin,
    motor,
    neq,
    on,
    sensor,
)
from modular_uav.config.rules import fields as rule_fields
from modular_uav.models import materials


class ConfigError(ValueError):
    """A setting that cannot be used, with the reason."""


LEVELS = ("essential", "advanced", "expert")


@dataclass(frozen=True)
class Field:
    name: str
    default: object
    help: str                    # for a reader who is not an expert: what it does, when to change it
    group: str                   # the chapter it is listed under, and nothing else: no code may depend on it
    choices: tuple = ()
    type: type = None            # element type; inferred from the default when None
    nullable: bool = False       # null / none allowed (meaning given in help)
    cages: tuple = ()            # cages this field matters for (scenarios/<cage>/master.yaml); () = all
    is_list: bool = False        # a list even when the default is null
    extra: dict = field(default_factory=dict)
    level: str = "advanced"      # essential: enough to set up an experiment; expert: model constants and numerics
    unit: str = None             # of a number, or of each number of a list
    source: str = ""             # where the value comes from, how it was derived; shown on the Settings page and by --help NAME
    when: dict = None            # the choices under which it has an effect (rules.py); None = always
    per_mission: bool = False    # in a world (include), every scenario keeps its own value
    drone: str = ""              # a property of the drone. "needed": it follows the drone's size, so describe.py computes or estimates it
    #                              when the drone file leaves it out. "optional": the Crazyflie's does
    grows: tuple = ()            # of what surrounds the drone: the powers of the drone's weight and length, as shares of the Crazyflie's,
    #                              that the default is multiplied by when nobody sets it (describe.around). A single entry takes its place
    #                              around a drone whose cage is not printed any more (describe.PRINTED)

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


_CRAZYFLIE = drones.read(drones.DEFAULT)


def of_drone(name, help, group, optional=False, **more):
    """A property of the drone. Its default, unit and source stand in the file of the default drone. optional: it does
    not depend on the drone's size, so another drone that leaves it out gets the Crazyflie's."""
    return Field(name, _CRAZYFLIE[name]["value"], help, group, unit=_CRAZYFLIE[name]["unit"],
                 source=_CRAZYFLIE[name]["source"], drone="optional" if optional else "needed", **more)


EFFECTS = {
    "actuator_effects": ("motor_lag", "thrust_noise", "pwm", "battery", "unit_spread", "imbalance", "rotor_inertia"),
    "aero_effects": ("inflow", "vrs", "rotor_drag", "ground", "jets", "jet_delay", "turbulence", "body_drag"),
    "sensor_effects": ("imu_noise", "imu_bias", "imu_scale", "imu_quantisation", "imu_vibration", "imu_filters",
                       "pos_noise", "pos_bias", "pos_latency", "pos_dropouts"),
}

# Each pair gives the automatic choice for the ideal and full presets.
MODEL_DEFAULTS = {
    "aero": ("regularised", "analytic"),
    "structure": ("rigid", "elastic"),
    "actuators": ("ideal", "crazyflie"),
    "sensing": ("truth", "onboard"),
    "wind": ("off", "ou"),
}

# Groups by what the reader is trying to do: name -> (title, one sentence about it), in reading order.
GROUPS = {
    "run": ("Run, clocks and output folder", "What to run, on which physics engine, how fast the clocks tick and where results go."),
    "drone": ("The drone", "Which drone every module carries: its size, weight and propellers. One file holds these "
              "numbers and those of its motors, battery, air and sensors (docs/drones.md)."),
    "assembly": ("Cages, layout and size", "The cage around each drone and the shape the modules dock into."),
    "mission": ("Take-off, docking, landing", "What the modules do from take-off to landing, with a failure, a circle or a path if you ask for one."),
    "controller": ("Controller and its gains", "How each module and the docked assembly are steered."),
    "checks": ("Pass or fail limits", "How close a flight must stay to its targets. A run exits 0 only if every check passes."),
    "realism": ("Preset and model choices", "How realistic the physics is: one preset, and the five model choices it makes."),
    "air": ("Thrust, jets, ground, drag", "How air acts on the rotors and the cages, and how modules disturb each other."),
    "wind": ("Wind", "Air that moves by itself, indoors or outdoors."),
    "motors": ("Motors and battery", "How a real motor, its driver and the battery differ from a perfect rotor."),
    "sensors": ("Sensors and position estimate", "What each module measures, and how it works out where it is."),
    "joints": ("Materials, joints, bending cages", "What the cages are made of, and how docked modules are held together, touch and bend."),
    "flow": ("Navier–Stokes flow solver", "Air computed on a 3-D grid, for aero: navier_stokes. Detailed and slow."),
    "recording": ("What a run saves", "The replay for the browser and the flight log."),
    "viewer": ("Live window and plots", "What you see while a run flies on this computer."),
    "replay": ("Replay viewer and videos", "task: replay, the pages in the browser and rendered videos."),
    "experiments": ("Test bench, gate, ablation", "Studies made of many flights: does everything still fly, is it realistic, what matters."),
    "benchmark": ("Timing benchmark", "task: physics_benchmark, how fast the simulator computes."),
    "ros2": ("Flying over ROS 2", "task: ros2, where programs outside the simulator fly the modules (docs/ros2.md)."),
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
SIZED = ("square", "triangle", "rhombus", "hexagon", "pyramid", "rings")          # layouts that read `size`
SELECT = "Use all, none, a list of names, or a list of -name to leave some out. "

FIELDS = [
    # ================================================================ run
    Field("task", "dock", "What to run. dock: take off, dock, fly the mission. hover: one module holds a position. "
          "batch: one scenario with many seeds. drone: test a drone file. replay: the viewer. testbench, gate, scorecard, ablation, "
          "real_flights: studies of many flights. results: saved runs. ros2: other programs fly. physics_benchmark: speed.", "run",
          ("dock", "hover", "ros2", "physics_benchmark", "testbench", "scorecard", "ablation", "gate", "real_flights", "batch",
           "drone", "replay", "results"),
          level="essential",
          source="dock docks into `layout`. ros2: docs/ros2.md. physics_benchmark times sustained control and physics "
          "of a docked assembly, with deadline checks. testbench, scorecard, ablation and gate are the realism evidence "
          "(scenarios/realism/, docs/dev/realism/evidence.md). real_flights replays recorded rotor speeds of a real drone "
          "(docs/dev/realism/real-flights.md). drone lists every number of `drone` with its source, then flies it (docs/drones.md). "
          "results also says whether each run still holds "
          "(docs/results.md). replay serves the 3-D viewer for the runs in replay_dir, or renders them to "
          "replay_video; every dock and hover run records a replay (see layers)."),
    Field("sim", ["mujoco"], "Physics engine. MuJoCo is the main one; PyBullet and Isaac Sim check it. Name several, and each "
          "one flies the whole mission; a plot then shows how far the flights drift apart.", "run", type=str,
          choices=("mujoco", "pybullet", "isaac"), level="essential",
          source="Isaac Sim usually runs on the cluster. With several engines the plot is diff_<name>.png in output_folder."),
    Field("seed", 0, "Number that picks the random noise, wind and differences between modules. The same number repeats "
          "the same flight; change it to see another draw. null: pick one and print it.", "run",
          type=int, nullable=True, level="essential",
          source="Seeds every random stream of the realism layer: named, independent streams (utils/rng.py)."),
    Field("experiment", None, "Experiment to fly with the drone and the structure you chose, such as without-air, or the path of its file. "
          "It changes the mission or a part of the physics.", "run", type=str, nullable=True, level="essential",
          source="A name is a file in scenarios/experiments/ or in my_experiments/. Order: default, drone file, scenario file, experiment, "
          "flag. docs/scenarios.md lists them and says how to write one."),
    Field("include", [], "Scenario files to fly together in one simulation, side by side. Each keeps its own cages and "
          "mission. The other settings of this file and the flags apply to all of them.", "run", type=str,
          source="The fields that describe the whole simulation (run, models, viewer, recording) come from this file "
          "only: Field.per_mission says which are per scenario. Empty: just this scenario."),
    Field("include_gap", 0.5, "Free space between scenarios flown together with include. Larger values keep each "
          "assembly out of the others' air.", "run", unit="m", when=is_set("include"),
          source="Clear space between the footprints of the included scenarios (their staging points, circles and "
          "assemblies), which are laid out on a square-ish grid, so they share the space without touching or feeling "
          "each other's downwash."),
    Field("include_order", "together", "When the scenarios flown with include take off. together: all at once. in_turn: each one "
          "when the one before it has docked, hovered and flown its mission. The others wait in the air, and all land at the "
          "same time.", "run", choices=("together", "in_turn"), when=is_set("include"),
          source="The experiment decides the moments itself, as it does for every phase (dock/mission.py)."),
    Field("cluster", False, "Run on the Slurm cluster named in local.env, wait, and copy the results back into "
          "results/.", "run", source="docs/cluster.md"),
    Field("cluster_wait", True, "Wait for the cluster's job and copy its results back. false: only send it, and print the "
          "number to collect it with.", "run", when=any_(on("cluster"), is_set("cluster_collect")), source="docs/cluster.md"),
    Field("cluster_collect", None, "Number of a job that was sent to the cluster earlier: wait until it ends and copy its "
          "results back.", "run", type=int, nullable=True, source="docs/cluster.md"),
    Field("cluster_options", "", "More options of sbatch for this job, such as -t 04:00:00. They win over the options in "
          "local.env and over those of the task.", "run", when=on("cluster"), source="docs/cluster.md"),
    Field("output_folder", None, "Folder for logs, plots and recordings. null: one folder per question under results/, "
          "such as results/runs/box-3x3/mujoco-full-failure. Running the same question again replaces the old answer.",
          "run", type=str, nullable=True),
    Field("max_t", 900.0, "Longest simulated time of a run. A flight that has not landed by then is stopped.", "run",
          unit="s"),
    Field("print_every", 0.5, "Simulated time between two status lines in the terminal. 0 prints none.", "run", unit="s"),
    Field("freq", None, "How often the controller runs. null: 480 Hz with any realistic model, 240 Hz without. "
          "Change it to study slower or faster control.", "run", type=int, nullable=True, unit="Hz", level="expert",
          source="Control rate of the dock task. The null value is 480 when a substep model runs (any of aero: analytic, "
          "structure: compliant, actuators: crazyflie, sensing: onboard, wind on): the nearest multiple of the 48/240 Hz "
          "clocks to the Crazyflie firmware's 500 Hz attitude loop. Else 240, with one physics step per control step."),
    Field("physics_hz", 960, "How often the physics is computed with the realistic models. It must be a whole multiple "
          "of freq. Raise it to check that a result does not depend on the step size.", "run", unit="Hz",
          level="expert", when=any_(ANALYTIC, COMPLIANT, CRAZYFLIE, ONBOARD, WIND),
          source="Physics rate when using substep models. Motor lag, IMU sampling and the positioning clocks run on it."),
    Field("summary_json", None, "Extra file for the summary of a flight: checks, times, settings. null: the summary "
          "goes into the output folder when the run saves anything.", "run", type=str, nullable=True, level="expert",
          extra={"evidence": True}, when=isin("task", "dock", "hover"),
          source="Path of a JSON summary written at the end of task: dock and task: hover runs (checks, mission values, "
          "phases, wall time, seed, settings and diagnostics). null with nothing to save writes none."),
    Field("results_prune", "none", "Which saved runs task: results deletes. stale: runs that today's code and settings "
          "would not repeat, and runs of unknown origin. all: every run.", "run", ("none", "stale", "all"),
          when=eq("task", "results")),

    # ================================================================ drone
    # drones/*.yaml, read by config/drones.py. Each drone file also sets the numbers in the chapters air, motors and
    # sensors that are made with of_drone.
    Field("drone", "crazyflie", "Which drone every module carries: crazyflie (2.x, brushed motors), crazyflie_brushless, "
          "holybro_x500_v2 (50 cm across), one of seven more from 245 g to 13.5 kg (docs/drones.md), or your own drone file. It sets every "
          "number that describes the drone, and cage and latches follow its size.", "drone", level="essential",
          source="A name is a file in modular_uav/drones/ or in my_drones/; a path ending in .yaml works too. Order: default, "
          "drone file, scenario file, experiment, flag. What surrounds the drone (cage, struts, latches) keeps the proportions it has around "
          "the Crazyflie unless it is set. docs/drones.md explains how to describe your own drone."),
    of_drone("drone_mass", "Weight of the drone with its battery, without the cage. Add the weight of anything it "
             "carries.", "drone"),
    of_drone("drone_inertia", "How hard it is to turn the drone about its forward, left and upward axis. Weight far from "
             "the centre counts most.", "drone", level="expert"),
    of_drone("drone_arm", "Distance from the centre of the drone to a motor. The four motors form a square.", "drone",
             level="expert"),
    of_drone("prop_radius", "Radius of a propeller.", "drone", level="expert"),
    of_drone("rotor_kf", "Thrust of one propeller, divided by the square of its speed. Together with the weight it sets "
             "the hover speed.", "drone", level="expert"),
    of_drone("rotor_km", "Twist that one propeller puts on the drone, divided by the square of its speed. The drone "
             "turns about its upward axis with it.", "drone", level="expert"),
    of_drone("rotor_max_thrust", "Largest thrust that a controller may ask of one motor. A real motor can give less on a "
             "low battery.", "drone", level="expert"),
    of_drone("body_radius", "Radius of the cylinder that stands for the drone's body when things touch.", "drone",
             level="expert"),
    of_drone("body_height", "Height of the cylinder that stands for the drone's body when things touch.", "drone",
             level="expert"),

    # ================================================================ assembly
    Field("cage", "box", "Cage around each drone. box, tetra (tetrahedron), triangle, hex and dodeca (dodecahedron) "
          "use one shape. tiling mixes flat shapes. none is a bare drone, for task: hover only.", "assembly",
          ("box", "tetra", "triangle", "hex", "dodeca", "tiling", "none"), level="essential", per_mission=True,
          source="Cage around each CF2X (Crazyflie 2.x, X configuration). box: docked face to face, or half a face "
          "between offset rows. tetra: regular tetrahedron, docked vertex to vertex. triangle: triangular prism, see "
          "triangle_connect. hex: hexagonal prism, docked face to face. dodeca: regular dodecahedron, docked as in the "
          "Dodecacopter: two shared vertices, coplanar faces. tiling: a mix of polygon prisms, see `tiling`."),
    Field("tiling", "3.4.6.4", "Pattern of mixed cages, named by the shapes around each corner. For example "
          "4.8.8 is one square and two octagons. Every tile is one module.", "assembly", TILINGS, cages=("tiling",),
          level="essential", per_mission=True, when=eq("cage", "tiling"),
          source="An edge-to-edge tiling of regular polygons, named by the polygons round each vertex. 3.4.6.4 "
          "triangles + squares + hexagons, 3.6.3.6 triangles + hexagons, 3.3.3.4.4 and 3.3.4.3.4 triangles + squares, "
          "4.8.8 squares + octagons, 4.6.12 squares + hexagons + 12-gons, 3.12.12 triangles + 12-gons; 4.4.4.4, "
          "3.3.3.3.3.3, 6.6.6 one polygon. Every tile is an n-gon prism docked face to face."),
    Field("layout", "square", "Shape the modules dock into. `size` sets how big it is. Flat shapes: rows, square, "
          "triangle, rhombus, hexagon. pyramid stacks tetra or dodeca cages in layers. rings is for cage: tiling.",
          "assembly", ("rows", "square", "triangle", "rhombus", "hexagon", "pyramid", "rings"), level="essential",
          per_mission=True, when=ASSEMBLY,
          source="Flat: rows (the `rows` field), square (size x size), triangle (side size), rhombus (side size), "
          "hexagon (side size). 3-D (tetra, dodeca): pyramid (tetrahedral stack, size layers). Tilings: rings (the "
          "centre tile and `size` rings of docked neighbours)."),
    Field("size", 3, "Size of the layout: modules per side, pyramid layers or tiling rings. A square "
          "of size 3 has 9 modules. A run takes longer with more modules.", "assembly",
          level="essential", per_mission=True, when=all_(ASSEMBLY, isin("layout", *SIZED))),
    Field("rows", [2, 3, 2], "Modules in each row, for layout: rows. The first number is the top row (+y), and every row "
          "is centred.", "assembly", level="essential", per_mission=True, when=all_(ASSEMBLY, eq("layout", "rows")),
          source="Box: rows of equal parity line up (full faces), others sit half a cage off (half faces). Triangular "
          "lattices (hex, dodeca, triangle): rows always sit half a slot off; a row with the parity of the one above "
          "shifts half a slot to +x. Face-docked triangles: counts are triangles per row."),
    Field("fill", "solid", "Which modules of the shape to keep. solid keeps all, hollow only the outer ones, frame only "
          "the edges.", "assembly", ("solid", "hollow", "frame"), per_mission=True, when=ASSEMBLY,
          source="hollow: those on the convex hull's boundary, a flat shape's outline or a 3-D shape's surface. frame: "
          "those on the hull's edges, the outline or a 3-D shape's edge skeleton. hexagon 2 + frame = ring of 6. "
          "Tilings: hollow and frame both keep a docked outline (interior tiles dropped while the rest stays "
          "connected)."),
    Field("drone_scale", "1", "Size of the drones: 1 is the drone itself, 2 is twice as long and eight times as heavy. fit "
          "gives each cage the largest drone it can hold, which suits tilings.", "assembly", type=str,
          per_mission=True, when=ASSEMBLY,
          source="A Froude scale k of the drone: lengths x k, mass x k^3, thrust coefficient x k^4 (same "
          "thrust-to-weight). fit: each module type gets the largest drone that clears its cage by cage_clearance."),
    Field("fractal", 1, "Repeat the shape inside itself this many times. 1 is the plain shape. A triangle of size 2 "
          "becomes a Sierpinski triangle. The number of modules multiplies at every level.", "assembly",
          per_mission=True, when=all_(ASSEMBLY, neq("cage", "tiling")),
          source="Levels of self-similar repetition of the (filled) shape: each level puts a copy at every module, "
          "scaled up just enough not to overlap. triangle 2 -> Sierpinski triangle (3^L), pyramid 2 -> Sierpinski "
          "tetrahedron (4^L), square 3 + frame -> Sierpinski carpet (8^L)."),
    Field("triangle_connect", "edge", "How triangle cages dock. edge: all point the same way and share a vertical edge. "
          "face: neighbours are turned half a turn and share a whole face.", "assembly", ("edge", "face"),
          cages=("triangle",), per_mission=True, when=eq("cage", "triangle"),
          source="edge: one vertex on +y, neighbours one edge length apart. face: modules alternate pointing +y and -y "
          "(turned 180 deg about z), neighbours edge / sqrt(3) apart."),
    Field("tilt", "none", "Lean the rotors of dodeca modules. none keeps every rotor vertical. alternate leans "
          "neighbours in opposite directions, which lets the rotors push sideways too, though the controller does not "
          "use that yet. It needs controller: centralised.",
          "assembly", ("none", "alternate"), cages=("dodeca",), per_mission=True, when=eq("cage", "dodeca"),
          source="alternate: each module off the assembly's vertical axis turns onto a cage symmetry that tilts its "
          "rotor axis 41.8 deg onto a neighbouring cage vertex, picked so that the tangential tilt alternates in sign "
          "around the centre (the 6-DOF hexarotor of Garanger et al. 2026). Modules dock upright and are turned at the "
          "snap."),
    Field("box_size", [0.12, 0.12, 0.05], "Length, width and height of a box cage. The drone must still fit inside.",
          "assembly", cages=("box",), unit="m", per_mission=True, when=eq("cage", "box"),
          source="x, y, z size; x and y are also the slot pitch.", grows=(0, 1)),
    Field("tetra_edge", 0.31, "Edge length of a tetrahedron cage. The drone must still fit inside.", "assembly",
          cages=("tetra",), unit="m", per_mission=True, when=eq("cage", "tetra"),
          source="Also the neighbour distance in a pyramid.", grows=(0, 1)),
    Field("triangle_edge", 0.23, "Edge length of a triangle cage. The drone must still fit inside.", "assembly",
          cages=("triangle",), unit="m", per_mission=True, when=eq("cage", "triangle"), grows=(0, 1)),
    Field("hex_edge", 0.07, "Edge length of a hexagonal cage. The drone must still fit inside.", "assembly",
          cages=("hex",), unit="m", per_mission=True, when=eq("cage", "hex"),
          source="Neighbour distance = sqrt(3) x edge, flat to flat.", grows=(0, 1)),
    Field("dodeca_edge", 0.06, "Edge length of a dodecahedron cage. The drone must still fit inside.", "assembly",
          cages=("dodeca",), unit="m", per_mission=True, when=eq("cage", "dodeca"),
          source="Neighbour distance = sqrt(2) x golden ratio x edge.", grows=(0, 1)),
    Field("tile_edge", 0.23, "Edge length shared by all tiles of a tiling. The default is just large enough for a "
          "Crazyflie in a triangle.", "assembly", cages=("tiling",), unit="m", per_mission=True,
          when=eq("cage", "tiling"), source="Polygon edge shared by every tile; 0.23 fits a CF2X in a triangle.",
          grows=(0, 1)),
    Field("prism_height", 0.05, "Height of triangle, hexagonal and tiling cages.", "assembly", cages=("triangle", "hex"),
          unit="m", per_mission=True, when=isin("cage", "triangle", "hex", "tiling"),
          source="A tile that carries a drone larger than scale 1 is taller in proportion (models/module.py).", grows=(0, 1)),
    Field("cage_mass", None, "Mass of one cage, if you have weighed yours. null: from its rods and struts and "
          "their materials.", "assembly", type=float, nullable=True, unit="kg", per_mission=True,
          when=all_(neq("cage", "tiling"), neq("cage", "none")),
          source="Rods and struts keep their shares of it. Until 2026-12-23 every cage weighed 3 g."),
    Field("cage_rod_radius", 0.001, "Thickness of the cage's rods, as a radius. Thicker rods bend less and catch more air.",
          "assembly", unit="m", level="expert", per_mission=True, when=neq("cage", "none"),
          source="Assumed: solid rods 2 mm across, as in the author's printed cages. Used for the picture, contact and drag, and for bending "
          "with structure: elastic.", grows=(0, 1)),
    Field("rod_wall", None, "Thickness of the wall when the rods and struts are tubes. null: they are solid.", "assembly", type=float,
          nullable=True, unit="m", level="expert", per_mission=True, when=neq("cage", "none"),
          source="The author's printed cages for the Crazyflie are solid. Around a larger drone the rods are tubes with a wall of 1 mm, as carbon tubes "
          "of 6 to 30 mm usually have. Then a cage weighs a tenth to a third of its drone. Solid rods would weigh as much as the drone.",
          grows=(0.001,)),
    Field("strut_corners", [], "Corners of the cage that the drone's struts run to, by number. [] picks the lowest level "
          "with at least three corners.", "assembly", type=int, level="expert", per_mission=True, when=neq("cage", "none"),
          source="[] gives box 4, tetra 3, triangle 3, hex 6 and dodeca 3 struts, which stay below the rotors. Assumed: the "
          "author's printed cages have no mount."),
    Field("strut_radius", 0.001, "Thickness of the struts that hold a drone in its cage, as a radius. Thinner struts are "
          "lighter and let the drone swing in its cage.", "assembly", unit="m", per_mission=True, when=neq("cage", "none"),
          source="At k = 1, x k. Assumed: 2 mm carbon rod, a stock size. In the Dodecacopter, carbon tubes run from the "
          "corners of the cage to the motor at its centre (Epps 2022). Around a larger drone they bend by the same share of their length under "
          "its weight: the radius of a tube then grows with weight^(1/3) x length^(2/3), to 12 mm around an X500. On struts of 5.5 mm, in proportion to its "
          "length alone, an X500 rocked in its tetra cage, and the attitude control fed that until the cage bent too far.", grows=(1 / 3, 2 / 3)),
    Field("strut_plate_radius", 0.015, "Size of the plate at the centre of the cage that carries the drone, as a radius. "
          "The struts start at its edge.", "assembly", unit="m", level="expert", per_mission=True, when=neq("cage", "none"),
          source="At k = 1, x k. Assumed: 3 cm across, about a Crazyflie's body without its arms.", grows=(0, 1)),
    Field("cage_clearance", 0.005, "Smallest gap allowed between the drone and its cage. A run with a smaller gap is "
          "refused before it starts.", "assembly", unit="m", level="expert", per_mission=True,
          source="The cage must clear every CF2 mesh vertex by at least this.", grows=(0, 1)),
    Field("cage_color", None, "Colour of the cages as red, green, blue and opacity, each from 0 to 1, for example "
          "0.9,0.9,0.9,1. null gives each kind of module its own colour.", "assembly", type=float, nullable=True,
          is_list=True, level="expert", per_mission=True,
          source="null: amber, teal, pink, ..., one per module type, so mixed modules stand out."),

    # ================================================================ mission
    Field("failure", False, "Add a failure: some modules lose thrust in flight. The assembly climbs to fail_z, holds, "
          "loses thrust, recovers and hovers.", "mission", level="essential", per_mission=True, when=DOCK),
    Field("fail_modules", "edge", "Which modules fail, by number. The run prints a map of the numbers. edge picks the "
          "left side (-x) of the bottom layer, and [] picks none.", "mission", type=int, level="essential",
          per_mission=True, when=all_(DOCK, on("failure")),
          source="Failing module IDs in map order, starting at 0."),
    Field("circle", False, "Add a circle: the assembly flies laps after the hover. radius, laps and lap_t set it.", "mission",
          level="essential", per_mission=True, when=DOCK,
          source="A horizontal circle, flown after the hover, and after the failure segment if there is one."),
    Field("waypoints", [], "Add a path: the assembly flies from point to point. Each point is x, y and height; x and y count from the place "
          "where it docked. It lands below the last one.", "mission", type=float, unit="m", level="essential",
          per_mission=True, when=DOCK,
          source="Flown after the hover, and after the failure and the circle if there are any. In a file a list of points, "
          "[[1, 0, 1.5], [1, 1, 1.5]]; as a flag --waypoints 1,0,1.5 1,1,1.5. The whole way is planned before the start (dock/path.py)."),
    Field("hover_duration", 10.0, "Flight time of task: hover.", "mission", unit="s", level="essential",
          per_mission=True, when=HOVER, source="It grows like rise_t.", grows=(0, 0.5)),
    Field("hover_target", [0.0, 0.0, 1.0], "Position the module holds in task: hover, as x, y and height. In a cage that is too tall for this "
          "height it hovers higher, unless you set one.", "mission",
          unit="m", per_mission=True, when=HOVER, source="At least stage_clearance above the height at which the module stands on the ground."),
    Field("meet_z", 1.0, "Height at which the modules dock and hover. Lower values bring in the ground effect. A structure that is too "
          "tall for this height docks higher, unless you set one.",
          "mission", unit="m", per_mission=True, when=ASSEMBLY, source="Docking height of the assembly's centre of mass. At least stage_clearance above "
          "the height at which the docked structure stands on the ground: 1.0 m for every structure of Crazyflies here, 2.2 m for a pyramid of four "
          "drones of 13.5 kg."),
    Field("rise_t", 3.0, "Time to climb from the ground to the waiting points. Shorter is more abrupt.", "mission",
          unit="s", per_mission=True, when=any_(ASSEMBLY, neq("hover_controller", "stock")),
          source="The staging points (stage_spacing, stage_gap). In task: hover, the geometric controller climbs in this time. It grows with the square "
          "root of the length, as all times of a larger drone do that flies the same manoeuvre. In 3 s ten X500 tumbled on the way to their places in a "
          "pyramid, in 7 s they dock.", grows=(0, 0.5)),
    Field("close_t", 4.0, "Time the modules take to close in and dock. Raise it if they push each other away on the way "
          "in.", "mission", unit="s", per_mission=True, when=ASSEMBLY,
          source="Contract from the staging points to the slots. It grows like rise_t.", grows=(0, 0.5)),
    Field("snap_gap", 0.03, "Modules dock when every pair of neighbours is within this distance of its place. A larger "
          "value docks sooner and less exactly.", "mission", unit="m", per_mission=True, when=ASSEMBLY,
          source="Every docked pair within this of its slot offset triggers the welds: the one docking rule, for every "
          "structure (rigid, compliant and elastic). A quarter of the default box; with 3 cm, large cages would knock each "
          "other before all are near enough.", grows=(0, 1)),
    Field("stage_gap", 0.05, "Free space between cages while they wait to close in. Raise it when modules disturb each "
          "other before docking; 0 is the tightest.", "mission", unit="m", per_mission=True, when=ASSEMBLY,
          source="Least clearance between neighbouring cages' bounding spheres at the staging points."),
    Field("stage_spacing", 0.01, "Distance between neighbouring modules while they wait. It only counts when it is "
          "larger than what stage_gap already asks for.", "mission", unit="m", level="expert", per_mission=True,
          when=ASSEMBLY,
          source="Distance between neighbouring module centres at the staging points, where the modules hold before "
          "they close in to dock (the layout scaled up). Never less than stage_gap between the cages' bounding spheres, "
          "so the default is the tightest spread stage_gap allows."),
    Field("stage_clearance", 0.3, "Lowest height of any cage while the modules wait. Tall layouts wait higher so that "
          "their bottom layer stays above this.", "mission", unit="m", level="expert", per_mission=True, when=ASSEMBLY),
    Field("start_spacing", 0.5, "Distance between modules on the ground, for stacked layouts. The modules of a flat "
          "layout start right below their waiting points, so there it has no effect.", "mission", unit="m",
          level="expert", per_mission=True, when=all_(ASSEMBLY, eq("layout", "pyramid")),
          source="Ground distance between neighbouring module centres at the start, on a square grid; never less than "
          "the widest module plus 5 cm (dock/mission.py)."),
    Field("z0", None, "Height of the modules at the start. null: resting on the ground.", "mission", type=float,
          nullable=True, unit="m", level="expert", per_mission=True, when=ASSEMBLY,
          source="Height of the modules' centres of mass. null = resting on the cage bottom (box, triangle, hex 0.03; "
          "tetra 0.07; dodeca 0.09)."),
    Field("outage", 0.5, "Share of its thrust that a failing module keeps. 0 stops its motors, 1 is no failure.",
          "mission", per_mission=True, when=all_(DOCK, on("failure")), source="Fraction of the commanded thrust."),
    Field("outage_t", 0.5, "How long the failure lasts. After it the modules work again.", "mission", unit="s",
          per_mission=True, when=all_(DOCK, on("failure"))),
    Field("fail_z", 1.0, "Height at which the failure happens. The assembly climbs or descends to it first.", "mission",
          unit="m", per_mission=True, when=all_(DOCK, on("failure")), source="A tall structure fails higher, like meet_z."),
    Field("recover_pos_tol", 0.05, "The assembly counts as recovered once its position error is below this, together "
          "with the other recover_ limits.", "mission", unit="m", level="expert", per_mission=True,
          when=all_(DOCK, on("failure")), source="'stable' after a failure: position error below this."),
    Field("recover_vel_tol", 0.05, "The assembly counts as recovered once its speed is below this, together with the "
          "other recover_ limits.", "mission", unit="m/s", level="expert", per_mission=True,
          when=all_(DOCK, on("failure")), source="'stable': speed below this."),
    Field("recover_tilt_deg", 3.0, "The assembly counts as recovered once its tilt is below this, together with the "
          "other recover_ limits.", "mission", unit="deg", level="expert", per_mission=True,
          when=all_(DOCK, on("failure")), source="'stable': tilt below this."),
    Field("recover_rate_tol", 0.1, "The assembly counts as recovered once it turns slower than this, together with the "
          "other recover_ limits.", "mission", unit="rad/s", level="expert", per_mission=True,
          when=all_(DOCK, on("failure")), source="'stable': body rate below this."),
    Field("radius", 1.0, "Radius of the circle.", "mission", unit="m", per_mission=True, when=all_(DOCK, on("circle"))),
    Field("laps", 2.0, "Number of laps around the circle.", "mission", per_mission=True, when=all_(DOCK, on("circle"))),
    Field("lap_t", 10.0, "Average time per lap. Shorter is faster and harder to follow; the top speed is twice the "
          "average.", "mission", unit="s", per_mission=True, when=all_(DOCK, on("circle")),
          source="Speed follows 1 - cos, peak = 2 x average."),
    Field("path_speed", 0.5, "Average speed on the way between the points. Where the way turns too sharply for the tilt that the "
          "controller may ask for, the assembly flies slower.", "mission", unit="m/s", per_mission=True, when=all_(DOCK, is_set("waypoints")),
          source="Chosen: a little slower than the usual circle (0.63 m/s). The peak is higher, up to twice the average on a short way, "
          "and never above 2 m/s. The plan uses half of max_tilt_deg at most."),
    Field("path_pause", 0.0, "How long the assembly waits at each point. With 0 it flies through the points on a smooth curve. With more it "
          "flies straight and stops at each.", "mission", unit="s", per_mission=True, when=all_(DOCK, is_set("waypoints"))),
    Field("path_heading", "keep", "Where the front of the assembly points on the way. keep: as it docked. along: in the direction of "
          "flight. Large assemblies turn slowly.", "mission", ("keep", "along"), per_mission=True, when=all_(DOCK, is_set("waypoints")),
          source="Only the reaction torque of the rotors turns an assembly. The plan asks for 15 % of what they have in hover, and for "
          "90 deg/s at most (dock/path.py)."),
    Field("climb_rate", 1.0, "Speed of the climb or descent to fail_z.", "mission", unit="m/s", level="expert",
          per_mission=True, when=all_(DOCK, on("failure"))),
    Field("land_speed", 1.0, "Speed of the descent until land_slow_below is reached.", "mission", unit="m/s",
          level="expert", per_mission=True, when=DOCK),
    Field("land_speed_low", 0.3, "Speed of the last part of the descent. Lower it for a softer touchdown.", "mission",
          unit="m/s", level="expert", per_mission=True, when=DOCK, source="Descent speed below land_slow_below."),
    Field("land_slow_below", 1.0, "Height at which the descent slows down. A tall structure slows down higher, unless you set one.", "mission", unit="m", level="expert",
          per_mission=True, when=DOCK),

    # ================================================================ controller
    Field("controller", "centralised", "Who steers after docking. centralised: one controller for all. "
          "decentralised: each module works alone, on its own estimate. distributed: as decentralised, and neighbours "
          "share their errors.", "controller", ("centralised", "distributed", "decentralised"), level="essential",
          per_mission=True,
          source="centralised: one controller for the assembly, on every module's estimate. decentralised: each module "
          "flies its share of that controller on its own estimate, without messages. distributed: the same, and "
          "neighbours exchange their tracking errors."),
    Field("pos_wn", 2.5, "How quickly the assembly corrects its position. Higher is stiffer, until it starts to "
          "oscillate.", "controller", unit="rad/s", per_mission=True,
          source="Assembly position loop natural frequency, the same around every drone. At 1.9 rad/s nine drones of 13.5 kg stray 14 cm from the "
          "circle, at 2.5 about 10 cm, which is what check_circle_cm allows."),
    Field("module_wn", 4.0, "How quickly a single module corrects its position on the way to docking. Raise it if "
          "modules are blown off course.", "controller", unit="rad/s", per_mission=True,
          source="Per-module position loop natural frequency during the approach (pushes into the downwash of modules "
          "above). It becomes slower with the size, because the attitude has to follow it: with 4 rad/s nine X500 docked in none of 6 flights.", grows=(0, -0.2)),
    Field("pos_zeta", 0.9, "Damping of the position control. Near 1 it hardly overshoots; lower values swing more.",
          "controller", per_mission=True, source="Position loop damping ratio."),
    Field("ki_ratio", 0.256, "Strength of the term that removes a steady position error, such as sagging in another "
          "module's downwash. 0 turns it off.", "controller", per_mission=True,
          source="Integral gain KI = ki_ratio wn^3 (s^-3). 0 = PD only."),
    Field("att_wn_rp", 20.0, "How quickly roll and pitch are corrected. Too high makes the modules shake.",
          "controller", unit="rad/s", per_mission=True, source="Attitude loop natural frequency, roll and pitch. It has to stay "
          "below the slowest bending of the docked structure, and well above module_wn, which relies on it. Nine X500 docked in 6 of 6 flights "
          "with 8 to 20 rad/s, and in none with 4 to 6 or 24 to 28; this gives them 10. With length^-0.2 drones of 1.3 and 4.4 kg swung in "
          "docked triangles and dodecahedra until a cage bent too far.", grows=(0, -0.4)),
    Field("att_wn_yaw", 8.0, "How quickly the heading is corrected.", "controller", unit="rad/s", per_mission=True,
          source="Attitude loop natural frequency, yaw. It becomes slower with the square root of the size, as all times of a larger drone do. At 8 rad/s "
          "two docked X650 twisted back and forth 19 times a second, until their rotors could no longer follow and they sank. At 4 and at 2.9 they hover. PX4 ships with 2.8 for the heading (MC_YAW_P).",
          grows=(0, -0.5)),
    Field("att_zeta", 0.8, "Damping of the attitude control. Near 1 it hardly overshoots; lower values swing more.",
          "controller", per_mission=True, source="Attitude loop damping ratio."),
    Field("max_tilt_deg", 35.0, "Largest tilt the controller may ask for.", "controller", unit="deg", per_mission=True,
          source="Cap on the commanded tilt."),
    Field("allocation", "capacity", "How the assembly shares thrust between rotors of different size or direction. "
          "capacity: in proportion to what each can lift, so all reach their limit together. equal: as evenly as "
          "possible.", "controller", ("capacity", "equal"), level="expert", per_mission=True,
          source="For rotors that differ (mixed drone sizes, tilted rotors). capacity: each rotor in proportion to its "
          "maximum thrust, so all saturate together. equal: least-norm thrusts. Identical upright modules keep the "
          "prioritised allocation."),
    Field("local_att_wn", 12.0, "How quickly each docked module corrects roll and pitch when it steers for itself. Too "
          "high shakes the assembly.", "controller", unit="rad/s", level="expert", per_mission=True,
          when=isin("controller", "distributed", "decentralised"),
          source="Roll and pitch natural frequency of a docked module's share of the control. Below att_wn_rp, because "
          "one module's gyro also feels the assembly bend: on box/3x3 with compliant welds, 8 to 15 flies and 20 feeds "
          "the 12 Hz bending mode.",
          grows=(0, -0.4)),
    Field("coordination_kp", 4.0, "How strongly neighbours even out their position errors. 0 ignores them.",
          "controller", unit="s^-2", level="expert", per_mission=True, when=eq("controller", "distributed"),
          source="Distributed neighbour position-error consensus gain after docking."),
    Field("coordination_kd", 2.0, "How strongly neighbours even out their speed errors. 0 ignores them.", "controller",
          unit="s^-1", level="expert", per_mission=True, when=eq("controller", "distributed"),
          source="Distributed neighbour velocity-error consensus gain after docking."),
    Field("pos_froude", None, "Make large drones correct their position more slowly, in step with their slower motors. "
          "null: on with actuators: crazyflie, off otherwise.", "controller", type=bool, nullable=True, level="expert",
          per_mission=True,
          source="Froude-scale the position loop like the attitude loop (pos_wn, module_wn x k^-1/2 for drones of scale "
          "k), so a big module keeps the attitude/position bandwidth ratio of a CF2X (20 / 4). Unscaled, a k = 4.6 "
          "octagon module has attitude 9.3 vs position 4 rad/s and, behind its 0.15 s rotor, swings to about 40 deg of tilt "
          "(module_wn 2.5: 4 deg; docs/dev/realism/control.md). null = true with actuators: crazyflie because its "
          "rotors lag."),
    Field("assembly_rate", None, "By whose attitude and turning the docked structure is flown. first: those of module 0. mean: the average of "
          "all. whole: those of the structure, worked out from where all modules are, in which its bending does not show. null: first with "
          "structure: rigid, mean with positioning: uwb or none, whole otherwise.",
          "controller", ("first", "mean", "whole"), type=str, nullable=True, level="expert", per_mission=True,
          source="What the attitude loop of the docked structure is fed. first: module 0's estimate. mean: the mass-weighted mean of every "
          "module's. whole: the mean for turns slower than 1 Hz, and for faster ones the rotation that lays the plan over the modules best, by "
          "mass and inertia. A vibration of the free structure does not change that rotation, since its angular momentum stays as it is, so "
          "the loop cannot feed one. A stack of ten dodecahedra vibrates at 12 Hz: fed with first or mean it shakes harder and harder, with "
          "whole it is calm (docs/dev/realism/control.md). It needs the modules' places to a few centimetres."),
    Field("carry_integral", True, "Keep what the modules learnt about the downwash when they dock. Off, the assembly "
          "has to learn it again and sags at first.", "controller", level="expert", per_mission=True,
          source="At the snap, start the assembly integral at the mean module integral."),
    Field("att_ki_ratio", None, "Strength of the term that removes a steady tilt, such as one caused by an off-centre "
          "battery. null: 0.1 with actuators: crazyflie, 0 otherwise.", "controller", type=float, nullable=True,
          level="expert", per_mission=True,
          source="Attitude integral gain KiR = att_ki_ratio wn^3 (s^-3) on the body-frame attitude error. Rejects "
          "constant torque biases (centre-of-mass offset, rotor tilt, kf/km spread) the way the Crazyflie firmware's "
          "attitude and rate integrals do (pid_attitude: roll/pitch KI 3, rate KI 500). 0.1 with actuators: crazyflie "
          "because its units are spread."),
    Field("att_i_max_deg", 10.0, "Limit on that steady-tilt term: it may shift the attitude by at most this angle.",
          "controller", unit="deg", level="expert", per_mission=True,
          source="Anti-windup of the attitude integral (att_ki_ratio): it may shift the attitude equilibrium by at most "
          "this angle (|KiR i| <= KR x this), about 4x the 2.7 deg trim of a 1 mm centre-of-mass offset on a bare CF2X "
          "at wn = 20."),
    Field("motor_lag_comp", None, "Motor delay that the controller corrects for by commanding a little ahead. null: the "
          "real delay (motor_tau_rise) with actuators: crazyflie, 0 (off) otherwise.", "controller", type=float,
          nullable=True, unit="s", level="expert", per_mission=True,
          source="Rotor-lag compensation in the geometric controller: each rotor is commanded t + tau dt/dt (clipped to "
          "[0, f_max]) so a first-order rotor of time constant tau delivers t, as motor-dynamics-aware controllers do "
          "(Faessler 2017, INDI: Smeur 2016, Tal 2021); x sqrt(k) when Froude-scaled. With the lag uncompensated the "
          "attitude loop tau s^3 + s^2 + 2 zeta wn s + wn^2 is stable only for wn < 2 zeta / tau (22 rad/s at 72 ms), "
          "so att_wn_rp = 20 tumbles. motor_tau_rise is the nominal spin-up the firmware would be tuned for; ideal "
          "actuators are instant rotors."),
    Field("motor_lag_comp_gain", 4.0, "How much that correction may amplify fast changes. Lower values pass on less "
          "sensor noise and correct less.", "controller", level="expert", per_mission=True,
          source="High-frequency gain cap of the rotor-lag compensation (motor_lag_comp): it is the lead-lag (tau s + 1) "
          "/ (tau s / gain + 1), exact up to gain / tau (56 rad/s at 72 ms) and no more than gain x above it, so gyro "
          "noise and the compliant-weld modes are not amplified without bound."),
    Field("assembly_rolloff_hz", 20.0, "Filter that keeps the assembly controller from shaking the joints between "
          "modules. Lower is smoother and slower. 0 turns it off.", "controller", unit="Hz", level="expert",
          per_mission=True,
          source="At k = 1 (x k^-1/2): first-order roll-off after the assembly controller's rotor-lag compensation, "
          "keeping its high-frequency gain off the structural modes of compliant welds (bushing_freq_hz and below); "
          "single modules have their own (module_rolloff_hz). 20 Hz: 30 Hz still chatters at the ~75 Hz bushing mode "
          "on tetra/recursive (11.6 cm sag), 10 and 20 Hz hold it to 0.5 cm."),
    Field("module_rolloff_hz", 0.0, "Filter that keeps a single module from shaking itself inside a cage that bends. Lower is smoother and slower. "
          "0 turns it off.", "controller", unit="Hz", level="expert", per_mission=True,
          source="At k = 1 (x k^-1/2): assembly_rolloff_hz for each module on its own. A Crazyflie flies without. Around a drone of more than twice its "
          "weight it is 10 Hz. Without it one X650 rocked in its dodeca cage 32 times a second and one M1200 18 times, their motors went from "
          "nothing to full and back, and both hung 9 to 12 cm off.", grows=(10.0,)),
    Field("yaw_rolloff_hz", None, "Filter on the commands that turn a module or the assembly about the vertical. It keeps "
          "drones from twisting to and fro inside flexible cages. 0 turns it off. null: 2 with structure: elastic, less for "
          "large rotors, 0 otherwise.", "controller", type=float, nullable=True, unit="Hz", level="expert", per_mission=True,
          source="At k = 1 (x k^-1/2): first-order roll-off of the yaw moment. Rotors turn a module by their reaction "
          "torque, which acts on the drone first, whose inertia is a small part of the whole. Unfiltered, the drones of "
          "docked tetra cages twist at 48 Hz and half of the rotors stop (docs/dev/physics.md). And a rotor that speeds up pushes back with its own inertia: "
          "for 0.016 s around a Crazyflie, and for 0.1 to 0.6 s around the larger drones, whose motors are quicker than that. There null means 1 / (2 pi) "
          "of that time, J / (2 km omega) in hover, 0.3 to 1.6 Hz. PX4 has the same filter, at 2 Hz (MC_YAW_TQ_CUTOFF)."),
    Field("hover_controller", None, "Controller of task: hover. geometric is this project's own, stock is the usual "
          "Crazyflie one, which flies no other drone. null: stock for the default drone with ideal motors and sensors, geometric "
          "otherwise.", "controller",
          ("stock", "geometric"), type=str, nullable=True, per_mission=True, when=HOVER,
          source="stock: the Crazyflie PID of gym-pybullet-drones, gains untouched (control/stock_pid.py), at "
          "hover_ctrl_freq. geometric: the project's controller (control/geometric.py) at freq on the onboard estimate. "
          "null = geometric with actuators: crazyflie, sensing: onboard or another drone. The stock PID has no roll/pitch "
          "integral and runs at 48 Hz: it drifts metres on unit spread behind the rotor lag (docs/dev/realism/control.md), and "
          "its gains are motor commands of a Crazyflie: with them an X500 ended 365 m off."),
    Field("hover_ctrl_freq", 48, "How often the stock controller runs. freq must be a multiple of it.", "controller",
          unit="Hz", level="expert", per_mission=True, when=all_(HOVER, neq("hover_controller", "geometric")),
          source="Hover task: stock PID rate; the physics runs at freq."),

    # ================================================================ checks
    Field("check_hover_cm", 5.0, "Largest position error at the end of the hover after docking.", "checks", unit="cm",
          per_mission=True, when=DOCK, source="Hover position error after the snap."),
    Field("check_slot_cm", 0.5, "Largest distance of any module from its place in the assembly.", "checks", unit="cm",
          per_mission=True, when=DOCK, source="Worst slot error (the assembly stays rigid).", grows=(0, 1)),
    Field("check_circle_cm", 10.0, "Largest distance from the planned circle.", "checks", unit="cm", per_mission=True,
          when=all_(DOCK, on("circle")), source="Worst circle tracking error."),
    Field("check_path_cm", 10.0, "Largest distance from the planned path.", "checks", unit="cm", per_mission=True,
          when=all_(DOCK, is_set("waypoints")), source="Worst tracking error on the way through the waypoints, as for the circle."),
    Field("check_final_cm", 5.0, "Largest position error in the last hover, after a failure.", "checks", unit="cm",
          per_mission=True, when=all_(DOCK, on("failure")), source="Final hover error after recovery."),
    Field("check_recover_margin", 0.1, "While it recovers, the assembly must stay at least this far above its height "
          "when standing on the ground.", "checks", unit="m", level="expert", per_mission=True,
          when=all_(DOCK, on("failure")),
          source="Lowest centre of mass during recovery, above the ground rest height."),
    Field("check_land_cm", 2.5, "Largest height above the ground after landing.", "checks", unit="cm", level="expert",
          per_mission=True, when=DOCK, source="Landed centre-of-mass height above the ground rest height."),
    Field("check_land_tilt_deg", 5.0, "Largest tilt after landing.", "checks", unit="deg", level="expert",
          per_mission=True, when=DOCK),
    Field("check_land_speed", 0.05, "Largest speed after landing.", "checks", unit="m/s", level="expert",
          per_mission=True, when=DOCK),
    Field("hover_tol", 0.05, "Largest position error at the end of task: hover.", "checks", unit="m", per_mission=True,
          when=HOVER, source="Final position error check of the hover task."),

    # ================================================================ realism
    Field("realism", "full", "How realistic the physics is. full: measured motors, sensors, air and joints, with noise. "
          "ideal: textbook physics, faster and smooth. It decides every model choice left at auto.", "realism",
          ("full", "ideal"), level="essential",
          source="Preset: the value of every model choice left at auto (aero, structure, actuators, sensing, wind). "
          "full: analytic aero, flexible cages, Crazyflie actuators, onboard sensing, Ornstein-Uhlenbeck wind "
          "(docs/dev/realism/README.md). ideal: regularised downwash with fitted ground effect and drag, rigid welds, "
          "commanded rotor speeds, true state, no wind. The controller and timing autos (freq, motor_lag_comp, "
          "att_ki_ratio, pos_froude, assembly_rate, hover_controller) follow the resolved models."),
    Field("aero", "auto", "How the air is modelled. none: only thrust. regularised: simple formulas, fast. analytic: "
          "measured rotor jets, ground effect, drag. navier_stokes: solves the flow on a grid, very slow. upstream: "
          "formulas as first published.", "realism",
          ("auto", "none", "upstream", "regularised", "analytic", "navier_stokes"),
          source="none: thrust only. upstream: the ground effect, drag and downwash fits published with "
          "gym-pybullet-drones. regularised: the same with a bounded downwash (docs/dev/dock.md). analytic: "
          "per-rotor aerodynamics and jets. navier_stokes: local actuator-disk CFD (computational fluid dynamics). "
          "Auto: regularised (ideal), analytic (full)."),
    Field("structure", "auto", "What bends once modules are docked. rigid: nothing. compliant: only the joints between "
          "modules. elastic: the cages, made of thin rods, with the drone on struts inside its cage.", "realism",
          ("auto", "rigid", "compliant", "elastic"),
          source="rigid: engine welds. compliant: rigid cages joined by springs that can break "
          "(physics/structure/bushing.py). elastic: flexible cages joined by latches that can break "
          "(docs/dev/physics.md). Auto: rigid (ideal), elastic (full), but compliant for tilings, tilt: alternate and "
          "include."),
    Field("actuators", "auto", "How the motors are modelled. ideal: rotors reach any commanded speed at once. "
          "crazyflie: motors take time to spin up, are noisy, and the battery sags.", "realism",
          ("auto", "ideal", "crazyflie"),
          source="Ideal commanded rotor speeds, or battery, PWM (pulse-width modulation) and rotor dynamics as measured on "
          "the Crazyflie, with the numbers of the chosen drone. "
          "Auto: ideal (ideal), crazyflie (full)."),
    Field("sensing", "auto", "What the controllers know. truth: the exact position. onboard: each module's own estimate "
          "from noisy sensors, as on a real drone.", "realism", ("auto", "truth", "onboard"),
          source="Engine truth, or onboard IMU (inertial measurement unit), positioning and EKF (extended Kalman "
          "filter). Auto: truth (ideal), onboard (full)."),
    Field("wind", "auto", "Air movement in the room. off: none. mean: steady. ou (Ornstein-Uhlenbeck): slow random drafts, as "
          "indoors. dryden: outdoor gusts.", "realism", ("auto", "off", "mean", "ou", "dryden"),
          source="Ambient air: off, constant mean, spatial Ornstein-Uhlenbeck (indoor), or Dryden (outdoor). Auto: off "
          "(ideal), ou (full); off with aero: none."),

    # ================================================================ air
    # aero: analytic lives in physics/air/analytic.py, jet.py and wind.py (docs/dev/realism/aero.md). In the sources, k
    # is the drone's Froude scale (drone_scale): lengths grow with k and times with sqrt(k) (derived).
    Field("aero_effects", ["all"], "Which effects of aero: analytic are on. " + SELECT + "Names: "
          + ", ".join(EFFECTS["aero_effects"]) + ".", "air", when=ANALYTIC,
          source="vrs is the vortex ring state: thrust lost when a rotor sinks into its own wake."),
    Field("jet_gain", 1.0, "How hard the air from one module's rotors blows on the others. 1 is the measured strength, "
          "0 turns it off. Use it to test how much a result depends on these jets.", "air", when=aero("jets"),
          source="Multiplier on the velocity of the rotor jets between modules (near and far field), for sensitivity "
          "studies; 1 = the calibrated model. Velocity-based effects (inflow, thrust loss) scale ~gain, momentum-based "
          "forces (drag on frames and rods) ~gain^2; 0 = jets off for receivers; a module's own thrust and the `jets` "
          "effect switch are untouched."),
    Field("ceiling_z", None, "Height of a ceiling. Rotors close below it lift more. null: no ceiling.", "air",
          type=float, nullable=True, unit="m", when=ANALYTIC,
          source="Ceiling effect per rotor: 1/2 + 1/2 sqrt(1 + 1/(8 (z/r)^2)) (Hsiao and Chirarattananon 2018, Carter "
          "2021 Eq. 3; *unverified*: equation read from a text extraction)."),
    Field("air_density", 1.204, "Density of the air. Lower it for a warm day or high altitude.", "air", unit="kg/m^3",
          level="expert", when=any_(ANALYTIC, NS, ELASTIC, WIND),
          source="Air at 20 C and 101.325 kPa; shared by the analytic model and CFD (computational fluid dynamics)."),
    of_drone("aero_blade_slope", "How strongly a rotor's thrust changes with the air flowing through it. Higher "
             "means a module loses more lift under another one.", "air", level="expert", when=aero("inflow"),
             optional=True),
    of_drone("aero_rotor_drag_kd", "Drag of a spinning rotor that moves sideways through the air. Higher values slow "
             "the drone down more.", "air", level="expert", when=aero("rotor_drag")),
    of_drone("aero_flap_k", "How much a rotor tips the drone over when it moves sideways through the air. 0 for the "
             "Crazyflie, whose blades are stiff.", "air", level="expert", when=aero("rotor_drag"), optional=True),
    Field("ground_kb", 2.0, "Strength of the air cushion that builds up under the middle of a drone near the ground.",
          "air", level="expert", when=aero("ground"),
          source="Fountain coefficient K_b of the Sanchez-Cuevas model (Sanchez-Cuevas 2017; Carter 2021 confirms K_b = "
          "2 for the Crazyflie)."),
    of_drone("ground_spacing", "Distance between neighbouring rotors, in rotor radii, for the ground effect.", "air",
             level="expert", when=aero("ground")),
    Field("ground_max", 1.25, "Largest thrust gain near the ground. 1.25 is 25 % more lift.", "air", level="expert",
          when=aero("ground"),
          source="Cap on the ground-effect thrust gain (Carter 2021 measured up to +20% and bounded the model the same "
          "way; derived)."),
    Field("ground_range", 20.0, "Height, in rotor radii, above which the ground has no effect.", "air", level="expert",
          when=aero("ground"),
          source="z/r beyond which the ground effect is exactly 0; the model's value there is subtracted so the curve "
          "stays continuous (derived; Carter 2021: < 1% above z/r ~ 8)."),
    Field("ceiling_max", 1.6, "Largest thrust gain just below the ceiling. 1.6 is 60 % more lift.", "air",
          level="expert", when=all_(ANALYTIC, is_set("ceiling_z")),
          source="Cap on the ceiling-effect gain (Carter 2021: up to +60% measured)."),
    of_drone("jet_length", "Length that sets the size of a rotor jet: the distance from the drone's centre to a "
             "motor.", "air", level="expert", when=aero("jets")),
    Field("jet_bd", 9.508, "Strength of the air jet far below a drone. Higher values keep it fast for longer.", "air",
          level="expert", when=aero("jets"),
          source="Centreline decay constant Bd: u_c = U_i Bd / (z/l - z0) (Kiran 2025, Table I)."),
    Field("jet_z0", -6.0585, "Point above the drone where its jet seems to start, in jet lengths (jet_length).", "air",
          level="expert", when=aero("jets"),
          source="Virtual origin z0 / l of the merged jet (Kiran 2025, Table I)."),
    Field("jet_spread", 0.0667, "How quickly a jet widens on its way down: 0.07 adds 7 cm to its half-width every metre.", "air",
          level="expert", when=aero("jets"),
          source="Half-width spreading rate S: r_half = S (z/l - z0) l (Kiran 2025, Table I)."),
    Field("jet_merge_start", 4.2, "Distance below the drone where its four rotor jets start to merge, in jet lengths.",
          "air", level="expert", when=aero("jets"),
          source="z/l where merging starts (Bauersfeld 2024: 1.5 motor distances; derived with the 92 mm Crazyflie "
          "motor distance)."),
    Field("jet_merge", 6.5, "Distance below the drone where its four rotor jets have become one, in jet lengths.",
          "air", level="expert", when=aero("jets"), source="z/l where the four rotor jets have merged (Kiran 2025)."),
    Field("jet_range", 34.0, "Distance below the drone after which its jet is ignored, in jet lengths. The default is "
          "1.1 m for a Crazyflie.", "air", level="expert", when=aero("jets"),
          source="z/l beyond which a jet is ignored (Kiran 2025 measured to dz = 1.1 m = 34 l)."),
    Field("jet_cutoff", 5.0, "Distance to the side after which a jet is ignored, in jet half-widths. Larger is slower "
          "and changes little.", "air", level="expert", when=aero("jets"),
          source="Radial cutoff in jet half-widths (derived: the Kiran profile is < 1% of the centreline beyond 5)."),
    Field("jet_max_delay", 1.0, "How far back in time the wake is remembered.", "air", unit="s", level="expert",
          when=aero("jets", "jet_delay"),
          source="Longest stored wake history (derived: the delay at jet_range at hover is ~0.65 s)."),
    Field("jet_speed_tau", 0.1, "Smoothing of the speed at which the wake travels down. It keeps the air moving for a "
          "moment after the motors stop.", "air", unit="s", level="expert", when=aero("jets", "jet_delay"),
          source="Low-pass time constant of the source thrust that convects the wake (derived: about the delay at "
          "30 cm, so a motor cut does not freeze the jet in mid-air)."),
    Field("jet_ti_axial", 0.25, "Gustiness along a jet, as a share of its speed. 0.25 means gusts of about a quarter of "
          "the speed.", "air", level="expert", when=aero("jets", "turbulence"),
          source="Axial turbulence intensity u'/u_c in a jet (round jet, self-similar region: Hussein, Capp and George "
          "1994; Pope 2000; *unverified* for rotor wakes, Kiran 2025 report none)."),
    Field("jet_ti_lateral", 0.20, "Gustiness across a jet, as a share of its speed.", "air", level="expert",
          when=aero("jets", "turbulence"),
          source="Lateral turbulence intensity v'/u_c in a jet (Hussein, Capp and George 1994; *unverified*)."),
    Field("jet_time_scale", 1.0, "How long the gusts in a jet last. 2 doubles their length.", "air", level="expert",
          when=aero("jets", "turbulence"),
          source="Integral time scale of the wake turbulence in units of r_half / u_c (derived: large-eddy turnover "
          "time; *unverified*)."),
    of_drone("drag_frame_cd", "Drag coefficient of the drone's body. About 1.2 is typical of a flat plate.", "air",
             level="expert", when=any_(ANALYTIC, NS, ELASTIC, WIND), optional=True),
    of_drone("drag_frame_area", "Area of the drone's body that the air sees from the front, the side and above.", "air",
             level="expert", when=any_(ANALYTIC, NS, ELASTIC, WIND)),
    Field("drag_rod_cd", 1.2, "Drag coefficient of the cage rods. 1.2 is typical of a round rod.", "air", level="expert",
          when=any_(ANALYTIC, NS, ELASTIC, WIND),
          source="Circular cylinder, Re ~ 1e2-1e3; standard drag curve, e.g. White 2011."),
    Field("drag_rod_segments", 2, "Pieces each cage rod is cut into to compute its drag. More pieces are more exact when "
          "a jet hits only part of a rod, and slower.", "air", level="expert",
          when=all_(aero("body_drag"), neq("structure", "elastic")),
          source="Segments per cage rod for the distributed rod loads (2 keeps 64 caged modules under 5 ms per substep "
          "on one thread, measured; more resolves partial overlap along a rod finer)."),
    of_drone("fitted_ground", "Strength of the ground effect in the simple air models.", "air", level="expert",
             when=FITTED, optional=True),
    of_drone("fitted_drag", "Drag of the drone in the simple air models, forwards, sideways and up: force per speed and "
             "per summed rotor speed.", "air", level="expert", when=FITTED),
    of_drone("fitted_downwash", "Downwash of the drone in the simple air models: strength, spread per metre, spread at "
             "the rotors, and the narrowest width in metres.", "air", level="expert", when=FITTED),
    Field("dw_thrust_cap", True, "Never let one module push another down with more force than its own thrust.", "air",
          level="expert", when=REGULARISED,
          source="Regularised only: cap the downwash peak at the upper module's thrust."),
    Field("dw_dz_ramp", 0.05, "Distance below a rotor over which its downwash builds up to full strength. 0 starts at "
          "full strength.", "air", unit="m", level="expert", when=REGULARISED,
          source="Regularised only: downwash fades in linearly over this height below the upper rotor plane (0 = no "
          "ramp)."),
    Field("dw_min_width", None, "Smallest width of the downwash. null: 4 cm for a Crazyflie, more for larger drones. 0: "
          "no limit.", "air", type=float, nullable=True, unit="m", level="expert", when=REGULARISED,
          source="Regularised only: floor on the plume width beta. null = the last number of fitted_downwash x k, a choice and not a fit."),

    # ================================================================ wind
    Field("wind_mean", [0.0, 0.0, 0.0], "Steady wind along x, y and z (up). Gusts are added to it.", "wind",
          type=float, unit="m/s", when=WIND, source="Mean wind, world frame."),
    Field("wind_sigma", 0.1, "Strength of the random drafts of wind: ou. Air in a large hall moves at about "
          "0.06 to 0.12 m/s.", "wind", unit="m/s", when=eq("wind", "ou"),
          source="Standard deviation of each wind component (ou). Engineering judgement for an indoor arena (Bauersfeld "
          "2024 measured 0.06-0.12 m/s ambient motion; *unverified*)."),
    Field("wind_tau", 1.0, "How long a draft lasts before it changes.", "wind", unit="s", level="expert",
          when=eq("wind", "ou"),
          source="Ornstein-Uhlenbeck time constant of the wind (engineering judgement, *unverified*)."),
    Field("wind_length", 1.0, "Size of a draft. Modules closer together than this feel nearly the same wind.", "wind",
          unit="m", level="expert", when=eq("wind", "ou"),
          source="Spatial correlation length of the wind field (engineering judgement, *unverified*)."),
    Field("wind_modes", 32, "Number of waves the random wind is built from. More is smoother in space and slower.",
          "wind", level="expert", when=eq("wind", "ou"), source="Random Fourier modes of the ou wind field."),
    Field("wind_w20", 7.72, "Wind speed that sets how strong the outdoor gusts of wind: dryden are. The default is "
          "light turbulence.", "wind", unit="m/s", when=eq("wind", "dryden"),
          source="Wind speed at 20 ft for dryden (MIL-F-8785C, 1980: light turbulence, 15 kt)."),
    Field("wind_dryden_vmin", 1.0, "Lowest air speed the gust model works with. It keeps the gusts finite while a drone "
          "hovers.", "wind", unit="m/s", level="expert", when=eq("wind", "dryden"),
          source="Floor on the airspeed in the Dryden filters (they degenerate in hover; derived)."),

    # ================================================================ motors and battery
    # physics/actuators.py, docs/dev/realism/actuators.md
    Field("actuator_effects", ["all"], "Which effects of actuators: crazyflie are on. " + SELECT + "Names: "
          + ", ".join(EFFECTS["actuator_effects"]) + ".", "motors", when=CRAZYFLIE),
    of_drone("motor_tau_rise", "Time a motor needs to speed up: after this long it has made 63 % of a jump. Larger "
             "is harder to control.", "motors", when=motor("motor_lag")),
    Field("battery_soc0", 1.0, "Battery charge at take-off, from 0 (empty) to 1 (full).", "motors",
          when=motor("battery"),
          source="State of charge (SoC). The open-circuit voltage OCV(SoC) is crazyflie-firmware pm_stm32f4.c "
          "LiPoTypicalChargeCurve (3.00 V at 0 % ... 4.10 V at 90 %) plus 4.20 V at 100 %."),
    of_drone("battery_cells", "Number of battery cells in a row. Each one gives 3.0 V when empty and 4.2 V when full.",
             "motors", level="expert", when=CRAZYFLIE),
    of_drone("battery_capacity_mah", "Battery capacity. The default is the Crazyflie's own battery.", "motors",
             when=motor("battery")),
    of_drone("motor_noise_std", "Random variation of each motor's thrust. 0.015 is 1.5 %.", "motors",
             when=motor("thrust_noise"), optional=True),
    of_drone("spread_mass", "How much the modules differ in weight. 0.02 is about 2 %.", "motors",
             when=motor("unit_spread"), optional=True),
    of_drone("spread_com_mm", "How far each module's centre of mass sits from its middle, typically. An off-centre "
             "module leans.", "motors", when=motor("unit_spread"), optional=True),
    of_drone("spread_kf", "How much the motors differ in thrust. 0.05 is about 5 %.", "motors", when=motor("unit_spread"),
             optional=True),
    of_drone("spread_km", "How much the motors differ in the twist they put on the drone. 0.05 is about 5 %.", "motors",
             level="expert", when=motor("unit_spread"), optional=True),
    of_drone("spread_tilt_deg", "How far the motors are mounted from upright, typically.", "motors", level="expert",
             when=motor("unit_spread"), optional=True),
    of_drone("motor_fall_coeff", "How quickly a motor slows down. It coasts, because its driver cannot brake. Higher "
             "slows it sooner; the default takes about 63 ms near hover.", "motors", level="expert",
             when=motor("motor_lag")),
    of_drone("motor_slew_max", "Fastest change of a rotor's speed.", "motors", level="expert", when=motor("motor_lag"),
             optional=True),
    of_drone("motor_thrust_coeffs", "Curve from a motor's voltage to its thrust, as four numbers fitted to bench "
             "measurements. Change it for another motor or propeller.", "motors", level="expert", when=CRAZYFLIE),
    of_drone("motor_power_coeffs", "Curve from a motor's thrust to the electrical power it draws, as three numbers "
             "fitted to bench measurements. Change it for another motor or propeller.", "motors", level="expert",
             when=CRAZYFLIE),
    of_drone("motor_noise_tau", "How long a random change of thrust lasts.", "motors", level="expert",
             when=motor("thrust_noise"), optional=True),
    of_drone("pwm_bits", "Fineness of the motor command. 8 bits give 256 steps between off and full power.", "motors",
             level="expert", when=motor("pwm"), optional=True),
    of_drone("pwm_battery_compensation", "Raise the motor command as the battery voltage drops, so the thrust stays "
             "the same. The real drone does this.", "motors", level="expert", when=CRAZYFLIE, optional=True),
    of_drone("pwm_v_nominal", "Battery voltage the motor command assumes when it does not measure the real one.", "motors",
             level="expert", when=CRAZYFLIE),
    of_drone("battery_r0", "Resistance of the battery that lowers its voltage at once under load.", "motors",
             level="expert", when=motor("battery")),
    of_drone("battery_r1", "Resistance of the battery that lowers its voltage gradually under load.", "motors",
             level="expert", when=motor("battery")),
    of_drone("battery_tau1", "How long the gradual part of the voltage drop takes.", "motors", level="expert",
             when=motor("battery"), optional=True),
    of_drone("battery_idle_current", "Current drawn by the electronics, without the motors.", "motors", level="expert",
             when=motor("battery")),
    of_drone("imbalance_mue", "How unbalanced the spinning rotors are. Higher shakes the drone and its sensors more.",
             "motors", level="expert", when=motor("imbalance")),
    of_drone("rotor_inertia_jr", "How hard it is to spin a rotor up. Heavier rotors twist the drone more when they "
             "change speed.", "motors", level="expert", when=motor("rotor_inertia")),

    # ================================================================ sensors
    # IMU: Bosch BMI088 on the Crazyflie 2.1, sampled every physics substep, then the firmware's filters
    # (sensing/imu.py). Positioning (sensing/positioning.py): what the module receives, timestamped at measurement
    # time, delivered after the latency, on the simulated clock. Estimator (sensing/estimator.py): one error-state EKF
    # per module on the firmware's default noises. docs/dev/realism/sensing.md
    Field("positioning", "mocap", "System that tells each module where it is. mocap: cameras in the room. lighthouse: "
          "laser beacons. uwb: radio beacons, about 10 cm accurate. none: only its own motion sensors, so it drifts "
          "away.", "sensors", ("mocap", "lighthouse", "uwb", "none"), when=ONBOARD,
          source="External positioning fused by the estimator. mocap: motion capture pose broadcast (Crazyswarm). "
          "lighthouse: onboard Lighthouse pose. uwb: Loco UWB (ultra-wideband) position only. none: IMU (inertial "
          "measurement unit) dead reckoning only."),
    Field("sensor_effects", ["all"], "Which effects of sensing: onboard are on. " + SELECT + "Names: "
          + ", ".join(EFFECTS["sensor_effects"]) + ".", "sensors", when=ONBOARD),
    Field("mocap_hz", 100.0, "Position updates per second from motion capture.", "sensors", unit="Hz", when=MOCAP,
          source="Motion-capture pose broadcast rate (Crazyswarm, Preiss 2017)."),
    Field("mocap_latency", 0.017, "Age of a motion-capture position when the module gets it. Larger delays make flight "
          "less stable.", "sensors", unit="s", when=sensor("pos_latency", MOCAP),
          source="Capture to estimator (Gronauer 2022, arXiv 2201.01369: 15-20 ms end to end; derived: 17 ms inside "
          "that band) *unverified*."),
    Field("mocap_dropout", 0.01, "Chance that a module misses a motion-capture update. 0.01 is 1 in 100.", "sensors",
          when=sensor("pos_dropouts", MOCAP),
          source="Probability that a module misses one broadcast frame (occlusion, radio loss) *unverified*."),
    Field("lighthouse_hz", 30.0, "Position updates per second from Lighthouse beacons.", "sensors", unit="Hz",
          when=LIGHTHOUSE,
          source="Lighthouse pose rate (Taffanel 2021, Table III: crossing beam 30 +- 2.4 Hz LH1, 34 +- 18 Hz LH2)."),
    Field("lighthouse_bias", 0.02, "Typical steady error of a Lighthouse position. It changes slowly from place to "
          "place.", "sensors", unit="m", when=sensor("pos_bias", LIGHTHOUSE),
          source="RMS (root mean square) of the slowly varying, position-dependent bias (Taffanel 2021: mean Euclidean "
          "error 2-4 cm, about 1 cm on average)."),
    Field("uwb_hz", 100.0, "Position updates per second from radio beacons (UWB, ultra-wideband).", "sensors",
          unit="Hz", when=UWB, source="UWB position rate *unverified*."),
    Field("uwb_std", 0.1, "Typical random error of a radio-beacon position.", "sensors", unit="m", when=UWB,
          source="1-sigma UWB position noise per axis (Bitcraze Loco positioning: about 10 cm)."),
    Field("mocap_jitter", 1.0e-4, "How much a motion-capture position jumps from one update to the next.", "sensors",
          unit="m", level="expert", when=sensor("pos_noise", MOCAP),
          source="Position jitter as RMS of successive 3-D differences (Taffanel 2021, arXiv 2104.11523, Table III: "
          "Qualisys 0.1 mm); per-axis white sigma = jitter / sqrt(6) (derived)."),
    Field("mocap_att_std", 1.5e-3, "Typical random error of the angles measured by motion capture.", "sensors",
          unit="rad", level="expert", when=sensor("pos_noise", MOCAP),
          source="1-sigma attitude noise per axis (derived: per-axis marker noise 0.04 mm / about 4 cm marker baseline, "
          "x sqrt(2)) *unverified*."),
    Field("lighthouse_latency", 0.0, "Age of a Lighthouse position when the estimator gets it.", "sensors", unit="s",
          level="expert", when=sensor("pos_latency", LIGHTHOUSE),
          source="Sweep to estimator (onboard decoding, no radio link) *unverified*."),
    Field("lighthouse_jitter", 3.0e-4, "How much a Lighthouse position jumps from one update to the next.", "sensors",
          unit="m", level="expert", when=sensor("pos_noise", LIGHTHOUSE),
          source="Position jitter as RMS of successive 3-D differences (Taffanel 2021, Table III: LH2 crossing beam 0.3 "
          "mm; LH1 0.6 mm)."),
    Field("lighthouse_att_std", 4.0e-3, "Typical random error of the angles measured by Lighthouse.", "sensors",
          unit="rad", level="expert", when=sensor("pos_noise", LIGHTHOUSE),
          source="1-sigma attitude noise per axis (derived: per-axis jitter 0.12 mm / about 3 cm sensor spacing on the "
          "deck, x sqrt(2)) *unverified*."),
    Field("lighthouse_bias_length", 2.0, "Distance over which the steady Lighthouse error changes.", "sensors",
          unit="m", level="expert", when=sensor("pos_bias", LIGHTHOUSE),
          source="Spatial wavelength of the Lighthouse bias field *unverified*."),
    Field("lighthouse_dropout", 0.0, "Chance that a module misses a Lighthouse update.", "sensors", level="expert",
          when=sensor("pos_dropouts", LIGHTHOUSE),
          source="Probability that a module misses one Lighthouse pose *unverified*."),
    Field("uwb_latency", 0.0, "Age of a radio-beacon position when the estimator gets it.", "sensors", unit="s",
          level="expert", when=sensor("pos_latency", UWB), source="UWB to estimator (onboard) *unverified*."),
    of_drone("imu_gyro_noise_density", "Random noise of the gyro, which measures how fast the drone turns.", "sensors",
             level="expert", when=sensor("imu_noise"), optional=True),
    of_drone("imu_acc_noise_density", "Random noise of the accelerometer, which measures the push on the drone.",
             "sensors", level="expert", when=sensor("imu_noise"), optional=True),
    of_drone("imu_gyro_bias_walk", "How quickly the gyro's steady error drifts during a flight.", "sensors",
             level="expert", when=sensor("imu_bias"), optional=True),
    of_drone("imu_acc_bias_walk", "How quickly the accelerometer's steady error drifts during a flight.", "sensors",
             level="expert", when=sensor("imu_bias"), optional=True),
    of_drone("imu_gyro_bias0", "Typical steady error of the gyro at take-off, after the start-up calibration.", "sensors",
             level="expert", when=sensor("imu_bias"), optional=True),
    of_drone("imu_acc_bias0", "Typical steady error of the accelerometer at take-off.", "sensors", level="expert",
             when=sensor("imu_bias"), optional=True),
    of_drone("imu_scale_std", "Typical error of the sensors' scale. 0.01 means a reading is 1 % too large or too "
             "small.", "sensors", level="expert", when=sensor("imu_scale"), optional=True),
    of_drone("imu_misalign_std", "Typical angle between the sensors' axes and the drone's.", "sensors", level="expert",
             when=sensor("imu_scale"), optional=True),
    of_drone("imu_gyro_range_dps", "Fastest turn the gyro can measure. Anything faster reads as this value.", "sensors",
             level="expert", when=sensor("imu_quantisation"), optional=True),
    of_drone("imu_acc_range_g", "Largest acceleration the accelerometer can measure, in multiples of gravity. "
             "Anything larger reads as this value.", "sensors", level="expert", when=sensor("imu_quantisation"),
             optional=True),
    of_drone("imu_bits", "Fineness of the sensor readings. 16 bits give 65,536 steps over the whole range.", "sensors",
             level="expert", when=sensor("imu_quantisation"), optional=True),
    of_drone("imu_gyro_lpf_hz", "Filter on the gyro. Changes faster than this are smoothed out. Lower is calmer and "
             "later.", "sensors", level="expert", when=sensor("imu_filters"), optional=True),
    of_drone("imu_acc_lpf_hz", "Filter on the accelerometer. Changes faster than this are smoothed out. Lower is "
             "calmer and later.", "sensors", level="expert", when=sensor("imu_filters"), optional=True),
    Field("ekf_acc_model", "full", "How the position filter uses the accelerometer. full: all three directions, right "
          "for docked modules, which push each other sideways. thrust_axis: only along the rotors, right for a drone "
          "flying alone.", "sensors", ("full", "thrust_axis"), level="expert", when=ONBOARD,
          source="EKF (extended Kalman filter) accelerometer model. full: the whole measured specific force (the "
          "firmware's on-ground branch, kalman_core.c predictDt). thrust_axis: only the body-z accelerometer (the "
          "firmware's in-flight branch, quadIsFlying; assumes a lone quadrotor and fails for tilted docked modules)."),
    Field("ekf_acc_bias", True, "Let the position filter also work out the accelerometer's steady error. The real drone "
          "does not, but docked modules need it.", "sensors", level="expert", when=ONBOARD,
          source="EKF also estimates the accelerometer bias (3 more states, as PX4 EKF2 does; not in the Crazyflie "
          "firmware). Needed with ekf_acc_model: full, where an uncalibrated 20 mg offset otherwise biases the velocity "
          "estimate. false: the firmware's 9-state filter."),
    Field("ekf_acc_bias_walk", 6.0e-3, "How quickly the filter expects the accelerometer's steady error to drift. Keep "
          "it equal to imu_acc_bias_walk.", "sensors", unit="m/s^3/sqrt(Hz)", level="expert",
          when=all_(ONBOARD, on("ekf_acc_bias")),
          source="EKF process noise on the accelerometer bias (derived: matched to imu_acc_bias_walk)."),
    Field("ekf_init_acc_bias", 0.196, "How large the filter expects the accelerometer's steady error to be at take-off. "
          "Keep it equal to imu_acc_bias0.", "sensors", unit="m/s^2", level="expert",
          when=all_(ONBOARD, on("ekf_acc_bias")),
          source="Initial accelerometer-bias std (derived: matched to imu_acc_bias0)."),
    Field("ekf_proc_acc_xy", 0.5, "How much unexpected sideways push the filter allows for. Higher makes it trust the "
          "positioning system more and its own prediction less.", "sensors", unit="m/s^2", level="expert", when=ONBOARD,
          source="EKF process noise on horizontal acceleration, added as (q dt^2)^2 and (q dt)^2 each substep "
          "(kalman_core_params_defaults.h procNoiseAcc_xy)."),
    Field("ekf_proc_acc_z", 1.0, "How much unexpected vertical push the filter allows for. Higher makes it trust the "
          "positioning system more and its own prediction less.", "sensors", unit="m/s^2", level="expert", when=ONBOARD,
          source="EKF process noise on vertical acceleration (kalman_core_params_defaults.h procNoiseAcc_z)."),
    Field("ekf_gyro_rp", 0.1, "How noisy the filter believes the gyro is in roll and pitch.", "sensors", unit="rad/s",
          level="expert", when=ONBOARD,
          source="EKF gyro noise on roll and pitch (kalman_core_params_defaults.h measNoiseGyro_rollpitch)."),
    Field("ekf_gyro_yaw", 0.1, "How noisy the filter believes the gyro is in yaw.", "sensors", unit="rad/s",
          level="expert", when=ONBOARD,
          source="EKF gyro noise on yaw (kalman_core_params_defaults.h measNoiseGyro_yaw)."),
    Field("ekf_pos_std", 0.01, "How inaccurate the filter believes mocap and Lighthouse positions are. Lower follows "
          "them more closely.", "sensors", unit="m", level="expert", when=ONBOARD,
          source="Position std the EKF assumes for mocap and Lighthouse poses (crtp_localization_service.c "
          "extPosStdDev); UWB uses uwb_std."),
    Field("ekf_quat_std", 4.5e-3, "How inaccurate the filter believes measured angles are. Lower follows them more "
          "closely.", "sensors", unit="rad", level="expert", when=ONBOARD,
          source="Attitude std the EKF assumes for poses (crtp_localization_service.c extQuatStdDev)."),
    Field("ekf_init_pos_xy", 100.0, "How unsure the filter is of its horizontal position at the start.", "sensors",
          unit="m", level="expert", when=ONBOARD,
          source="Initial horizontal position std (kalman_core_params_defaults.h stdDevInitialPosition_xy)."),
    Field("ekf_init_pos_z", 1.0, "How unsure the filter is of its height at the start.", "sensors", unit="m",
          level="expert", when=ONBOARD, source="Initial vertical position std (stdDevInitialPosition_z)."),
    Field("ekf_init_vel", 0.01, "How unsure the filter is of its speed at the start.", "sensors", unit="m/s",
          level="expert", when=ONBOARD, source="Initial velocity std (stdDevInitialVelocity)."),
    Field("ekf_init_att", 0.01, "How unsure the filter is of its angles at the start.", "sensors", unit="rad",
          level="expert", when=ONBOARD, source="Initial attitude std (stdDevInitialAttitude_rollpitch/_yaw)."),
    Field("ekf_att_reset", 0.5, "Restart the filter's angles when a measured angle differs from them by more than this.",
          "sensors", unit="rad", level="expert", when=ONBOARD,
          source="Re-initialise a module's attitude from a pose whose attitude disagrees by more than this (simulation "
          "guard for set_attitude, which turns modules instantly; not in the firmware)."),

    # ================================================================ joints
    Field("module_collisions", "undocked", "Which modules can bump into each other. undocked: all except neighbours, "
          "which touch once docked. all: also neighbours. off: modules pass through each other.", "joints",
          ("off", "all", "undocked"), when=ASSEMBLY,
          source="Contact between modules. off: none. all: every pair; docked cages touch, so contact fights the welds. "
          "undocked: every pair except those whose cages touch in the docked structure."),
    Field("bushing_break", True, "Let a docking joint break when it is pulled or twisted too hard.", "joints",
          when=BREAKABLE,
          source="Welds and latches break above bushing_pull_off_force or bushing_pull_off_moment (logged in the flight "
          "diagnostics)."),
    Field("bushing_pull_off_force", 9.8, "Pull that breaks a docking joint. The default is about the weight of 1 kg.",
          "joints", unit="N", when=all_(BREAKABLE, on("bushing_break")),
          source="At k = 1, x k^3: transmitted force that breaks a weld (reference magnitude only: ModQuad's magnetic "
          "faces, Saldana 2018; *unverified* for these cages).", grows=(1, 0)),
    Field("bushing_pull_off_moment", 0.29, "Twist that breaks a docking joint.", "joints", unit="N m",
          when=all_(BREAKABLE, on("bushing_break")),
          source="At k = 1, x k^4: transmitted moment that breaks a weld (derived: bushing_pull_off_force at a 3 cm "
          "lever; *unverified*).", grows=(1, 1)),
    Field("bushing_freq_hz", 80.0, "Stiffness of a docking joint, given as how fast a docked pair vibrates. Higher is "
          "stiffer. Keep it below a tenth of physics_hz.", "joints", unit="Hz", when=WELDS,
          source="First mode of a docked pair at k = 1, x k^-1/2 (structure: compliant). Each weld is a 6-DOF "
          "spring-damper K = (2 pi f)^2 W^-1, C = 2 zeta (2 pi f) W^-1 at the midpoint between the two CoMs, W = the "
          "pair's inverse inertia there with each module's inertia shared among its welds, so every relative mode of a "
          "pair sits at f and no mode of any structure exceeds f (explicit wrench stable at physics_hz). derived: K = "
          "M_eff (2 pi f)^2; well above a 10-20 Hz attitude loop, below physics_hz / 10.", grows=(0, -0.5)),
    Field("bushing_damping_ratio", 0.3, "How quickly the vibration of a docking joint dies out. 1 stops it without "
          "swinging, 0 never.", "joints", level="expert", when=WELDS,
          source="Damping ratio of every docked-pair mode (*unverified*, plan choice)."),
    Field("bushing_capture_t", 0.1, "Time a new joint takes to pull its modules exactly into place. 0 pulls at once, "
          "with a jerk.", "joints", unit="s", level="expert", when=WELDS,
          source="At k = 1, x sqrt(k): the latch pulls the snap error (up to snap_gap) out over this time (smootherstep), "
          "so the capture itself loads the weld far below pull-off (derived: about 0.3 N for a 3 cm gap); 0 = the "
          "spring takes the whole error at once.", grows=(0, 0.5)),
    Field("cage_material", "pla", "What the cages are made of: printed plastic (pla, petg) or carbon rods. It sets their "
          "weight, stiffness and damping together. custom: your own material, with every property given.", "joints",
          materials.CHOICES, when=neq("cage", "none"),
          source="models/materials.py has the numbers. The author's cages are printed; PLA is assumed. What changes with "
          "the material: docs/dev/physics.md. Around a drone of more than twice the Crazyflie's weight it is carbon: printed rods as long as such a "
          "cage needs sag and swing slowly. Of 56 flights with 6 to 10 large drones 38 passed in printed cages, and 48 in carbon.", grows=("carbon",)),
    Field("strut_material", "carbon", "What the struts that hold a drone in its cage are made of. custom: your own "
          "material, with every property given.", "joints", materials.CHOICES, level="expert", when=neq("cage", "none"),
          source="Assumed: carbon rod, as in the Dodecacopter (Epps 2022). Struts of printed PLA, 4 mm thick to be stiff "
          "enough, weigh three times as much, and a tetra module then shakes itself off its course (docs/dev/physics.md)."),
    *(Field(name, None, f"{what} Only for {pick}: custom. null: from the material.", "joints", type=float, nullable=True,
            unit=unit, level="expert", when=all_(neq("cage", "none"), eq(pick, "custom")), source=materials.sources(prop))
      for pick, name, prop, unit, what in (
          ("cage_material", "cage_density", "density", "kg/m^3", "How heavy the cage's material is."),
          ("cage_material", "elastic_young", "young", "Pa", "How stiff the cage's material is (Young's modulus). A stiffer "
           "cage bends less."),
          ("cage_material", "elastic_shear", "shear", "Pa", "How much the cage's rods resist twisting (shear modulus)."),
          ("cage_material", "elastic_damping", "damping", None, "How quickly a cage stops ringing. 0 rings forever, 0.05 "
           "fades within a few swings."),
          ("strut_material", "strut_density", "density", "kg/m^3", "How heavy the struts' material is."),
          ("strut_material", "strut_young", "young", "Pa", "How stiff the struts' material is (Young's modulus)."),
          ("strut_material", "strut_shear", "shear", "Pa", "How much the struts resist twisting (shear modulus)."))),
    Field("elastic_modes", 24, "Number of shapes a cage can bend into. More is more exact and slower. Raise it to check "
          "that a result does not depend on it.", "joints", level="expert", when=ELASTIC,
          source="The slowest vibration modes of the beam model, per module (physics/structure/elastic.py)."),
    Field("elastic_strain_limit", 0.05, "Largest bending the model is valid for, as a share of the cage's size. A flight that "
          "bends a cage further has failed: the cage is held at the limit, and the rest is only shown.", "joints", level="expert", when=ELASTIC,
          source="The equations assume small bending. Compared with the axial strain of every rod and with displacement / "
          "cage size."),
    Field("elastic_contact_stiffness", 2000.0, "How hard two touching rods, or a rod and the ground, push back. Lower "
          "values let them sink into each other.", "joints", unit="N/m", level="expert", when=ELASTIC,
          source="Per metre of overlap (*unverified*).", grows=(1, -1)),
    Field("elastic_contact_damping", 1.0, "How much a contact brakes an impact. 0 bounces.", "joints", unit="N s/m",
          level="expert", when=ELASTIC,
          source="*unverified*: no measured rebound of a printed cage was found. Cages bounce with this value "
          "(docs/dev/physics.md).", grows=(1, -0.5)),
    Field("elastic_contact_friction", 0.35, "Friction between rods, and between rods and the ground. 0 slides freely.",
          "joints", level="expert", when=ELASTIC,
          source="Coulomb coefficient. For printed PLA on metal, one study measured 0.23 to 0.29 and another 0.48 (Chisiu "
          "2021); the default lies between."),
    Field("elastic_capture_t", 0.3, "Time a latch takes to pull two modules into place after they snap. Shorter shakes the "
          "cages more.", "joints", unit="s", level="expert", when=all_(ASSEMBLY, ELASTIC),
          source="At k = 1, x sqrt(k). Assumed: slow next to the cages' vibrations, which take about 0.1 s. At 0.1 the pull "
          "alone bends dodeca cages by 8 mm.", grows=(0, 0.5)),
    Field("elastic_dock_stiffness", 1.0e4, "How hard a closed latch resists being pulled apart. Lower it for latches with "
          "play.", "joints", unit="N/m", when=all_(ASSEMBLY, ELASTIC),
          source="Assumed: stiff next to the cages, which then do the bending, as framed structures are usually treated "
          "(Garanger 2026, section IV). From 1e5 on, rings of modules lock up while they are pulled together.",
          grows=(1, -1)),
    Field("elastic_dock_angular_stiffness", 10.0, "How hard a closed latch resists being bent or twisted.", "joints",
          unit="N m/rad", level="expert", when=all_(ASSEMBLY, ELASTIC), source="Assumed, like elastic_dock_stiffness.",
          grows=(1, 1)),

    # ================================================================ flow solver
    Field("ns_spacing", 0.025, "Size of one grid cell. Halving it shows more detail and needs about eight times as many "
          "cells.", "flow", unit="m", when=NS,
          source="Fixed CFD (computational fluid dynamics) cell spacing; never silently coarsened to meet a budget."),
    Field("ns_max_cells", 300000, "Most grid cells a run may use. A run that needs more stops with an error; raise this "
          "or ns_spacing.", "flow", when=NS, source="Hard total CFD cell budget; fail explicitly when exceeded."),
    Field("ns_backend", "native", "What computes the flow. native: fast code on the processor. cuda: an NVIDIA graphics "
          "card, faster on large grids. opencl: any graphics card, less precise. numpy: slow, for comparison.", "flow",
          ("native", "cuda", "opencl", "numpy"), when=NS,
          source="native: compiled FP64 (64-bit) CPU kernels; cuda: the same kernels in FP64 on the card, needs CuPy, "
          "with sizes and speeds in docs/dev/performance.md; opencl: explicit FP32 (32-bit) GPU operators with FP64 solid "
          "dynamics; numpy: reference."),
    Field("ns_threads", 1, "Processor threads for the flow. More is not always faster, so time it first.", "flow",
          when=all_(NS, neq("ns_backend", "cuda")),
          source="CPU worker threads for native CFD stencils; benchmark more threads before selecting them."),
    Field("ns_wake_length", 0.6, "How far below each rotor the grid reaches. Raise it when the run warns that the wake "
          "leaves the grid.", "flow", unit="m", when=NS,
          source="Downstream CFD extent beyond each rotor; verify boundary speed and enlarge for wake convergence."),
    Field("ns_adaptive_domain", True, "Let the grid grow with the wake. ns_max_cells still limits it.", "flow",
          level="expert", when=NS,
          source="Retain and expand around wake above ns_boundary_speed; explicit cell budget still applies."),
    Field("ns_farfield_ratio", 1, "Use larger cells away from the modules: 2, 4 or 8 times ns_spacing. 1 uses the same "
          "cells everywhere. Higher is faster.", "flow", type=int, level="expert", when=NS,
          source="Outer Navier–Stokes spacing / ns_spacing: 1 uniform; 2,4,8 use a conservative-flux nested fine patch "
          "around modules."),
    Field("ns_padding", 0.15, "Extra grid above and around the modules.", "flow", unit="m", level="expert", when=NS,
          source="Upstream and lateral CFD padding around modules and their wakes."),
    Field("ns_boundary_speed", 0.5, "Air speed at the edge of the grid that counts as too much. The run then warns that "
          "the grid is too small.", "flow", unit="m/s", level="expert", when=NS,
          source="Warn when disturbance at an open CFD boundary exceeds this; increase domain extent."),
    Field("ns_cfl", 1.0, "How many cells the air may cross in one time step. Lower is more accurate and slower.",
          "flow", level="expert", when=NS,
          source="Maximum advective travel in cells per CFD substep (the CFL, Courant-Friedrichs-Lewy, number)."),
    Field("ns_max_substeps", 16, "Most time steps the flow may take per physics step. A run that needs more stops with "
          "an error.", "flow", level="expert", when=NS,
          source="Maximum CFD accuracy substeps per physics tick; exceeding the CFL budget (ns_cfl) is an error."),
    Field("ns_timestep", "checked", "How the time step is chosen. checked: plan it, check it and retry if it was too "
          "long. conservative: always a safe, shorter one.", "flow", ("checked", "conservative"), level="expert",
          when=NS,
          source="checked: plan substeps and verify actual CFL, retrying if necessary. conservative: original "
          "acceleration bound."),
    Field("ns_fft_threads", 1, "Processor threads for the pressure part of the flow, counted apart from ns_threads.",
          "flow", level="expert", when=all_(NS, neq("ns_backend", "cuda")),
          source="CPU workers for direct pressure transforms, separately from native stencil workers."),
    Field("ns_farfield_backend", "same", "What computes the outer grid. same: as ns_backend. native: the processor, "
          "which helps when a graphics card computes the inner one.", "flow", ("same", "native"), level="expert",
          when=all_(NS, neq("ns_farfield_ratio", 1), neq("ns_backend", "cuda")),
          source="Nested outer grid solver: same as ns_backend, or explicit FP64 native CPU (useful for small outer "
          "grids with an OpenCL fine patch)."),
    Field("ns_regrid_ratio", 2.0, "Shrink the grid only when it is more than this many times larger than needed. Higher "
          "resizes it less often.", "flow", level="expert", when=NS,
          source="Retain grid capacity until it exceeds this multiple of the required volume; avoids repeated "
          "grow/shrink near cell thresholds."),
    Field("ns_regrid_interval", 1.0, "Shortest time between two shrinks of the grid. It grows at once when needed.",
          "flow", unit="s", level="expert", when=NS,
          source="Minimum interval between domain shrinks; required growth is immediate."),
    Field("ns_regrid_block", 4, "Number of cells the grid grows by at a time. 1 adds only what is needed.", "flow",
          type=int, level="expert", when=NS,
          source="Grow outer-grid capacity in blocks of this many cells to amortize allocation/remapping; 1 disables "
          "reserve capacity."),
    Field("air_viscosity", 1.5e-5, "How thick the air is (kinematic viscosity).", "flow", unit="m^2/s", level="expert",
          when=NS),

    # ================================================================ recording
    Field("layers", ["all"], "What the replay of a run keeps. " + SELECT.replace("none", "none (write nothing)") + "Names: "
          + ", ".join(LAYERS) + ". It never changes the flight.", "recording", type=str,
          source="Written into output_folder as replay.json + replay.bin (viz/export.py); task: replay shows them. "
          "Examples: rotors,flow or -smoke,-flow. core (time, true pose, setpoints) is always recorded when anything "
          "is. Layers a run cannot provide are skipped with a note (estimate and sensors need onboard sensing; power "
          "needs Crazyflie actuators; smoke and flow need an air model). physics_benchmark runs, and the runs of "
          "scorecard/ablation/gate ensembles, record nothing unless layers is set explicitly. With several engines, one "
          "folder per backend under output_folder. Visual only: never changes the physics (docs/dev/viewer.md)."),
    Field("save_log", False, "Save the flight log (positions, speeds, targets) as a NumPy file.", "recording",
          source="A .npy file in output_folder."),
    Field("replay_rate", 30, "Pictures per second of simulated time in the replay. It must divide freq.", "recording",
          unit="Hz", when=RECORDS, source="Replay frame rate."),
    Field("log_rate", 48, "Samples per second of the flight log and of its plots.", "recording", unit="Hz",
          level="expert", when=any_(on("save_log"), on("plot")),
          source="Flight log sample rate (used by plot and save_log); freq must be a multiple of it."),
    Field("smoke_flow", "aero", "Which air carries the drawn smoke. aero: the air the physics uses. jet: a simple jet "
          "under each rotor, for models without an air field.", "recording", ("aero", "jet"), level="expert",
          when=any_(RECORDS, on("gui")),
          source="aero: the realism layer's air velocity (Aero.velocity_at: jets and wind, the air the physics uses "
          "when available). jet: a stand-alone rotor-jet field from the rotor thrusts (Kiran 2025 centreline law, "
          "viz/smoke.py), visual only."),
    Field("smoke_rate", 1500.0, "Amount of smoke each rotor lets out for every newton of thrust. Only for looks.",
          "recording", unit="1/(N s)", level="expert", when=any_(RECORDS, on("gui")),
          source="Wake smoke (plume: smoke or air, replay layer smoke): tracers released per second per newton of rotor "
          "thrust, lowered for every rotor alike when smoke_max would not hold smoke_life s of smoke. Visual only "
          "(viz/smoke.py)."),
    Field("smoke_life", 0.8, "Time before a puff of smoke disappears.", "recording", unit="s", level="expert",
          when=any_(RECORDS, on("gui")), source="Lifetime of a smoke tracer."),
    Field("smoke_max", 1500, "Most smoke particles drawn at once. Fewer makes smaller replays.", "recording",
          level="expert", when=any_(RECORDS, on("gui")),
          source="Smoke tracers in flight at most, live and in each replay frame."),
    Field("arrow_length", 0.06, "Length of a thrust arrow while hovering.", "recording", unit="m", level="expert",
          when=any_(RECORDS, on("gui")),
          source="Rotor-thrust arrow at hover thrust (a quarter of its module's weight) of a Crazyflie. The arrows of a larger drone are longer "
          "by its size."),
    Field("aero_arrow_length", 0.1, "Length of an air-force arrow for a force of 10 % of the module's weight.",
          "recording", unit="m", level="expert", when=any_(RECORDS, on("gui")), source="Of a Crazyflie, and longer for a larger drone like arrow_length."),

    # ================================================================ viewer
    Field("gui", False, "Watch the flight live in the simulator's own window. It then runs in real time.", "viewer",
          level="essential", source="Not with sim: isaac or cluster: true, which have no window."),
    Field("live_plot", False, "Open a window that plots height, horizontal error and tilt while the run flies.",
          "viewer", source="Height, horizontal error and tilt of each assembly, against their targets."),
    Field("plot", False, "Plot the whole flight at the end. The run waits until you close the window.", "viewer",
          source="Plots the flight log."),
    Field("plume", "auto", "Air drawn in the live window. smoke, forces (arrows) or air (both). dw, gnd and drag draw "
          "lines of equal force for the simple air models. auto picks what the air model can show.", "viewer",
          ("auto", "off", "air", "smoke", "forces", "dw", "gnd", "drag", "all"), when=on("gui"),
          source="Live aero overlay. smoke: wake tracers coloured by air speed; forces: rotor-thrust arrows and each "
          "module's aero-force arrow; air: both (viz/overlay.py). Isolines of equal force (viz/plume.py): dw "
          "(downwash), gnd (ground effect), drag, all. auto: air for a sampled air field, forces otherwise, off "
          "without gui. Bare --plume means air."),
    Field("record", False, "Save a video with the simulator's own recorder. The replay viewer usually makes better "
          "ones.", "viewer",
          source="Into output_folder. PyBullet: mp4, needs gui; MuJoCo: PNG frames. replay_video renders a video "
          "from a replay."),
    Field("live_plot_rate", 5.0, "Updates of the live plot per second of simulated time.", "viewer", unit="Hz",
          level="expert", when=on("live_plot")),
    Field("plume_rate", 30.0, "Updates of the drawn air per second of simulated time.", "viewer", unit="Hz",
          level="expert", when=on("gui"),
          source="Redraw rate of the live overlay (isolines, smoke, arrows); the smoke is advected at this rate."),
    Field("plume_levels", [0.02, 0.1, 0.5], "Forces at which lines are drawn, as shares of a module's weight, weakest "
          "first.", "viewer", level="expert", when=all_(on("gui"), isin("plume", "dw", "gnd", "drag", "all")),
          source="Isoline levels, multiples of one module's weight W."),

    # ================================================================ replay
    Field("replay_dir", ["results"], "Folder to open in the viewer. A folder that holds many runs opens the story and the "
          "gallery. Two folders play side by side.", "replay", type=str, when=REPLAY,
          source="Replay folder(s) written by a run (layers); two are shown on one clock (e.g. realism: ideal and "
          "full); runs are found at any depth (docs/dev/viewer.md)."),
    Field("replay_port", 8765, "Port of the viewer on this computer. Change it when the port is already in use.",
          "replay", when=REPLAY, source="Port on localhost."),
    Field("simulate_dir", "results/simulate", "Folder for the runs started from the Fly page.", "replay",
          level="expert", when=REPLAY,
          source="Where runs launched from the replay server's Fly page are written, one folder per run "
          "(scenario.yaml + replay + summary.json + stdout.log); the gallery shows them too."),
    Field("replay_video", None, "Save the replay as this MP4 video instead of opening the viewer. null: open the viewer.",
          "replay", type=str, nullable=True, when=REPLAY,
          source="replay_video_size x replay_video_scale pixels, 30 frames per second, headless Chromium + ffmpeg."),
    Field("replay_video_speed", 1.0, "Playback speed of the video. 0.5 is half speed.", "replay",
          when=all_(REPLAY, is_set("replay_video"))),
    Field("replay_video_panel", True, "Show the plots and the layer list in the video. Off, the 3-D view fills the "
          "picture.", "replay", when=all_(REPLAY, is_set("replay_video")),
          source="The plot column and the layer legend (viewer URL: charts=0&panel=0)."),
    Field("replay_show", [], "What to draw in the viewer and the video, for example bodies,thrust,smoke. [] draws the "
          "usual set.", "replay", type=str, when=REPLAY,
          source="The viewer's layers= list: bodies, target, est, thrust, speed, rforce, air, total, weld, smoke, "
          "slice, ground, arrows, strain, sensors, power; a layer name turns on all its views. [] = the viewer's "
          "defaults (bodies, slice, thrust, strain)."),
    Field("replay_video_size", [1920, 1080], "Width and height of the video page.", "replay", level="expert",
          when=all_(REPLAY, is_set("replay_video")),
          source="In CSS pixels (the layout the viewer sees)."),
    Field("replay_video_scale", 1, "Sharpness of the video. 2 doubles its width and height in pixels, with sharper text, "
          "and takes about four times as long.", "replay", level="expert",
          when=all_(REPLAY, is_set("replay_video")),
          source="Video pixels per CSS pixel (device scale factor); 2 renders every frame at twice the size for sharp "
          "lines and text (about 4x slower)."),

    # ================================================================ experiments
    # tasks/testbench.py, scorecard.py, ablation.py, gate.py; evidence/ensemble.py. extra evidence=True: these fields steer the study
    # itself and are never forwarded to, or recorded as, a flight's setting.
    Field("engines", ["mujoco", "pybullet", "isaac"], "Physics engines every flight of the gate, the scorecard, "
          "real_flights and the test of a drone runs on. One that is not installed is reported as not run.", "experiments", type=str,
          choices=("mujoco", "pybullet", "isaac"), when=any_(JUDGED, FLIGHTS, DRONE), extra={"evidence": True}),
    Field("seeds", [0, 1, 2], "Random seeds every flight of the gate, the scorecard and the test of a drone repeats with. More seeds "
          "give a surer answer and take longer.", "experiments", type=int, when=any_(JUDGED, DRONE),
          extra={"evidence": True},
          source="Only the first one flies when nothing in the run is random (realism: ideal). Setting seed alone flies "
          "that seed."),
    Field("drone_test", "all", "What task: drone does after it has listed the numbers of a drone. none: nothing. flights: a hover, and "
          "two of them dock. all: also dock with one uncertain number changed at a time, to find the one that is worth measuring.",
          "experiments", ("none", "flights", "all"), when=DRONE, extra={"evidence": True}, source="docs/drones.md"),
    Field("testbench_accept", False, "Make this version the accepted one, which later versions are compared with. It needs a "
          "complete run on every engine.", "experiments", when=TESTBENCH, extra={"evidence": True},
          source="Writes docs/dev/realism/accepted.json. Commit it with the change that moved the numbers."),
    Field("gate_scenarios", ["scenarios/*/*.yaml"], "Scenario files the gate flies. * matches any name.",
          "experiments", type=str, when=GATE, extra={"evidence": True},
          source="Glob patterns (** allowed); masters, box/path.yaml and the physics/, realism/, showcase/ and experiments/ files "
          "are always left out."),
    Field("gate_variants", ["base", "circle", "fail"], "Missions the gate flies for every layout. base: the file as it "
          "is. circle: with the circle. fail: with the failure.", "experiments", type=str,
          choices=("base", "circle", "fail"), when=GATE, extra={"evidence": True},
          source="Variants every layout file (scenarios/<cage>/<layout>.yaml) runs: circle with circle: true, fail with "
          "failure: true; world/ and hover/ files run once."),
    Field("scorecard_only", [], "Names of the scorecard entries to run. [] runs all of them.", "experiments", type=str,
          when=SCORECARD, extra={"evidence": True}),
    Field("batch_flights", 100, "How many flights: the seeds from `seed` on, or as many steps of `batch_vary`.", "experiments", type=int, when=BATCH,
          source="All of them fly at once, as many as fit into the memory. 100 flights place a share of 95 % within about 5 points, "
          "1000 within 1.5 (Wilson's interval)."),
    Field("batch_vary", None, "A setting that changes from flight to flight, such as wind_sigma: how much can it take? null: only chance makes them differ.",
          "experiments", type=str, nullable=True, when=BATCH, source="modular_uav/config/vary.py says which settings can. All flights keep the structure and the mission."),
    Field("batch_values", [], "The values it takes. Two numbers: evenly from the first to the second. Words, or more than two numbers: each of them in as many flights.",
          "experiments", type=str, when=BATCH, source="A setting with three numbers, such as wind_mean, has its two ends one after the other: six numbers."),
    Field("batch_chance", True, "Other noise, other gusts and other small differences between the modules in every flight. false: all flights are alike, except for batch_vary.",
          "experiments", when=BATCH, source="Off, one flight tells more about the setting and nothing about how often it holds."),
    Field("batch_record", 64, "How many of the flights are recorded, so that the pages can lay them over each other: the first ones, 4 to 1024. 0: none.",
          "experiments", type=int, when=BATCH, source="modular_uav/viz/many.py. 16 bytes per module and picture, 20 pictures a second: 64 flights of nine modules "
          "over 20 s take 4 MB. More than a few dozen are hard to tell apart; the page draws 32 of them until you ask for more."),
    Field("batch_device", "auto", "Where they are computed. auto: on an NVIDIA graphics card if there is one, else on the processor.",
          "experiments", ("auto", "cuda", "cpu"), when=BATCH, source="docs/dev/batch.md. On the processor half of its cores share the flights, as far as the memory reaches."),
    Field("ablation_seeds", 8, "Number of random seeds for every case of the ablation. Use 8 or more to rank the effects; "
          "fewer is quicker.", "experiments", when=ABLATION, extra={"evidence": True},
          source="Seeds per cell (seed, seed+1, ...)."),
    Field("ablation_scenarios", ["scenarios/hover/tetra.yaml", "scenarios/realism/stacked_pair.yaml",
                                 "scenarios/tetra/4.yaml", "scenarios/box/3x3.yaml:fail",
                                 "scenarios/dodeca/quad.yaml:circle"],
          "Scenario files the ablation flies in every case. `:fail` or `:circle` behind a file adds a failure or a circle to its mission.", "experiments", type=str,
          when=ABLATION, extra={"evidence": True},
          source="Flown in every cell (a missing file is skipped with a note)."),
    Field("ablation_backend", "mujoco", "Physics engine of the ablation.", "experiments",
          ("mujoco", "pybullet", "isaac"), when=ABLATION, extra={"evidence": True}),
    Field("ensemble_reuse", True, "Keep the results of flights whose settings and code have not changed, and fly only the "
          "rest.", "experiments", when=ENSEMBLE, extra={"evidence": True},
          source="gate, scorecard and ablation."),
    Field("ensemble_workers", None, "Most flights to run at the same time. null: as many as the processor and the memory "
          "allow.", "experiments", type=int, nullable=True, when=any_(ENSEMBLE, FLIGHTS), extra={"evidence": True},
          source="null = min(hardware threads, MemAvailable / measured per-run peak RSS (resident memory)); a number "
          "caps that (the memory rule still holds)."),
    Field("ensemble_limit", 10.0, "Longest time a gate, scorecard, test bench or ablation may take on this computer. When "
          "the flights still to fly would take longer, it stops before the first one and names the cluster command. null: "
          "no limit.", "experiments", type=float, nullable=True, unit="min", when=ENSEMBLE, extra={"evidence": True},
          source="Estimated from a typical flight and the number of flights that fit at the same time. Not on the cluster."),
    Field("ensemble_timeout", 1800.0, "Longest real time one flight may take. A flight that takes longer is stopped and "
          "counts as failed.", "experiments", unit="s", level="expert", when=ENSEMBLE, extra={"evidence": True},
          source="Wall-clock limit per run in an ensemble."),
    Field("ensemble_peak_rss_mb", None, "Memory one flight needs. null: measure it on the first flight.", "experiments",
          type=float, nullable=True, unit="MB", level="expert", when=ENSEMBLE, extra={"evidence": True},
          source="Per-run peak memory (RSS, resident memory) used to size ensembles. The first run is flown alone as a "
          "probe (/proc VmHWM and wait4)."),
    Field("ensemble_mem_reserve_mb", 256.0, "Memory to leave free for other programs. Raise it if the computer slows "
          "down during a study.", "experiments", unit="MB", level="expert", when=ENSEMBLE, extra={"evidence": True},
          source="Part of MemAvailable an ensemble never plans to use (headroom for the desktop)."),
    Field("scorecard_entries", [], "The comparisons with published measurements, one block each. [] uses those in "
          "scenarios/realism/scorecard.yaml.", "experiments", type=dict, is_list=True, level="expert", when=SCORECARD,
          extra={"evidence": True},
          source="Scorecard registry: one mapping per virtual experiment (name, kind bench|flight, call or "
          "scenario/overrides/metric, target, band, unit, source, real_test)."),

    Field("flights_folder", "results/real_flights", "Folder for the recorded flights. Missing files are downloaded into "
          "it once, about 45 MB.", "experiments", type=str, level="expert", when=FLIGHTS, extra={"evidence": True},
          source="Fetched from fixed commits and checked (evidence/recordings.py). Keep it inside results/, which git "
          "ignores: the recordings have no licence that would allow passing them on."),
    Field("flights_horizon", 0.5, "How far ahead the simulator predicts a recorded flight.", "experiments", unit="s",
          level="expert", when=FLIGHTS, extra={"evidence": True},
          source="Horizon of the benchmark (Busetto 2025, arXiv 2512.14450)."),
    Field("flights_stride", 1, "Start a prediction at every n-th sample of a recorded flight. Larger is faster and a "
          "little less exact. 1 is needed to compare with the published table.", "experiments", level="expert",
          when=FLIGHTS, extra={"evidence": True},
          source="1 gives all 19,347 windows of the benchmark's test flights. A case can have its own, larger one."),
    Field("flights_cases", [], "The variants of the simulator that are compared with the recorded flights, one block "
          "each. [] uses those in scenarios/realism/real_flights.yaml.", "experiments", type=dict, is_list=True,
          level="expert", when=FLIGHTS, extra={"evidence": True},
          source="One mapping per case: name, group, about, set {setting: value}, fit [settings read from the training "
          "flights], attitude simulated|held|recorded, commands true|false, stride (tasks/real_flights.py)."),

    # ================================================================ benchmark
    Field("physics_benchmark_duration", 10.0, "Simulated time that is measured.", "benchmark", unit="s",
          level="expert", when=BENCHMARK,
          source="Measured assembled closed-loop hover; includes control and all physics."),
    Field("physics_benchmark_warmup", 2.0, "Simulated time flown before the measurement starts.", "benchmark", unit="s",
          level="expert", when=BENCHMARK,
          source="Untimed assembled closed-loop hover before physics_benchmark timing."),
    Field("physics_benchmark_profile", False, "Also save which functions take the time, measured over one second.",
          "benchmark", level="expert", when=BENCHMARK,
          source="After timing, save a separate one-second cProfile capture."),

    # ================================================================ ros2
    Field("ros2_rate", 48, "How often the simulator sends states and reads commands. freq must be a multiple of it.",
          "ros2", unit="Hz", per_mission=True, when=ROS2,
          source="Hz of simulated time, how often states go out and setpoints come in. The modules hold a setpoint until "
          "the next one, as the Crazyflie firmware does."),
    Field("ros2_lockstep", True, "Wait for the outside program at every step, so a run repeats exactly. Off, the "
          "simulator keeps real time and uses the latest command, as a real drone does.", "ros2", per_mission=True,
          when=ROS2, source="Waits at every tick for the setpoints that answer it. false: keep pace with the wall clock "
          "and fly the latest setpoints."),
    Field("ros2_timeout", 30.0, "Real time without a command for some module before the run stops with an error.",
          "ros2", unit="s", per_mission=True, when=ROS2, source="Wall time without a setpoint."),
]

BY_NAME = {f.name: f for f in FIELDS}
assert len(BY_NAME) == len(FIELDS), "duplicate field name"
for _f in FIELDS:
    assert _f.group in GROUPS and _f.level in LEVELS, _f.name
    assert set(_f.cages) <= set(CAGE_LAYOUTS), _f.name
    assert not _f.when or rule_fields(_f.when) <= set(BY_NAME), _f.name
