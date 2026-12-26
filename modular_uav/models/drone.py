"""The drone that every module is built around: its constants, its rotor order and its picture, the same on every engine.

The numbers come from the settings of the chapter `drone` and of `fitted_*`, which a drone file sets (`drone`,
drones/*.yaml). Four rotors on a square; thrust kf n^2 and torque km n^2 of a rotor at n RPM.
Meshes: `modular_uav/assets/cf2`, the Crazyflie 2 of DeepMind's MuJoCo Menagerie (MIT licence, in that folder). Another
drone is drawn with the same meshes, scaled so that its propeller tips reach as far as its own.

Body frame: x forward, z up, origin at the centre of mass. Rotor speeds are in RPM here.
"""
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from modular_uav.config.fields import BY_NAME

G = 9.81                                 # m/s^2, gravity

MESH_DIR = Path(__file__).resolve().parents[1] / "assets" / "cf2"
# RGB of the seven mesh parts cf2_0.obj ... cf2_6.obj: propellers, board, pins, motors, chrome, frame, white
MESH_COLORS = [(0.792, 0.820, 0.933), (0.109, 0.184, 0.0), (0.969, 0.878, 0.6), (0.631, 0.659, 0.678),
               (0.898, 0.898, 0.898), (0.102, 0.102, 0.102), (1.0, 1.0, 1.0)]

# Rotor order and spin of the Crazyflie firmware's motors M1 ... M4: front right, back right, back left, front left. M1
# and M3 turn counter-clockwise seen from above, so their reaction torque on the body is negative
# (crazyflie-firmware, power_distribution_quadrotor.c).
CORNERS = np.array([[1, -1], [-1, -1], [-1, 1], [1, 1]])     # (4, 2), x and y
YAW_SIGN = np.array([-1.0, 1.0, -1.0, 1.0])


def constants(cfg):
    """The drone of cfg at scale 1, without a cage: mass kg, J kg m^2 (3, 3), KF N/RPM^2, KM N m/RPM^2, MAX_THRUST N per
    rotor, L and PROP_RADIUS m, ROTORS m (4, 2), BODY_RADIUS and BODY_HEIGHT m, MESH_SCALE, and the fitted air model's
    GND_EFF_COEFF, DRAG_COEFF N/(m/s)/(rad/s), DW_COEFF_1 to 3 and DW_MIN_WIDTH m (physics/air)."""
    a, b1, b0, narrowest = cfg.fitted_downwash
    reach = lambda arm, radius: arm / np.sqrt(2) + radius
    return SimpleNamespace(
        mass=cfg.drone_mass, J=np.diag(cfg.drone_inertia), KF=cfg.rotor_kf, KM=cfg.rotor_km, MAX_THRUST=cfg.rotor_max_thrust,
        L=cfg.drone_arm, PROP_RADIUS=cfg.prop_radius, ROTORS=cfg.drone_arm / np.sqrt(2) * CORNERS,
        BODY_RADIUS=cfg.body_radius, BODY_HEIGHT=cfg.body_height,
        MESH_SCALE=reach(cfg.drone_arm, cfg.prop_radius) / reach(BY_NAME["drone_arm"].default, BY_NAME["prop_radius"].default),
        GND_EFF_COEFF=cfg.fitted_ground, DRAG_COEFF=np.array(cfg.fitted_drag), DW_COEFF_1=a, DW_COEFF_2=b1, DW_COEFF_3=b0,
        DW_MIN_WIDTH=narrowest)
