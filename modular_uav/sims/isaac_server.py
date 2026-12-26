"""The physics of Isaac Sim (PhysX) as a small server, in its own process. isaac_sim.py starts it and talks to it.

Isaac Sim 5.1 needs Python 3.11 and numpy 1, and this package needs Python 3.12 and numpy 2, so this file runs
under Isaac Sim's own Python and imports nothing from modular_uav: everything it needs comes through the pipe.
Only the physics extensions are started, without a renderer, so it also runs on GPUs that cannot draw (H200).

    argument                  a folder for Kit's caches and logs
    stdin, first line         the world as JSON (isaac_sim.world)
    stdout, first line        {"mass": [N], "inertia": [N, 3], "damping": [N, 2]}: what PhysX integrates
    then one request at a time on stdin, little-endian:
      b"s" + (N, 6) float64   world force N and torque N m about each centre of mass, then one physics step
      b"w" + int32            join weld pair n
      b"p" + int32 + 7 + 6 float64   put body i at x y z, qx qy qz qw with this world velocity (m/s, rad/s)
    every answer on stdout    (N, 13) float32: x y z, qx qy qz qw (body to world), world velocity, world body rates

Whatever Kit prints goes to stderr.
"""
import json
import os
import struct
import sys
from importlib.util import find_spec
from pathlib import Path

import numpy as np

ROOT = Path(find_spec("isaacsim").origin).parent             # found, not imported: importing it starts its launcher


def start(folder):
    """Kit with the physics extensions only: no window, no renderer, no network."""
    sys.path.insert(0, str(ROOT / "kit"))
    from kit_app import KitApp
    app = KitApp()
    settings = {"/app/enableStdoutOutput": 0, "/app/extensions/registryEnabled": 0, "/app/python/logSysStdOutput": 0,
                "/persistent/physics/numThreads": 0,          # step in this thread: a flight is a few dozen bodies
                "/physics/updateToUsd": 0, "/physics/updateVelocitiesToUsd": 0}   # the state is read as arrays
    app.startup([str(ROOT / "kit" / "apps" / "omni.app.empty.kit"), "--no-window", "--portable-root", folder,
                 "--ext-folder", str(ROOT / "exts"), "--ext-folder", str(ROOT / "extscache"),
                 "--enable", "omni.physx", "--enable", "omni.physx.tensors",
                 *(f"--{k}={v}" for k, v in settings.items())])
    return app


def build(world):
    """The world on a USD stage. Returns the stage and its weld joints, still switched off."""
    from pxr import Gf, PhysxSchema, Usd, UsdGeom, UsdPhysics
    quat = lambda q: Gf.Quatf(q[3], q[0], q[1], q[2])
    stage = Usd.Stage.CreateInMemory()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)

    scene = UsdPhysics.Scene.Define(stage, "/scene")
    scene.CreateGravityDirectionAttr((0, 0, -1))
    scene.CreateGravityMagnitudeAttr(world["gravity"])
    physx = PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim())
    physx.CreateTimeStepsPerSecondAttr(round(1 / world["dt"]))
    physx.CreateEnableGPUDynamicsAttr(False)
    physx.CreateBroadphaseTypeAttr("MBP")

    def collides(prim):
        """Contacts begin 10 mm from each surface. The cage rods are 2 mm thick and fall 2 to 8 mm per step: with PhysX's
        own, far smaller distance they meet already overlapping and are thrown apart. They still rest at distance 0."""
        UsdPhysics.CollisionAPI.Apply(prim)
        contact = PhysxSchema.PhysxCollisionAPI.Apply(prim)
        contact.CreateContactOffsetAttr(0.01)
        contact.CreateRestOffsetAttr(0)

    floor = UsdGeom.Plane.Define(stage, "/floor")
    floor.CreateAxisAttr("Z")
    collides(floor.GetPrim())

    for i, b in enumerate(world["bodies"]):
        xform = UsdGeom.Xform.Define(stage, f"/module{i}")
        xform.AddTranslateOp().Set(Gf.Vec3d(*b["pos"]))
        xform.AddOrientOp().Set(quat(b["quat"]))
        prim = xform.GetPrim()
        UsdPhysics.RigidBodyAPI.Apply(prim)
        mass = UsdPhysics.MassAPI.Apply(prim)
        mass.CreateMassAttr(b["mass"])
        mass.CreateCenterOfMassAttr((0, 0, 0))
        mass.CreateDiagonalInertiaAttr(Gf.Vec3f(*b["inertia"]))
        mass.CreatePrincipalAxesAttr(Gf.Quatf(1, 0, 0, 0))
        body = PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
        body.CreateLinearDampingAttr(0)                      # PhysX damps rotation by 0.05 /s unless told not to
        body.CreateAngularDampingAttr(0)
        body.CreateSleepThresholdAttr(0)                     # never put to sleep, never held still
        body.CreateStabilizationThresholdAttr(0)
        body.CreateSolverPositionIterationCountAttr(16)      # with 4 or 64 the reference flights move by under 0.3 mm
        body.CreateSolverVelocityIterationCountAttr(1)
        for n, s in enumerate(b["shapes"]):
            shape = getattr(UsdGeom, s["kind"]).Define(stage, f"/module{i}/shape{n}")       # Cylinder, Capsule
            shape.CreateAxisAttr("Z")
            shape.CreateRadiusAttr(s["radius"])
            shape.CreateHeightAttr(s["height"])
            shape.AddTranslateOp().Set(Gf.Vec3d(*s["pos"]))
            shape.AddOrientOp().Set(quat(s["quat"]))
            collides(shape.GetPrim())
    for i, j in world["no_contact"]:
        UsdPhysics.FilteredPairsAPI.Apply(stage.GetPrimAtPath(f"/module{i}")).CreateFilteredPairsRel().AddTarget(f"/module{j}")

    joints = []
    for n, w in enumerate(world["welds"]):
        joint = UsdPhysics.FixedJoint.Define(stage, f"/weld{n}")
        joint.CreateBody0Rel().SetTargets([f"/module{w['i']}"])
        joint.CreateBody1Rel().SetTargets([f"/module{w['j']}"])
        joint.CreateLocalPos0Attr(Gf.Vec3f(*w["pos"]))
        joint.CreateLocalRot0Attr(quat(w["quat"]))
        joint.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
        joint.CreateLocalRot1Attr(Gf.Quatf(1, 0, 0, 0))
        joint.CreateCollisionEnabledAttr(True)               # which pairs collide is no_contact's business
        joint.CreateJointEnabledAttr(False)
        joints.append(joint)
    return stage, joints


def main():
    requests, answers = os.fdopen(os.dup(0), "rb"), os.fdopen(os.dup(1), "wb")
    os.dup2(2, 1)
    world = json.loads(requests.readline())
    n, dt = len(world["bodies"]), world["dt"]
    app = start(sys.argv[1])
    import omni.physics.tensors as tensors
    from omni.physx import get_physx_simulation_interface
    from pxr import UsdUtils

    stage, joints = build(world)
    stage_id = UsdUtils.StageCache.Get().Insert(stage).ToLongInt()
    physics = get_physx_simulation_interface()
    physics.attach_stage(stage_id)
    view = tensors.create_simulation_view("numpy", stage_id)
    bodies = view.create_rigid_body_view([f"/module{i}" for i in range(n)])
    everyone, state = np.arange(n, dtype=np.uint32), np.empty((n, 13), np.float32)

    def answer():
        state[:, :7], state[:, 7:] = bodies.get_transforms().reshape(n, 7), bodies.get_velocities().reshape(n, 6)
        answers.write(state.tobytes())
        answers.flush()

    damping = [[stage.GetPrimAtPath(f"/module{i}").GetAttribute(f"physxRigidBody:{k}Damping").Get()
                for k in ("linear", "angular")] for i in range(n)]
    hello = dict(mass=bodies.get_masses().ravel().tolist(),
                 inertia=bodies.get_inertias().reshape(n, 3, 3)[:, range(3), range(3)].tolist(), damping=damping)
    answers.write(json.dumps(hello).encode() + b"\n")
    answer()
    time = 0.0
    while request := requests.read(1):
        if request == b"s":
            wrench = np.frombuffer(requests.read(48 * n)).reshape(n, 6).astype(np.float32)
            bodies.apply_forces_and_torques_at_position(wrench[:, :3].copy(), wrench[:, 3:].copy(), None, everyone, True)
            physics.simulate(dt, time)
            physics.fetch_results()
            time += dt
        elif request == b"w":
            joints[struct.unpack("<i", requests.read(4))[0]].GetJointEnabledAttr().Set(True)
            physics.flush_changes()
        elif request == b"p":
            i = struct.unpack("<i", requests.read(4))[0]
            pose = np.frombuffer(requests.read(104)).astype(np.float32)
            transforms, velocities = bodies.get_transforms().reshape(n, 7), bodies.get_velocities().reshape(n, 6)
            transforms[i], velocities[i] = pose[:7], pose[7:]
            bodies.set_transforms(transforms, everyone[i:i + 1])
            bodies.set_velocities(velocities, everyone[i:i + 1])
        answer()
    view.invalidate()
    physics.detach_stage()
    app.shutdown()


if __name__ == "__main__":
    main()
