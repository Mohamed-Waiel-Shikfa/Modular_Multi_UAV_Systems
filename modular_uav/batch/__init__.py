"""Every model of the physics as kernels, for one flight on a processor or for thousands on a graphics card.

A table holds F flights with M modules in all. The flights may differ in structure, settings and seed; they share the
clock. Tables have one row per flight, module, rotor, node or latch, and a flight owns a run of consecutive rows, so
mixed structures cost no more than equal ones.

    tables.py     types, and the tables that every model reads
    noise.py      random numbers, the same for a seed on every machine
    motors.py     commands -> rotor speeds, battery, imbalance
    air.py        wind, jets and ground -> thrust and drag
    sensors.py    IMU and positioning -> what each module believes
    cages.py      bending cages and the drag on their rods
    joints.py     contacts and latches, solved together
    stiff.py      the fitted air of `realism: ideal`, rods that do not bend, compliant welds
    build.py      from the plans of the models (modular_uav/physics, modular_uav/sensing) to these tables
    physics.py    the order of a step: everything above, for whoever moves the modules then

Only for many missions at once, which fly without Python between their steps:

    bodies.py, engine.py       motion of free bodies, and of welded ones with MuJoCo Warp
    control.py, mission.py     controllers, phases of the mission, the way home
    batch.py                   all of it together
"""
