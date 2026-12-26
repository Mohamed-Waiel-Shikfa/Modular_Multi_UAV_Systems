# The research problem

Terms are explained in the [glossary](glossary.md), and cited papers are in the [references](references.md).

## Question

A heavy, irregular payload has to move along a given motion, and no single drone can lift it. Which structure of small drones can carry it, and how do the drones assemble into that structure in the air?

Earlier modular drones were assembled by hand on the ground, or docked identical modules into flat structures (Saldaña et al. 2018, Gandhi et al. 2020). The Dodecacopter (Garanger et al. 2026) showed what three-dimensional structures can do, assembled before flight. The question here is whether such structures, with modules of one or several sizes, can be built in the air.

This repository covers the second half of the question in simulation: docking caged drone modules in flight and flying the result as one vehicle.

## The pipeline

Seven stages turn a task into a flying structure.

| Stage | Question | In this repository |
|---|---|---|
| 1. Task | What is the payload, and how must it move? | not yet |
| 2. Attach | Where can the structure grip it? | not yet |
| 3. Wrench | What force and moment must the attachment produce? | not yet |
| 4. Shape | Which structure of modules can supply that wrench? | not yet |
| 5. Allocate | Which module fills which slot? | not yet |
| 6. Assemble | How do the modules approach and dock? | `modular_uav/dock/mission.py` |
| 7. Fly | How is the assembled structure controlled? | `modular_uav/control/` |

Downwash, energy, collisions and structural strength constrain every stage. A shape chosen at stage 4 must still hold at stages 6 and 7, so planning and execution are one problem.

## Formulation

Given a payload O = (m, I, ∂O) (mass, inertia, surface), a motion ξ(t), and N modules with thrust limit ū and battery E, choose

- attachment points P ⊂ ∂O,
- a structure C,
- an assignment σ of modules to slots,
- a docking order π,
- trajectories x(t) and thrusts u(t),

that minimise J = time + energy, subject to

| Constraint | Meaning |
|---|---|
| R(O, ξ) ⊆ A(C, P) | The structure can produce every wrench the task needs. A = {B u : 0 ≤ u ≤ ū}, where B maps rotor thrusts to a wrench on the payload. |
| flyable(C, π) | Every partial structure on the way can fly. |
| collision-free(x) | No module hits another. |
| loads(C, x) ≤ limits | Downwash and connector loads stay safe. |
| energy(u) ≤ E | The batteries last. |

Discrete choices (sets, orders, counts) are coupled to continuous ones (trajectories, thrusts), and each choice changes what the others can do. Searching all of them together grows combinatorially with the number of modules. So the problem is split along the seven stages, and each stage's answer is checked against the stages after it.

## Fidelity levels

Each part of the code states its level, so results at different levels are never compared by mistake.

- **L0, idealised.** Box payload, hand-picked attachment points, a fixed library of shapes, docking that snaps within a few centimetres, ideal thrust and no downwash.
- **L1, simple physics.** Forces from Newton–Euler along the motion, a wrench check in the shape search, optimal assignment, and docking and flight with fitted or measured models of the air, motors and sensors.
- **L2, state of the art per stage.** In-flight mass estimation, configuration optimisation, coalition formation with energy, docking with learnt downwash, robust control.

## Where it stands

Under `realism: ideal` every docking scenario passes. Under `realism: full` most flat and pyramidal structures dock ([counts](reproduce.md#results)), and two families fail: tall stacks of dodecahedra, and tilings that mix modules whose masses differ twelvefold or more. With the jets between modules switched off, every one of these structures docks and flies its mission. The stacks then pass every check, and the tilings miss one each: two leave the circle by a few centimetres too much, and two hold one module a few centimetres off its place ([details](dev/realism/control.md#structures-that-fail-with-every-seed)). So the next step is a docking order and approach paths that avoid the jets, first with exact poses and then with onboard estimates.
