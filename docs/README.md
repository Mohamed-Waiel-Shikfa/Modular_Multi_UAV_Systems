# Documentation

**Run the simulator**

1. [start.md](start.md): install, first run, what you see.
2. [scenarios.md](scenarios.md): which scenarios exist and how to change a setting.
3. [realism.md](realism.md): what `realism: full` and `realism: ideal` mean.
4. [drones.md](drones.md): choose another drone, or describe your own.
5. [results.md](results.md): outputs, the pages in the browser, what is measured, videos.
6. [experiments.md](experiments.md): studies made of many flights, such as the gate, the scorecard and the ablation.
7. [cluster.md](cluster.md): fly a run on a Slurm cluster, with Isaac Sim or any engine.
8. [ros2.md](ros2.md): fly the modules from your own ROS 2 nodes.

[Eleven short videos](https://www.youtube.com/playlist?list=PLcHBy053XOzo) show how to use the simulator, and how its models work.

**Understand the research**

- [research.md](research.md): the problem, its formulation, and where the work stands.
- [reproduce.md](reproduce.md): the results, and the command behind each.
- [glossary.md](glossary.md) and [references.md](references.md): the terms, and the published work this project builds on.
- The Writing page (`python simulate.py --task replay`): the reports, posters and talks about the project.

**Change the code**

- [dev/](dev/README.md): architecture, engines, docking, the physics models and their evidence.
- Every setting, searchable, with where its value comes from: the Settings page (`python simulate.py --task replay`), or `--help` in the terminal.
- [CONTRIBUTING.md](../CONTRIBUTING.md): what a change has to meet.
