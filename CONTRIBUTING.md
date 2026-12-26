# Contributing

Problems, questions and changes are welcome. One person looks after this project, so an answer can take some days.

## Report a problem

Open an [issue](https://github.com/Mohamed-Waiel-Shikfa/Modular_Multi_UAV_Systems/issues) and choose **Bug**. Give the exact command, what it printed, and what you expected. When something does not install or start, add your operating system and the output of `pip freeze`.

If a flight looks wrong, add the file `scenario.yaml` from its folder in `results/`. It holds every setting, so anybody can fly the same again.

## Ask a question

Open an issue and choose **Question or idea**. The [documentation](docs/README.md) and `python simulate.py --help WORD` answer many of them.

## Suggest a change

For anything larger than a small fix, open an issue first, so that nobody works in vain.

1. Fork the repository and make a branch.
2. Install the tools and run the tests. Those that need an engine or a graphics card that is not there are skipped.

   ```bash
   pip install -r requirements.txt ruff
   python -m pytest tests/test_config.py       # one file, while you work
   python -m pytest -n 4                       # everything, once at the end
   ruff check .
   ```

3. Open a pull request. Say what changes and how you checked it: the command and its result.

[docs/dev/architecture.md](docs/dev/architecture.md) shows how the code is built, and [where each kind of change goes](docs/dev/architecture.md#add-something).

## What a change has to meet

- **Every parameter is a field** in `modular_uav/config/fields.py`, with a plain explanation, a unit and the source of its value. Mark a value *unverified* when it has no primary source. Then run `python -m modular_uav.config.master`, which writes the `master.yaml` files again.
- **Every number that describes a drone** is in its file in `modular_uav/drones/`, and nowhere else.
- **A new experiment is a scenario file.** `simulate.py` stays the only entry point. The file starts with a comment that says what it flies and how to start it.
- **Physics code states** its units, its frames and its fidelity level ([L0, L1 or L2](docs/research.md#fidelity-levels)).
- **A change that can move a flight or a measurement** runs the [test bench](docs/experiments.md#test-bench) and shows its table in the pull request. If the change is meant to move them, it brings the new `docs/dev/realism/accepted.json` along.
- **`tests/test_ideal_regression.py` fails when flights with ideal physics move.** If that is what you wanted, record them again with `REALISM_RECORD=1` and say so in the changelog.
- **The documents change with the code,** in the same pull request: `docs/` for users, `docs/dev/` for the design, and `CHANGELOG.md` for what a user notices. `tests/test_docs.py` checks every command, file, setting and link in them.
- **A test that measures time** gets the mark `@pytest.mark.timing`, so that it runs alone.

What you contribute is published under the [MIT licence](LICENSE) of this repository.
