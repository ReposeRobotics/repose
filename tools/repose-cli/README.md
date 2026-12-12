# Repose CLI

Create a Rust robot application from the [Repose bridges template](https://github.com/ReposeRobotics/repose-bridges/tree/master/templates/robot-app).
The default project simulates a five-joint SO-ARM100 on Linux or macOS.
Use Rust 1.98 or newer, Git and Python 3 with venv and pip.

```sh
cargo install repose-cli
repose new my_robot
cd my_robot
cargo run -- --viewer
```

On a server, use `cargo run` for a headless simulation. The first run installs
MuJoCo and NumPy in the project's `.venv`. Edit `src/program.rs` to change the
motion and run the project again.

The standard profiles use Git and the built-in Liquid renderer. For custom
template hooks or a missing Git executable, the CLI uses `cargo-generate`.
If needed, it builds a temporary copy for that invocation.

Run `repose new --help` for the template branch and robot profile options.
The `ur5e` and `igus_rebel` profiles can move physical hardware. Check the
controller address in `copperconfig.ron` before starting either profile.

[Getting started](https://getrepose.dev/get-started)
