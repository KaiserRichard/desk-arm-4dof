# Desk Arm 4-DOF

This simulated desk arm uses base yaw, shoulder and elbow pitch, and wrist pitch to pick and place objects on a tabletop. The project connects a MuJoCo arm model and actuator sizing study to trajectory control, MoveIt 2 planning, a Simscape Multibody twin, portable C firmware, and an offline cell with simulated camera perception and fault handling. It is design and simulation work only; no physical arm was validated.

## Gallery

![The MuJoCo arm model in home and reach poses, front, side and 3/4 views](media/arm4-model-sheet.png)

[Watch the simulated pick-and-place cycle (MP4)](media/pick-place.mp4)

![Pick-and-place sequence in simulation](media/pick-place-frames.png)

| Design and tracking | Fault handling |
|---|---|
| ![Computed design torque by joint](media/design-torque.png) | ![Simulated motion after a fault, with and without brakes](media/fault-motion.svg) |
| ![Cartesian line tracking in MuJoCo](media/line-tracking.png) | ![Simulated payload interlock behavior](media/payload-interlock.svg) |
| ![Simscape and MuJoCo closed-loop tracking comparison](media/simscape-tracking.png) | |

## Parts and tests

Run commands from the listed directory. Python checks require an existing environment with pytest, NumPy and MuJoCo.

| Part | What it covers | Checks and replay |
|---|---|---|
| [`model/`](model/) | Kinematics, dynamics and actuator sizing | `python -m arm4.model --check` and `python -m pytest -q` |
| [`trajectories/`](trajectories/) | Joint and Cartesian references; computed torque vs. PD | `PYTHONPATH=../model python -m pytest -q`; prepare the input below first |
| [`moveit/`](moveit/) | ROS 2 Humble mock execution and lifecycle workaround | Source snapshot only; the original checks used `colcon build`, `colcon test` and `colcon test-result --verbose` |
| [`simscape/`](simscape/) | Simscape twin builder and static and dynamic comparisons | `run_arm4` in MATLAB rebuilds the models and runs the comparisons; linearisation also needs Simulink Control Design and Control System Toolbox |
| [`firmware/`](firmware/) | Portable C core, simulated host link and target build sources | Historical CTest and firmware-in-the-loop (FIL) runs; not self-contained without the upstream driver and notice |
| [`safety/`](safety/) | Controlled-stop, watchdog and brake-model changes | Historical CTest and FIL checks; replay requires the baseline firmware and pinned upstream checkout |
| [`cell/perception/`](cell/perception/) | Simulated camera, grasp planning and payload interlock | Historical project pytest suite; this source snapshot does not include the full qualification setup |
| [`cell/offline/`](cell/offline/) | Offline cell and trajectory adapter study | Historical pytest, native CTest and FIL campaign; frozen inputs and native replay builds are not bundled |

From `trajectories/`, make the shared torque summary available at the path expected by the source (POSIX shell):

```bash
mkdir -p inputs/a1/results
ln -s ../../../../model/arm4/results/torque_summary.csv inputs/a1/results/torque_summary.csv
PYTHONPATH=../model python -m pytest -q
```

## Status and known issues

- The arm model, trajectory control and Simscape comparisons passed their reported checks. The actuator screen did not identify a catalog option that met every joint's full-speed requirement.
- The MoveIt 2 launch test timed out and MoveGroup could segfault on teardown. The process-local workaround kept the plugin library mapped; the verified run passed 20/20 simulated cycles and 100/100 legs, and the rerun suite passed all 18 tests. This does not establish that the stock lifecycle issue is fixed upstream.
- Baseline firmware and modeled fault handling passed their reported FIL gates. The unbraked full-reach stop is an expected negative; simulated brake behavior does not verify a physical brake or prevent gravity-driven motion in hardware.
- Perception passed the reported simulation qualification, but native execution and physical qualification were **NOT RUN**.
- The offline cell is **BLOCKED**: the braked wrist-push case exceeded the hard joint limit by `0.029751 mrad` despite `399/400` nominal cycles passing. The adapter is also **BLOCKED**: `0/100` traced paths converted under the required tolerances. Live transport and hardware were not verified.

See [Results](docs/RESULTS.md) for individual gates and [Credits](CREDITS.md) for attribution. Built with AI coding assistants (OpenAI Codex, Google Antigravity, Anthropic Claude) under the owner's direction.
