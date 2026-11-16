# OMTS Application Package (`src/`)

Main Python package for the Open Machine Tending Solution (`//src:omts_app`).
Connects to a deployed Intrinsic Core solution over gRPC, loads a
typed cell YAML configuration, assembles a single Behavior Tree, and executes
the machine tending cycle via `solution.executive.run(tree)`.

## Package Structure

| Directory / File | Description |
| :--- | :--- |
| [`main.py`](main.py) | CLI entrypoint (`//src:omts_app`) and pipeline runner (`run_machine_tending_pipeline`). |
| [`core/`](core/) | Domain models (`Workpiece`, `Tray`, `WorkcellState`), enums (`SimulationMode`, `InfeedMode`), infeed strategies, and strict YAML configuration schema (`AppConfig`). |
| [`behaviors/`](behaviors/) | Composable Behavior Tree subtrees (`pick`, `load_machine`, `machining`, `unload_machine`, `return_infeed`), reusable motion primitives, and master cycle builder (`machine_tending_bt.py`). |
| [`hardware/`](hardware/) | Stateless hardware adapters wrapping SBL skills (`Robot`, `RobotiqGripper`, `DioGripper`, `DioCncMachine`, `OrbbecVision`). |
| [`grasping/`](grasping/) | Grasp planning: the `GraspPlannerInterface` contract, the planner registry, shared mesh and feasibility helpers, and the `cuboid_center`, `moveit` and simulation-only `antipodal_mesh` and `suction_mesh` planners with their skills. |
| [`skills/`](skills/) | OMTS's own hardware skills: `control_suction_gripper` turns an EOAT suction gripper's vacuum on and off. |
| [`utils/`](utils/) | Runtime helpers: AST script loader (`load_python_script`), behavior tree scripts that update the workpiece pose and return frames, kinematics/world utilities, and execution mode mapping. |

## Running the Application

```bash
# Run with default OMTS cell configuration (UR5e + CNC enclosure + vise)
bazel run //src:omts_app -- \
  --address=localhost:17080 \
  --config=configs/omts/app_config.yaml

# Run with Lab BB-01 cell configuration (UR3e, no CNC machine)
bazel run //src:omts_app -- \
  --address=localhost:17080 \
  --config=configs/lab_bb_01/app_config.yaml

# Override cycle count or executive simulation mode
bazel run //src:omts_app -- \
  --address=localhost:17080 \
  --config=configs/omts/app_config.yaml \
  --num_cycles=3 \
  --simulation_mode=fast_preview

# Override the 'grasp' config section's backend for this run (`//:omts_solution`
# deploys `moveit_planning_service` automatically; see
# third_party/intrinsic_moveit/README.md for configuration details).
bazel run //src:omts_app -- \
  --address=localhost:17080 \
  --config=configs/omts/app_config.yaml \
  --grasp_planner=moveit
```

```bash
# Plan parallel-jaw grasps on the workpiece mesh (simulation only, Lab BB-01).
bazel run //src:omts_app -- \
  --address=localhost:17080 \
  --config=configs/lab_bb_01/app_config.yaml \
  --grasp_planner=antipodal_mesh
```

See [`grasping/README.md`](grasping/README.md) for the planners, how to add
one, and the banana and bracket demo workpieces.
