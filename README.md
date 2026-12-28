# 🤖 RobotPipe: Installable Robot Skills for ROS 2

<p>
  <a href="https://github.com/theShadow89/robotpipe/actions/workflows/ci.yml">
    <img src="https://github.com/theShadow89/robotpipe/actions/workflows/ci.yml/badge.svg" alt="CI Status">
  </a>
  <a href="https://github.com/theShadow89/robotpipe/releases/tag/v0.1.1">
    <img src="https://img.shields.io/badge/Release-v0.1.1-blue" alt="Release v0.1.1">
  </a>
  <a href="LICENSE">
    <img src="https://img.shields.io/badge/License-Apache--2.0-brightgreen" alt="Apache-2.0 License">
  </a>
  <img src="https://img.shields.io/badge/ROS%202-Jazzy-purple" alt="ROS 2 Jazzy">
</p>

**RobotPipe** is a framework for building, configuring and running robot capabilities on **ROS 2**. It separates two concepts:

- A **Skill** is an installable robot capability, such as following a target or obeying hand gestures. Its `skill.yaml` declares the ROS 2 topics, the parameters and the safety rules.
- A **Pipeline** is the typed dataflow graph that does the work inside a Skill. Its `pipeline.yaml` wires middleware-independent `Calculator` nodes through bounded streams and explicit synchronization policies.

> **Which one do I edit?** Configure a **Skill** to adapt topics, parameters and safety to your robot. Drop down to its **Pipeline** only to change the processing nodes or how data is synchronized.

A generic runner checks a Skill before starting it, stops the robot when data stops flowing, and exposes the Skill as a lifecycle node or action that Nav2 and BehaviorTree.CPP can call.

---

## 📢 Updates

- **(2026/12/06) `v0.1.1` Maintenance & Docs Release** — Fixed GitHub Actions CI (`bash` shell & portable `ROBOTPIPE_SKILLS_CONFIG_DIR` test paths, 72/72 tests green) and overhauled `README.md` with Mermaid architecture diagram, skills catalog, and quick-start workflows.
- **(2026/12/03) `v0.1.0` Public Release** — First public release featuring the complete C++20 core runtime, ROS 2 Jazzy lifecycle & action bridge, Python (`pybind11`) bindings, hierarchical `SubgraphCalculator` composition, DOT/Mermaid visual export, deterministic `.rprec` Record & Replay with stream-tap support, OpenCV/YOLO visual servoing + Gazebo world, hand-gesture robot control, Camera + IMU `ApproximateTimeSync` fusion, and the step-by-step [Pipeline Creation Guide](docs/PIPELINE_GUIDE.md).

---

## 📑 Table of Contents

- [Motivation](#motivation)
- [System Architecture](#system-architecture)
- [Synchronization & Feedback Loops](#synchronization--feedback-loops)
- [Built-in Skills](#built-in-skills)
- [Quick Start](#quick-start)
- [Defining a Skill](#defining-a-skill)
- [Defining a Pipeline](#defining-a-pipeline)
- [Benchmark Results](#benchmark-results)
- [Project Structure](#project-structure)
- [Roadmap](#roadmap)
- [License](#license)

---

## Motivation

Robotics applications frequently suffer from tight coupling between sensor drivers, synchronization logic, perception models, and control laws:

- 🔄 **Decoupled Logic & Middleware** — `Calculator` nodes have zero `rclcpp` dependencies; ROS 2 topics (`Image`, `Imu`, `Twist`, `ExecuteSkill` actions) attach at the boundary, declared in `skill.yaml`.
- ⏱️ **Deterministic Sensor Fusion** — Built-in policies (`ExactTimeSync`, `ApproximateTimeSync`, `LatestOnly`, `PassThrough`) handle heterogeneous rates (e.g., 30 Hz Camera + 100 Hz IMU) without custom ring buffers.
- 🧩 **Hierarchical Composition** — Encapsulate perception and control stages into reusable `SubgraphCalculator` blocks (inline or external YAML files).
- 🛡️ **Safety Checks** — Topics, message types, parameters and the graph are validated before activation, together with the QoS of connected nodes and required TF transforms. At runtime, late data is discarded and configurable timeouts publish a zero command when inputs or commands stop arriving.
- 📦 **Installable Skills** — A Skill is a regular ROS 2 package, found by name and run without writing a C++ `main()`.
- 📼 **Deterministic Record & Replay** — Capture input or internal streams (`.rprec`) and replay them bit-for-bit offline.

The dataflow model is inspired by [MediaPipe](https://github.com/google-ai-edge/mediapipe).

---

## System Architecture

```mermaid
flowchart TB
    ORCH["Orchestrator<br/>(Nav2 · BehaviorTree.CPP · ros2 CLI)"]

    subgraph SKILL["Skill package"]
        SY["skill.yaml<br/>(topics, parameters, safety, action)"]
        PY["pipeline.yaml<br/>(streams, nodes, sync policies)"]
        CC["Custom Calculators<br/>(optional)"]
    end

    subgraph ROS["ROS 2 boundary (robotpipe_ros & robotpipe_msgs)"]
        RUNNER["robotpipe_skill_runner<br/>(LifecycleNode + ExecuteSkill action)"]
        BRIDGE["RosBridgeRegistry<br/>(typed topic adapters)"]
        DOG["SafetyWatchdog<br/>(timeouts, safe stop, /diagnostics)"]
    end

    subgraph ENGINE["Pipeline engine (robotpipe_core & robotpipe_graph)"]
        VAL["GraphValidator<br/>(types, ports, cycles)"]
        EXEC["Graph scheduler<br/>(sync policies, subgraphs, workers)"]
        OBS["Telemetry · DOT/Mermaid · Record/Replay"]
    end

    ORCH --> RUNNER
    SY --> RUNNER
    PY --> VAL --> EXEC --> OBS
    CC -.-> EXEC
    RUNNER --> BRIDGE <--> EXEC
    EXEC --> DOG --> RUNNER
```

---

## Synchronization & Feedback Loops

| Policy | Behavior | Use Case |
|---|---|---|
| `PassThrough` | Fires immediately on single input arrival | Independent detectors, filters, mappers |
| `ExactTimeSync` | Waits for identical nanosecond timestamps across all inputs | Hardware-synced stereo cameras |
| `ApproximateTimeSync` | Matches packets within configurable `slop_ms` window | **Camera (30 Hz) + IMU (100 Hz)** fusion |
| `LatestOnly` | Primary `trigger` stream fires; secondaries supply latest sample | Visual servoing with async odometry/joint state |
| `Delay1Calculator` (`Z⁻¹`) | Emits previous-step packet to break algebraic loops | Closed-loop state estimation & filtering |

---

## Built-in Skills

Run them by name, or use them as templates for your own:

| Skill | What it does | Pipeline |
|---|---|---|
| [`robotpipe_skills/visual_servoing`](robotpipe_skills/config/visual_servoing/) | Drives the robot to a set distance from an object seen by the camera | YOLO (ONNX) or color detector → pose estimator → velocity controller |
| [`robotpipe_skills/gesture_control`](robotpipe_skills/config/gesture_control/) | Drives the robot with hand gestures: open palm, fist, pointing left or right, victory | `hand_perception` subgraph → `motion_controller` subgraph |

[`visual_inertial_fusion.yaml`](robotpipe_skills/config/visual_inertial_fusion.yaml) is a Pipeline example that stabilizes the target pose by fusing a 30 Hz camera with a 100 Hz IMU. It has no `skill.yaml` yet.

---

## Quick Start

### Prerequisites

- **C++20** (GCC 13+ or Clang 16+), **CMake** ≥ 3.22, **Ninja**
- **ROS 2 Jazzy** (optional — `robotpipe_core`, `robotpipe_graph`, and `robotpipe_py` build standalone without ROS 2)
- **yaml-cpp**, **OpenCV** (`core`, `imgproc`, `dnn`), **pybind11** (optional, for Python bindings)
- **Docker** (recommended for reproducible builds via `.devcontainer/`)

### Build & Test (Docker)

```bash
git clone https://github.com/theShadow89/robotpipe.git
cd robotpipe

# Build the DevContainer image
docker build -t robotpipe:dev .devcontainer/

# Configure, build, and run all tests (C++ GTest + Python pytest)
docker run --rm \
  -v $(pwd):/workspaces/robotpipe \
  -w /workspaces/robotpipe/build \
  robotpipe:dev bash -c \
  "source /opt/ros/jazzy/setup.bash && cmake -G Ninja .. && ninja && ctest --output-on-failure"
```

### Build with `colcon` (ROS 2 Workspace)

```bash
source /opt/ros/jazzy/setup.bash
colcon build --cmake-args -DROBOTPIPE_BUILD_TESTS=ON
colcon test && colcon test-result --all
source install/setup.bash
```

### Run a Skill

> [!WARNING]
> This publishes velocity commands on `/cmd_vel`. Try it in simulation or with the wheels off the ground first.

```bash
ros2 run robotpipe robotpipe_skill_runner --ros-args \
  -p skill_yaml_path:=robotpipe_skills/gesture_control
```

Adapt parameters and topics to your robot from the command line:

```bash
ros2 run robotpipe robotpipe_skill_runner --ros-args \
  -p skill_yaml_path:=robotpipe_skills/visual_servoing \
  -p skill_parameters.visual_servoing.DESIRED_DISTANCE:=1.2 \
  -r /camera/image_raw:=/front_camera/image \
  -r /cmd_vel:=/robot/cmd_vel
```

These Skills stop and deactivate if no image arrives within 10 seconds of starting, or if the camera then goes silent for 2 seconds. Start them again with `ros2 lifecycle set /robotpipe_skill_runner activate`. They also ignore images more than 500 ms old, so the clocks of the camera and of the runner must be synchronized.

### Try it in Gazebo

A simulated robot drives up to a red cylinder and stops 0.8 m from it. No ONNX model is needed: the target is found by color.

```bash
sudo apt install ros-jazzy-ros-gz
ros2 launch robotpipe_skills visual_servoing_sim.launch.py
```

Add `headless:=true` to run without a window.

---

## Defining a Skill

> 📖 The [**Pipeline and Skill guide**](docs/PIPELINE_GUIDE.md) (in Italian) covers every field, safety, actions, and packaging a Skill with its own Calculators.

`skill.yaml` connects a Pipeline to a robot:

```yaml
skill_name: "gesture_control"
version: "1.0.0"
pipeline: "pipeline.yaml"
libraries: ["robotpipe_skills"] # Provides the Calculators

parameters:
  control_stage.gesture_mapper.LINEAR_SPEED: 0.4

ros_bindings:
  sources:
    - stream: "camera_frames"
      topic: "/camera/image_raw"
      msg_type: "sensor_msgs/msg/Image"
      qos: "sensor_data"
  sinks:
    - stream: "robot_cmd_vel"
      topic: "/cmd_vel"
      msg_type: "geometry_msgs/msg/Twist"
      safe_stop_value: "zero"  # Published when the Skill stops
      command_timeout_ms: 500  # ...or when no new command arrives
      max_age_ms: 500          # Drop commands computed from late images

safety:
  input_timeout_ms: 2000 # Camera silent: stop and deactivate
```

Safe stops are messages sent by the runner process. They do not replace a command timeout and an emergency stop on the robot itself.

---

## Defining a Pipeline

`pipeline.yaml` describes only the dataflow, with no ROS 2 topics:

```yaml
name: "color_target_detector"
version: "1.0.0"

streams:
  - name: "camera_frames"
    capacity: 10
    policy: "DropOldest"
  - name: "object_boxes"
    capacity: 10
    policy: "DropOldest"
  - name: "target_poses"
    capacity: 10
    policy: "DropOldest"

nodes:
  - id: "detector"
    calculator: "YoloDetectorCalculator"
    inputs: { IMAGE: "camera_frames" }
    outputs: { BOXES: "object_boxes" }
    side_packets: { BACKEND: "color_blob", TARGET_COLOR: "red" }
    sync_policy: "PassThrough"

  - id: "pose_estimator"
    calculator: "PoseEstimatorCalculator"
    inputs: { BOXES: "object_boxes" }
    outputs: { TARGET_POSE: "target_poses" }
    sync_policy: "PassThrough"
```

Pipelines can also be built in C++ or Python and tested without ROS 2.

---

## Benchmark Results

Measured on the 3-node Visual Servoing pipeline (`ObjectDetector → PoseEstimator → VisualServoing`). `ObjectDetector` is a synthetic detector, so these numbers show the framework overhead, not the cost of real inference:

| Metric | Value |
|---|---|
| **Throughput** | **4,772 Hz** |
| **Mean Latency** | **209 μs** |
| **Min Latency** | **27 μs** |
| **Max Latency** | **338 μs** |
| **Jitter (σ)** | **77 μs** |

---

## Project Structure

```
robotpipe/
├── robotpipe_core/       # Zero-copy Packet, Timestamp, Calculator, PacketQueue, Sync Handlers, Delay1
├── robotpipe_graph/      # Graph DAG engine, YamlParser, GraphValidator, SubgraphCalculator, Telemetry, Exporter, Recorder
├── robotpipe_msgs/       # ROS 2 ExecuteSkill.action definition
├── robotpipe_ros/        # Generic skill runner, skill.yaml loader, topic adapters, safety watchdog, ExecuteSkill action
├── robotpipe_py/         # pybind11 Python bindings & pytest suite
├── robotpipe_skills/     # Built-in Skills (config/<skill>/{skill,pipeline}.yaml) and their Calculators
├── docs/                 # Pipeline and Skill guide, design documents
├── .github/workflows/    # GitHub Actions CI (ROS 2 Jazzy)
└── .devcontainer/        # Reproducible Docker DevContainer
```

---

## Roadmap

- [x] ROS 2 Action Server Bridge (`ExecuteSkill` action protocol)
- [x] Delay-1 Calculator for explicit feedback loops (Z⁻¹ operator)
- [x] Enhanced graph validation (type consistency, dangling port detection)
- [x] Python bindings (pybind11 wrappers, custom Python calculators, YAML execution)
- [x] Per-node telemetry & DOT/Mermaid graph export
- [x] Deterministic record & replay
- [x] Real sensor integration (YOLO + Gazebo simulation)
- [x] Subgraph nesting & hierarchical composition
- [x] Separate `skill.yaml` / `pipeline.yaml`, generic runner, and installable Skill packages
- [x] Runtime safety watchdog, safe stop & `/diagnostics`

---

## License

Licensed under the [Apache License, Version 2.0](LICENSE).
