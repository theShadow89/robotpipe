# 🤖 RobotPipe: Deterministic Dataflow Pipelines for ROS 2 Robot Skills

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
  <img src="https://img.shields.io/badge/C%2B%2B-20-orange" alt="C++20">
  <img src="https://img.shields.io/badge/Python-3.12%20(pybind11)-yellow" alt="Python 3.12">
</p>

**RobotPipe** is a MediaPipe-inspired C++20 and Python dataflow framework for building, composing, and executing deterministic perception-action pipelines (**Robot Skills**) in the **ROS 2** ecosystem.

Instead of hardcoding brittle ROS 2 callback chains and ad-hoc synchronization logic inside monolithic nodes, RobotPipe models every robot skill as a **typed, validated dataflow graph** of middleware-independent `Calculator` nodes connected by bounded zero-copy streams and declarative temporal synchronization policies.

> *"Write pure perception and control logic once — wire, synchronize, nest, record, and deploy anywhere on ROS 2."*

---

## 📢 Updates

- **(2026/12/06) `v0.1.1` Maintenance & Docs Release** — Fixed GitHub Actions CI (`bash` shell & portable `ROBOTPIPE_SKILLS_CONFIG_DIR` test paths, 72/72 tests green) and overhauled `README.md` with Mermaid architecture diagram, skills catalog, and quick-start workflows.
- **(2026/12/03) `v0.1.0` Public Release** — First public release featuring the complete C++20 core runtime, ROS 2 Jazzy lifecycle & action bridge, Python (`pybind11`) bindings, hierarchical `SubgraphCalculator` composition, DOT/Mermaid visual export, deterministic `.rprec` Record & Replay with stream-tap support, OpenCV/YOLO visual servoing + Gazebo world, hand-gesture robot control, Camera + IMU `ApproximateTimeSync` fusion, and the step-by-step [Pipeline Creation Guide](docs/PIPELINE_GUIDE.md).

---

## 📑 Table of Contents

- [Motivation](#motivation)
- [System Architecture](#system-architecture)
- [Synchronization & Feedback Loops](#synchronization--feedback-loops)
- [Built-in Skills & Use Cases](#built-in-skills--use-cases)
- [Quick Start](#quick-start)
- [Defining a Skill (YAML & Code)](#defining-a-skill-yaml--code)
- [Benchmark Results](#benchmark-results)
- [Project Structure](#project-structure)
- [Roadmap](#roadmap)
- [License](#license)

---

## Motivation

Robotics applications frequently suffer from tight coupling between sensor drivers, synchronization logic, perception models, and control laws:

- 🔄 **Decoupled Logic & Middleware** — `Calculator` nodes have zero `rclcpp` dependencies; ROS 2 topics (`Image`, `Imu`, `Twist`, `ExecuteSkill` actions) attach cleanly at the boundary via `SkillRunnerNode`.
- ⏱️ **Deterministic Sensor Fusion** — Built-in policies (`ExactTimeSync`, `ApproximateTimeSync`, `LatestOnly`, `PassThrough`) handle heterogeneous rates (e.g., 30 Hz Camera + 100 Hz IMU) without custom ring buffers.
- 🧩 **Hierarchical Composition** — Encapsulate perception and control stages into reusable `SubgraphCalculator` blocks (inline or external YAML files).
- 🛡️ **Static Pre-Flight Safety** — `GraphValidator` checks port types, missing side packets, dangling connections, and illegal cycles before any motor command is emitted.
- 📼 **Deterministic Record & Replay** — Capture input or internal streams (`.rprec`) and replay them bit-for-bit offline.

---

## System Architecture

```mermaid
flowchart TB
    subgraph ROS["Layer 3: ROS 2 Middleware Bridge (robotpipe_ros & robotpipe_msgs)"]
        SRC["RosSourceAdapter&lt;MsgT&gt;<br/>(Camera, IMU, ...)"]
        RUNNER["SkillRunnerNode<br/>(LifecycleNode + ExecuteSkill Action)"]
        SINK["RosSinkAdapter&lt;MsgT&gt;<br/>(cmd_vel, ...)"]
    end

    subgraph GRAPH["Layer 2: Graph Engine (robotpipe_graph & robotpipe_py)"]
        YAML["YamlParser &amp; CalculatorRegistry"]
        VAL["GraphValidator<br/>(Types, Ports, DAG + Z⁻¹)"]
        EXEC["Graph Scheduler<br/>(Sync / Async Workers + SubgraphCalculator)"]
        OBS["Telemetry · DOT/Mermaid · GraphRecorder/Replayer"]
    end

    subgraph CORE["Layer 1: Core Runtime (robotpipe_core)"]
        PKT["Zero-Copy Packet &amp; Timestamp (ns)"]
        SYNC["InputStreamHandler<br/>(Exact · Approx · LatestOnly · PassThrough)"]
        CALC["Calculator Lifecycle<br/>(InitContract · Open · Process · Close)"]
    end

    SRC --> RUNNER --> SINK
    RUNNER --> EXEC
    YAML --> VAL --> EXEC
    EXEC --> OBS
    EXEC --> SYNC --> CALC
    CALC --> PKT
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

## Built-in Skills & Use Cases

RobotPipe ships with ready-to-run perception-action pipelines in [`robotpipe_skills/`](robotpipe_skills/):

| Use Case / Skill | Pipeline | Key Features | Config / Node |
|---|---|---|---|
| **Visual Servoing (YOLO + Gazebo)** | `YoloDetectorCalculator` → `PoseEstimatorCalculator` → `VisualServoingCalculator` | OpenCV DNN (YOLOv5/v8 ONNX) + HSV color-blob fallback, Gazebo Sim world & `ros_gz_bridge` | [`yolo_visual_servoing_skill.yaml`](robotpipe_skills/config/yolo_visual_servoing_skill.yaml) · [`visual_servoing_node`](robotpipe_skills/src/visual_servoing_node.cpp) |
| **Hand-Gesture Robot Control** | `hand_perception` subgraph → `motion_controller` subgraph | OpenCV convex hull & convexity defects (`OPEN_PALM`, `FIST`, `POINT_LEFT/RIGHT`, `VICTORY`) + `.rprec` gesture recording | [`gesture_robot_control.yaml`](robotpipe_skills/config/gesture_robot_control.yaml) · [`gesture_control_node`](robotpipe_skills/src/gesture_control_node.cpp) |
| **Camera + IMU Fusion** | `YoloDetector` → `PoseEstimator` → `VisualInertialFusionCalculator` (`ApproximateTimeSync`) → `VisualServoing` | Quaternion horizon stabilization across heterogeneous 30 Hz / 100 Hz ROS 2 topics | [`visual_inertial_fusion.yaml`](robotpipe_skills/config/visual_inertial_fusion.yaml) |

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

# Configure, build, and run all 72 tests (C++ GTest + Python pytest)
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
```

### Run Gesture Control on a Live Camera Topic

```bash
source install/setup.bash
ros2 run robotpipe gesture_control_node --ros-args \
  -p skill_yaml_path:=$(pwd)/robotpipe_skills/config/gesture_robot_control.yaml \
  -p image_topic:=/camera/image_raw \
  -p cmd_vel_topic:=/cmd_vel \
  -p record_gestures_path:=/tmp/gestures.rprec
```

---

## Defining a Skill (YAML & Code)

> 📖 **Complete Guide:** See [**`docs/PIPELINE_GUIDE.md`**](docs/PIPELINE_GUIDE.md) for a step-by-step walkthrough covering sync policies, programmatic C++20 & Python graph construction, subgraphs, feedback loops, custom calculators, ROS 2 wiring, and Record & Replay.

### Declarative YAML Example

```yaml
skill_name: "VisualServoingSkill"
version: "1.0.0"

streams:
  - name: "camera_frames"
    capacity: 50
    policy: "DropOldest"
  - name: "object_boxes"
    capacity: 50
    policy: "DropOldest"
  - name: "target_poses"
    capacity: 50
    policy: "DropOldest"
  - name: "robot_cmd_vel"
    capacity: 50
    policy: "DropOldest"

nodes:
  - id: "detector"
    calculator: "ObjectDetectorCalculator"
    inputs: { IMAGE: "camera_frames" }
    outputs: { BOXES: "object_boxes" }
    side_packets: { TARGET_LABEL: "target_cylinder" }
    sync_policy: "PassThrough"

  - id: "pose_estimator"
    calculator: "PoseEstimatorCalculator"
    inputs: { BOXES: "object_boxes" }
    outputs: { TARGET_POSE: "target_poses" }
    sync_policy: "PassThrough"

  - id: "visual_servoing"
    calculator: "VisualServoingCalculator"
    inputs: { TARGET_POSE: "target_poses" }
    outputs: { CMD_VEL: "robot_cmd_vel" }
    side_packets: { DESIRED_DISTANCE: 0.5, KP_LINEAR: 1.2, KP_ANGULAR: 1.5 }
    sync_policy: "PassThrough"
```

---

## Benchmark Results

Measured on the 3-node Visual Servoing pipeline (`ObjectDetector → PoseEstimator → VisualServoing`):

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
├── robotpipe_ros/        # SkillRunnerNode (LifecycleNode), RosSourceAdapter, RosSinkAdapter, SkillActionBridge
├── robotpipe_py/         # pybind11 Python bindings & pytest suite
├── robotpipe_skills/     # YOLO/HSV Detector, Gesture Control, Camera+IMU Fusion, Visual Servoing, Gazebo world & launch
├── docs/                 # Pipeline Creation Guide (docs/PIPELINE_GUIDE.md)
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

---

## License

Licensed under the [Apache License, Version 2.0](LICENSE).
