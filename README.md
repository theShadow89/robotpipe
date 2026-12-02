# 🤖 RobotPipe

**A MediaPipe-Inspired Dataflow Framework for ROS 2 Robot Skills**

RobotPipe brings Google MediaPipe's graph-based processing model to the robotics domain, enabling the construction of deterministic, high-performance perception-action pipelines as encapsulated **Robot Skills** within the ROS 2 ecosystem.

---

## ✨ Key Features

- **Declarative YAML Skills** — Define complex perception-action pipelines without writing wiring code
- **Zero-Copy Dataflow** — Immutable `Packet` containers with shared-pointer semantics eliminate serialization overhead
- **Deterministic Synchronization** — Four built-in sync policies (Exact, Approximate, Latest-Only, Pass-Through) ensure temporal coherence across heterogeneous sensor rates
- **ROS 2 Lifecycle Integration** — Skills run as managed `LifecycleNode` entities with configure → activate → deactivate transitions
- **High Throughput, Low Latency** — Benchmarked at **4,772 Hz** throughput with **209 μs** mean end-to-end latency across a 3-node pipeline
- **C++20** — Leverages concepts, `std::shared_ptr`, and modern threading primitives

---

## 🏗️ Architecture

```
┌───────────────────────────────────────────────────────────┐
│            Layer 3: ROS 2 Bridge (robotpipe_ros)          │
│   SkillRunnerNode · SourceAdapter · SinkAdapter           │
├───────────────────────────────────────────────────────────┤
│         Layer 2: Graph Engine (robotpipe_graph)           │
│   Graph · GraphNode · YamlParser · CalculatorRegistry     │
├───────────────────────────────────────────────────────────┤
│         Layer 1: Core Runtime (robotpipe_core)            │
│   Packet · Timestamp · Calculator · PacketQueue           │
│   ExactTimeSync · ApproxTimeSync · LatestOnly · PassThru  │
└───────────────────────────────────────────────────────────┘
```

### Module Structure

```
robotpipe/
├── robotpipe_core/          # Dataflow primitives & synchronization engine
│   ├── include/robotpipe/core/
│   │   ├── packet.hpp                      # Type-erased immutable data container
│   │   ├── timestamp.hpp                   # Nanosecond-precision temporal model
│   │   ├── calculator.hpp                  # Abstract processing unit interface
│   │   ├── calculator_contract.hpp         # Port declaration for type safety
│   │   ├── calculator_context.hpp          # Runtime I/O context
│   │   ├── packet_queue.hpp                # Bounded thread-safe buffer
│   │   ├── input_stream_handler.hpp        # Sync policy base class
│   │   ├── exact_time_sync_handler.hpp     # All-streams same-timestamp sync
│   │   ├── approximate_time_sync_handler.hpp  # Configurable slop tolerance
│   │   ├── latest_only_handler.hpp         # Trigger + auxiliary sampling
│   │   ├── pass_through_handler.hpp        # Immediate single-input trigger
│   │   └── status.hpp                      # Error handling primitives
│   ├── src/
│   └── tests/
│
├── robotpipe_graph/         # Topology engine & declarative configuration
│   ├── include/robotpipe/graph/
│   │   ├── graph.hpp                       # DAG execution engine (sync & async)
│   │   ├── graph_node.hpp                  # Calculator + handler + connections
│   │   ├── graph_validator.hpp             # Cycle detection (Kahn's algorithm)
│   │   ├── calculator_registry.hpp         # String→Factory singleton registry
│   │   └── yaml_parser.hpp                 # YAML skill definition parser
│   ├── src/
│   └── tests/
│
├── robotpipe_msgs/          # ROS 2 action & message definitions
│   ├── action/
│   │   └── ExecuteSkill.action             # Standard goal/feedback/result action
│   ├── CMakeLists.txt
│   └── package.xml
│
├── robotpipe_ros/           # ROS 2 middleware bridge
│   ├── include/robotpipe/ros/
│   │   ├── skill_runner_node.hpp           # Lifecycle-managed skill executor
│   │   ├── skill_action_bridge.hpp         # Action server bridge (goal/feedback/result)
│   │   ├── ros_adapters.hpp                # Templated Source/Sink adapters
│   │   └── timestamp_bridge.hpp            # rclcpp::Time ↔ Timestamp conversion
│   ├── src/
│   └── tests/
│
├── robotpipe_skills/        # Pilot skill implementations
│   ├── include/robotpipe/skills/
│   │   ├── object_detector_calculator.hpp
│   │   ├── pose_estimator_calculator.hpp
│   │   ├── visual_servoing_calculator.hpp
│   │   └── bounding_box.hpp
│   ├── config/
│   │   └── visual_servoing_skill.yaml      # Declarative pipeline definition
│   ├── src/
│   └── tests/
│
├── .devcontainer/           # DevContainer for reproducible builds
│   ├── Dockerfile
│   └── devcontainer.json
├── CMakeLists.txt           # Root build (conditional ROS 2 detection)
└── README.md
```

---

## 📊 Benchmark Results

Measured on a 3-node Visual Servoing pipeline (`ObjectDetector → PoseEstimator → VisualServoing`):

| Metric | Value |
|---|---|
| **Throughput** | 4,772 Hz |
| **Mean Latency** | 209 μs |
| **Min Latency** | 27 μs |
| **Max Latency** | 338 μs |
| **Jitter (σ)** | 77 μs |

---

## 🚀 Quick Start

### Prerequisites

- Docker (for DevContainer builds)
- VS Code with Dev Containers extension (optional, for IDE integration)

### Build & Test (Docker)

```bash
# Clone
git clone <repo-url> ~/Projects/robotpipe
cd ~/Projects/robotpipe

# Build the DevContainer image
docker build -t robotpipe:dev .devcontainer/

# Build the project
docker run --rm \
  -v $(pwd):/workspaces/robotpipe \
  -w /workspaces/robotpipe/build \
  robotpipe:dev bash -c \
  "source /opt/ros/jazzy/setup.bash && cmake .. && ninja"

# Run all tests
docker run --rm \
  -v $(pwd):/workspaces/robotpipe \
  -w /workspaces/robotpipe/build \
  robotpipe:dev bash -c \
  "source /opt/ros/jazzy/setup.bash && cmake .. && ninja && ctest --output-on-failure"
```

### Build with colcon (inside container)

```bash
docker run --rm -it \
  -v $(pwd):/workspaces/robotpipe \
  -w /workspaces/robotpipe \
  robotpipe:dev bash -c \
  "source /opt/ros/jazzy/setup.bash && colcon build && colcon test && colcon test-result --all"
```

### VS Code DevContainer

Open the project in VS Code and select **"Reopen in Container"** when prompted. The DevContainer is pre-configured with ROS 2 Jazzy, GCC 13, CMake, Ninja, and all dependencies.

---

## 📝 Defining a Skill (YAML)

> 📖 **New!** See the complete [**Pipeline Creation Guide**](docs/PIPELINE_GUIDE.md) for sync policies, subgraphs, feedback loops, custom calculators (C++/Python), ROS 2 wiring, and Record & Replay.

Skills are defined declaratively in YAML. Here's the included Visual Servoing pilot:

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
    inputs:
      IMAGE: "camera_frames"
    outputs:
      BOXES: "object_boxes"
    side_packets:
      TARGET_LABEL: "target_cylinder"
    sync_policy: "PassThrough"

  - id: "pose_estimator"
    calculator: "PoseEstimatorCalculator"
    inputs:
      BOXES: "object_boxes"
    outputs:
      TARGET_POSE: "target_poses"
    sync_policy: "PassThrough"

  - id: "visual_servoing"
    calculator: "VisualServoingCalculator"
    inputs:
      TARGET_POSE: "target_poses"
    outputs:
      CMD_VEL: "robot_cmd_vel"
    side_packets:
      DESIRED_DISTANCE: 0.5
      KP_LINEAR: 1.2
      KP_ANGULAR: 1.5
    sync_policy: "PassThrough"
```

---

## 🔧 Writing a Custom Calculator

Implement the `Calculator` interface to add new processing nodes:

```cpp
#include <robotpipe/core/calculator.hpp>

class MyCalculator : public robotpipe::Calculator {
public:
    static Status InitContract(CalculatorContract& contract) {
        contract.AddInput("INPUT", typeid(MyInputType));
        contract.AddOutput("OUTPUT", typeid(MyOutputType));
        return Status::OK();
    }

    Status Open(CalculatorContext& ctx) override {
        // Initialize resources (models, buffers, etc.)
        return Status::OK();
    }

    Status Process(CalculatorContext& ctx) override {
        auto input = ctx.Input("INPUT").Get<MyInputType>();
        auto result = process(input);
        ctx.Output("OUTPUT").Send(
            Packet::Make(result, ctx.InputTimestamp()));
        return Status::OK();
    }

    Status Close(CalculatorContext& ctx) override {
        return Status::OK();
    }
};

// Register for use in YAML definitions
ROBOTPIPE_REGISTER_CALCULATOR(MyCalculator);
```

---

## 🧩 Synchronization Policies

| Policy | Behavior | Use Case |
|---|---|---|
| `ExactTimeSync` | Waits for matching timestamps on all inputs | Multi-camera stereo, synchronized HW triggers |
| `ApproximateTimeSync` | Matches within configurable temporal tolerance | Camera (30Hz) + IMU (100Hz) fusion |
| `LatestOnly` | Primary stream triggers; secondaries provide latest value | Visual servoing: image triggers, samples joint state |
| `PassThrough` | Fires immediately on any single input arrival | Independent filters, transforms |

---

## 📋 Requirements

- **C++20** (GCC 13+ or Clang 16+)
- **ROS 2 Jazzy** (optional — core + graph build without ROS 2)
- **CMake** ≥ 3.22
- **yaml-cpp**
- **Google Test** (for tests)

---

## 📄 License

Licensed under the [Apache License, Version 2.0](LICENSE).

---

## 🗺️ Roadmap

- [x] ROS 2 Action Server Bridge (`ExecuteSkill` action protocol)
- [x] Delay-1 Calculator for explicit feedback loops (Z⁻¹ operator)
- [x] Enhanced graph validation (type consistency, dangling port detection)
- [x] Python bindings (pybind11 wrappers, custom Python calculators, YAML execution)
- [x] Per-node telemetry & DOT/Mermaid graph export
- [x] Deterministic record & replay
- [x] Real sensor integration (YOLO + Gazebo simulation)
- [x] Subgraph nesting & hierarchical composition
