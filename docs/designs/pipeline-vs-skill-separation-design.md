# RobotPipe: Separating Pipelines from Installable Robot Skills

* **Author:** Stefano
* **Date:** 2026-12-19
* **Status:** Approved
* **Predecessor Brief:** `docs/designs/pipeline-vs-skill-separation.md`

---

## The Problem

RobotPipe currently blurs the boundary between its internal dataflow engine and the robot capabilities built on top of it:

1. **Conflated Terminology:** YAML files use `skill_name:` for raw `streams`/`nodes` graphs, `SkillRunnerNode` parses a `Graph` directly, and documentation uses "Pipeline" and "Skill" interchangeably. First-time ROS 2 developers cannot tell what a Skill is at runtime or when to edit a Skill versus a Pipeline.
2. **Boilerplate Required for New Skills:** Built-in examples (`visual_servoing_node.cpp`, `gesture_control_node.cpp`) hardcode `RegisterSourceBridge` and `RegisterSinkBridge` in C++. Using a different topic layout or robot capability requires writing and compiling a new executable.
3. **No Installable Skill Packaging:** Skills live inside `robotpipe_skills/` alongside the framework repository rather than following a self-contained, installable package contract that users can distribute or drop into a ROS 2 workspace.
4. **Silent Runtime Stalls & Missing Safety Guards:** `SkillRunnerNode` logs node and stream counts only during `on_configure`. If `ApproximateTimeSync` stops matching frames or `DropOldest` discards incoming data, the Skill remains `ACTIVE` with no diagnostic warning and no automatic safe-stop behavior.
5. **Unclear Positioning:** Headlines and badges foreground compiler/runtime versions (`C++20`, `Python 3.12`) and MediaPipe terminology instead of what the framework enables on ROS 2.

---

## Overview

This design separates RobotPipe into two distinct, non-overlapping concepts following a **Graph-as-Policy** model:

* **Skill (Installable Bundle / Typed Unit):** A modular, installable capability packaged with an explicit typed contract (inputs, outputs, parameters, and ROS 2 bindings where needed). A Skill can wrap a single `Calculator` or a reusable `SubgraphCalculator` (e.g., object detection, pose estimation, gesture recognition, visual servoing).
* **Pipeline / Graph (Executable Policy):** The explicit, typed dataflow graph that wires Skills together into a complete robot behavior, executed deterministically on ROS 2 with temporal synchronization (`PassThrough`, `ExactTimeSync`, `ApproximateTimeSync`, `LatestOnly`), feedback loops (`Delay1Calculator`), telemetry, and `.rprec` record/replay.

Rather than acting as a black-box end-to-end policy or duplicating `Nav2`/`BehaviorTree.CPP`, the Pipeline serves as a transparent, validated execution graph whose typed contracts can be authored in YAML/code (and validated before activation via `GraphValidator`). A generic `SkillRunnerNode` / graph runner loads the manifest, validates bindings and types fail-fast, enforces bounded backpressure and runtime stall watchdogs, and triggers safe stop on faults or deactivation.

---

## Goals

1. **Explicit Two-Tier Contract:** Separate `pipeline.yaml` (pure graph topology, zero ROS 2 topic names) from `skill.yaml` (manifest, `ros_bindings`, `parameters`, `safety` watchdog config, and `ExecuteSkill` action mapping), while preserving backward compatibility for legacy single-file YAMLs during a transition period.
2. **Installable Skill Packages:** Define a uniform, self-contained ROS 2 package layout for Skills (`skill.yaml`, `pipeline.yaml`, optional custom `Calculator`s, launch file, and README) discoverable via `ament_index` without modifying the RobotPipe core repository.
3. **Zero-Reimplementation Integration:** Expose every Skill through standard ROS 2 `LifecycleNode` and `ExecuteSkill` action contracts so existing orchestrators (`Nav2`, `BehaviorTree.CPP`) invoke Skills as leaf nodes.
4. **Safety by Default:**
   * Fail-fast pre-flight validation of `ros_bindings`, message types, QoS compatibility, required TF frames, and `SidePacket` types before `on_activate` succeeds.
   * Explicit bounded backpressure (`DropOldest` on perception streams) to prevent stale frames from driving actuators.
   * Runtime watchdog detecting stalled input streams or zero sync matches, publishing `/diagnostics` (`diagnostic_msgs/DiagnosticArray`), and triggering safe stop / deactivation on timeout.
5. **Clear Positioning & Documentation:** Remove C++ version details from top-level `README.md` headlines/badges (keep toolchain versions under Requirements/Build) and keep MediaPipe strictly as a single-sentence design-inspiration note.

---

## Non-Goals

* **No Behavior Tree or Mission Orchestrator:** RobotPipe will not replace `Nav2`, `BehaviorTree.CPP`, or `FlexBE` for multi-step task sequencing or state machines.
* **No Speculative Monolithic Skills:** RobotPipe core will not bundle hardware-specific `patrolling` or `object_collection` stacks tied to particular grippers or navigation stacks. Existing examples in `robotpipe_skills/` remain reference templates.
* **No Parallel CLI Ecosystem:** Do not replace `ros2 run`, `ros2 launch`, or `ros2 action` with a custom CLI framework.
* **No Untyped Dynamic Message Blobs Everywhere:** Do not replace typed `rclcpp` adapters with generic untyped blobs that bypass pre-flight type validation.

---

## Technical Plan

### Architecture Overview

```mermaid
flowchart TB
    ORCH["External Orchestrator<br/>(Nav2 / BehaviorTree.CPP / CLI)"]

    subgraph SKILL_PKG["Installable Skill Package (e.g., my_skill_pkg)"]
        SM["skill.yaml<br/>(parameters, ros_bindings, safety)"]
        PM["pipeline.yaml<br/>(streams, nodes, sync_policy, subgraphs)"]
        CALC_EXT["Optional Custom Calculators"]
    end

    subgraph ROS_LAYER["robotpipe_ros (Runtime & Safety Boundary)"]
        LOADER["SkillManifestLoader<br/>(validates schema & legacy fallback)"]
        RUNNER["Generic SkillRunnerNode<br/>(LifecycleNode + ExecuteSkill Action)"]
        BRIDGE["RosBridgeRegistry<br/>(typed Source/Sink adapter factories)"]
        WATCHDOG["SafetyWatchdog &amp; Diagnostics<br/>(stall detection, safe stop, /diagnostics)"]
    end

    subgraph PIPE_LAYER["robotpipe_core &amp; robotpipe_graph (Dataflow Engine)"]
        GRAPH["Graph / Pipeline<br/>(streams, nodes, SubgraphCalculator)"]
        VAL["GraphValidator<br/>(type, port, DAG + Z⁻¹ checks)"]
        REC["Telemetry &amp; GraphRecorder (.rprec)"]
    end

    ORCH -- "ExecuteSkill / Lifecycle" --> RUNNER
    SM --> LOADER
    PM --> LOADER
    CALC_EXT -. "CalculatorRegistry" .-> GRAPH
    LOADER --> VAL --> GRAPH
    LOADER --> BRIDGE --> RUNNER
    RUNNER <--> GRAPH
    GRAPH --> REC
    GRAPH --> WATCHDOG
    WATCHDOG -- "DiagnosticArray / Safe Stop" --> RUNNER
```

### 1. Dual YAML Schema (`pipeline.yaml` vs. `skill.yaml`)

* **`pipeline.yaml`** (unchanged core semantics, pure dataflow graph):
  * Contains `name`, `version`, `streams`, `nodes`, optional `subgraphs`, and optional exported `inputs`/`outputs` port maps.
  * Contains zero ROS 2 topic names, QoS profiles, or safety stop policies.
* **`skill.yaml`** (new manifest wrapping a Pipeline for ROS 2 execution):
  * `skill_name`, `version`, `pipeline` (relative path to `pipeline.yaml` or registered package path).
  * `parameters`: typed default values mapped explicitly to `SidePacket`s (`<node_id>.<TAG>` or global `<TAG>`).
  * `ros_bindings`:
    * `sources`: list of `{ stream, topic, msg_type, qos }`.
    * `sinks`: list of `{ stream, topic, msg_type, qos, safe_stop_value }`.
  * `safety`:
    * `input_timeout_ms`: max allowed silence per required source stream before triggering fault/deactivation.
    * `sync_stall_timeout_ms`: max time with incoming packets but zero executions on multi-input sync nodes.
    * `diagnostics_rate_hz`: publish rate for `diagnostic_msgs/DiagnosticArray`.
  * `action`: optional mapping of a scalar output stream to `ExecuteSkill` feedback `metric_value` and completion/failure criteria.
* **Legacy Fallback:** `SkillManifestLoader` detects single-file YAML configs that contain top-level `streams:`/`nodes:` without `ros_bindings:`, wraps them as a `Pipeline` directly, and emits a deprecation warning in the node log.

### 2. Declarative `RosBridgeRegistry` (Zero Boilerplate for Standard Types)

* Add `RosBridgeRegistry` in `robotpipe_ros` mapping canonical ROS 2 type strings (e.g., `"sensor_msgs/msg/Image"`, `"sensor_msgs/msg/Imu"`, `"geometry_msgs/msg/PoseStamped"`, `"geometry_msgs/msg/Twist"`, `"std_msgs/msg/Float64"`, `"std_msgs/msg/String"`) to typed factory functions creating `RosSourceAdapter<MsgT>` and `RosSinkAdapter<MsgT>`.
* Add a generic executable `robotpipe_skill_runner` in `robotpipe_ros` that accepts `-p skill_yaml_path:=...` (plus parameter overrides) so users no longer write a new C++ `main()` for standard ROS 2 message types.
* Custom message types continue to work by registering additional factories in `RosBridgeRegistry` from the Skill package's C++ plugin.
* Existing executables (`visual_servoing_node`, `gesture_control_node`) remain intact during the transition.

### 3. Installable Skill Package Contract

* Each external Skill package is a standard `ament_cmake` (or `ament_python`) ROS 2 package installing:
  * `share/<pkg_name>/skill.yaml`
  * `share/<pkg_name>/pipeline.yaml`
  * optional `launch/` files and shared library exporting custom `Calculator`s (registered via `CalculatorRegistry`).
* Export an `ament_index` marker (`robotpipe_skills`) so `SkillManifestLoader` can resolve skills by `<pkg_name>/<skill_name>` without hardcoded filesystem paths.

### 4. Safety, Pre-Flight Validation & Observability

* **Pre-Flight Fail-Fast (`on_configure`):**
  1. Parse `skill.yaml` and `pipeline.yaml`.
  2. Verify every `ros_bindings` entry has a registered factory in `RosBridgeRegistry` and references an existing stream in the `Graph`.
  3. Run `GraphValidator::Validate` including `SidePacket` type checks.
  4. Return `CallbackReturn::FAILURE` with an actionable error message naming the offending stream, port, or topic if any check fails.
* **Runtime `SafetyWatchdog`:**
  * Tracks per-stream last-push timestamp, queue depth, and `DroppedCount()`, plus per-node `execution_count` and latency from `Graph::GetTelemetry()`.
  * Publishes `diagnostic_msgs/DiagnosticArray` on `/diagnostics` at `diagnostics_rate_hz`.
  * When `input_timeout_ms` or `sync_stall_timeout_ms` expires while `ACTIVE`, publishes a safe-stop message (e.g., zero `geometry_msgs/msg/Twist` on configured sinks), logs the stalled stream/node ID, and transitions the Skill to inactive/error state.
* **Traceability:**
  * Generate a `skill_execution_id` UUID per `ExecuteSkill` goal (or activation cycle) and include it in `SkillRunnerNode` and `SkillActionBridge` structured logs and action feedback/result status messages.

### 5. Documentation & Positioning Cleanup

* Update `README.md` to remove `C++20` and `Python 3.12 (pybind11)` from top-level badges/headlines (moving compiler/runtime versions to **Prerequisites**).
* Keep MediaPipe as a single-sentence inspiration note under **Motivation** / **Overview**.
* Split or clearly structure documentation into **Pipeline** (dataflow, `streams`, `nodes`, `sync_policy`, `subgraphs`, `Delay1Calculator`) and **Skill** (`skill.yaml`, `ros_bindings`, installable package layout, safety & orchestration integration).

---

## Alternatives Considered

### 1. Dynamic Untyped ROS 2 Message Blobs Everywhere
* **Approach:** Replace typed `RosSourceAdapter<MsgT>` / `RosSinkAdapter<MsgT>` with untyped `rclcpp::SerializedMessage` blobs across all streams so any topic type can be wired dynamically at runtime without registering C++ factories.
* **Reason Rejected:** Rejected by author: erases compile-time and pre-flight type validation, prevents `GraphValidator` from catching mismatched producer/consumer types before actuator commands run, and adds serialization overhead on every hop. The typed `RosBridgeRegistry` covers standard ROS 2 message types declaratively while preserving type-safety and zero-copy semantics.

### 2. Built-in Behavior Tree / Mission Orchestrator
* **Approach:** Add a state-machine or Behavior Tree engine directly inside RobotPipe to coordinate multi-step tasks such as patrolling or object collection.
* **Reason Rejected:** Rejected by author: duplicates existing ROS 2 standards (`Nav2`, `BehaviorTree.CPP`, `FlexBE`) instead of integrating with them. RobotPipe Skills remain scoped to parameterized dataflow capabilities exposed via `LifecycleNode` and `ExecuteSkill.action`, allowing external orchestrators to invoke them as leaf nodes.

### 3. Monolithic Single-File YAML (Pipeline = Skill)
* **Approach:** Keep the `v0.1.1` single-file schema where `skill_name:`, `streams:`, `nodes:`, and runtime ROS 2 configuration are mixed together.
* **Reason Rejected:** Rejected by author: leaves users unable to distinguish a reusable dataflow `Pipeline` from an installable robot `Skill`, makes reusing the same Pipeline across different robots/topic layouts require duplicating the entire graph YAML, and provides no dedicated location for `ros_bindings` or `safety` watchdog parameters.

### 4. Custom Parallel CLI Replacing `ros2` Tooling
* **Approach:** Build a full standalone `robotpipe` CLI ecosystem to replace `ros2 run`, `ros2 launch`, and `ros2 action`.
* **Reason Rejected:** Rejected by author: adds maintenance overhead and fragments standard ROS 2 workflows. The generic `robotpipe_skill_runner` executable integrates directly with standard `ros2 run` / `ros2 launch` / `ros2 action` commands.

---

## Detailed Implementation

### Phase 1: `Skill` Manifest, `RosBridgeRegistry`, and Generic Runner (`robotpipe_ros`)

1. **`robotpipe_ros/include/robotpipe/ros/ros_bridge_registry.hpp`** *(new)* & **`robotpipe_ros/src/ros_bridge_registry.cpp`** *(new)*:
   * Define `RosBridgeRegistry` singleton mapping ROS 2 message type strings (`"sensor_msgs/msg/Image"`, `"sensor_msgs/msg/Imu"`, `"geometry_msgs/msg/PoseStamped"`, `"geometry_msgs/msg/Twist"`, `"std_msgs/msg/Float64"`, `"std_msgs/msg/String"`) to typed `SourceAdapterInterface` and `SinkAdapterInterface` factory functions.
   * Include optional safe-stop publisher callbacks for sink adapters (e.g., publishing zero `geometry_msgs/msg/Twist` on deactivation or watchdog fault).
   * Why: eliminates per-skill C++ `main()` boilerplate for standard ROS 2 message types while preserving compile-time typed adapters.

2. **`robotpipe_ros/include/robotpipe/ros/skill_manifest.hpp`** *(new)* & **`robotpipe_ros/src/skill_manifest_loader.cpp`** *(new)*:
   * Define `SkillManifest`, `RosSourceBinding`, `RosSinkBinding`, `SafetyConfig`, and `ActionBinding` structs.
   * Implement `SkillManifestLoader::LoadFile(path)` and `LoadString(yaml)`:
     * Parses `skill.yaml`, resolves `pipeline:` path (relative to `skill.yaml` or via `ament_index`), parses `parameters`, `ros_bindings`, `safety`, and `action`.
     * Detects legacy single-file YAMLs (top-level `streams:`/`nodes:` without `ros_bindings:`), loads them as a `Pipeline` with a deprecation warning log.
   * Why: separates the Skill contract from the internal Pipeline graph while keeping `v0.1.1` YAML files working.

3. **`robotpipe_ros/include/robotpipe/ros/safety_watchdog.hpp`** *(new)* & **`robotpipe_ros/src/safety_watchdog.cpp`** *(new)*:
   * Monitor per-stream last-push timestamps, queue depth, and `DroppedCount()`, plus per-node execution count from `Graph::GetTelemetry()`.
   * Publish `diagnostic_msgs/msg/DiagnosticArray` on `/diagnostics` at `diagnostics_rate_hz`.
   * Trigger configured safe-stop callbacks and invoke node deactivation/error handling if `input_timeout_ms` or `sync_stall_timeout_ms` expires while `ACTIVE`.
   * Why: prevents silent stalls and stale perception commands from driving actuators.

4. **`robotpipe_ros/include/robotpipe/ros/skill_runner_node.hpp`** *(modify)* & **`robotpipe_ros/src/skill_runner_node.cpp`** *(modify)*:
   * Add `skill_execution_id` UUID generation on `on_activate()` / `ExecuteSkill` goal start and include it in structured logs.
   * Update `on_configure()` to load `skill.yaml` via `SkillManifestLoader`, inject `parameters` as `SidePacket`s, instantiate bridges from `RosBridgeRegistry`, validate all bindings and stream names fail-fast, and call `GraphValidator::Validate`.
   * Update `on_activate()` / `on_deactivate()` to start/stop `SafetyWatchdog` and emit safe-stop values on sinks when deactivating.
   * Why: makes `SkillRunnerNode` a self-contained, safety-enforced generic executor for any Skill manifest.

5. **`robotpipe_ros/src/robotpipe_skill_runner_main.cpp`** *(new)*:
   * Generic ROS 2 executable accepting `-p skill_yaml_path:=...` (plus optional parameter overrides) that instantiates `SkillRunnerNode`, runs lifecycle transitions, and spins.
   * Why: lets users run new Skills with standard `ros2 run robotpipe robotpipe_skill_runner` without writing C++.

6. **`robotpipe_ros/CMakeLists.txt`** *(modify)* & **`robotpipe_ros/package.xml`** *(modify)*:
   * Add `diagnostic_msgs` dependency, compile new `.cpp` sources, add `robotpipe_skill_runner` executable, and add `install(...)` rules for the new executable and headers.

### Phase 2: Migrate Reference Skills to Dual-YAML Layout (`robotpipe_skills`)

7. **`robotpipe_skills/config/visual_servoing/skill.yaml`** *(new)* & **`pipeline.yaml`** *(new)*:
   * Split `yolo_visual_servoing_skill.yaml` into pure `pipeline.yaml` (`streams`, `nodes`) and `skill.yaml` (`ros_bindings`, `parameters`, `safety`).
   * Keep legacy YAML file temporarily for backward-compatibility tests.

8. **`robotpipe_skills/config/gesture_control/skill.yaml`** *(new)* & **`pipeline.yaml`** *(new)*:
   * Split `gesture_robot_control.yaml` into pure `pipeline.yaml` (preserving `subgraphs:`) and `skill.yaml` (`ros_bindings`, `parameters`, `safety`).

### Phase 3: Tests (`robotpipe_ros/tests`)

9. **`robotpipe_ros/tests/test_skill_manifest.cpp`** *(new)*:
   * Test valid `skill.yaml` + `pipeline.yaml` loading, parameter-to-`SidePacket` mapping, missing/unknown `msg_type` fail-fast error, missing stream error, and legacy single-file YAML fallback with deprecation behavior.

10. **`robotpipe_ros/tests/test_safety_watchdog.cpp`** *(new)*:
    * Test `input_timeout_ms` stall detection triggering safe-stop zero-`Twist` publication and `/diagnostics` `ERROR` status.
    * Test `sync_stall_timeout_ms` detection when packets arrive but no sync matches occur.

11. **`robotpipe_ros/tests/CMakeLists.txt`** *(modify)*:
    * Register `test_skill_manifest` and `test_safety_watchdog`.

### Phase 4: Positioning & Documentation Cleanup

12. **`README.md`** *(modify)*:
    * Remove `C++20` and `Python 3.12 (pybind11)` from top-level badges and headline; keep compiler/runtime versions solely under **Prerequisites**.
    * Keep MediaPipe as a single-sentence design-inspiration note.
    * Lead with the **Graph-as-Policy** model: **Skills** (installable typed capabilities) wired by **Pipelines** (typed dataflow graphs) on ROS 2.

13. **`docs/PIPELINE_GUIDE.md`** *(modify)*:
    * Clearly separate the **Pipeline** section (`streams`, `nodes`, `sync_policy`, `subgraphs`, `Delay1Calculator`) from the **Skill** section (`skill.yaml`, `ros_bindings`, `safety`, installable package layout, `robotpipe_skill_runner`).

14. **`docs/designs/pipeline-vs-skill-separation.md`** *(update if finalized)*:
    * Keep the RFC aligned with the approved design decisions.
