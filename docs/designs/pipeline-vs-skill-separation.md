# RobotPipe: Separating Pipelines from Robot Skills and Enabling Zero-Code Skill Execution

* **Author:** Stefano
* **Date:** 2026-12-13
* **Status:** Superseded by the approved design, [`pipeline-vs-skill-separation-design.md`](pipeline-vs-skill-separation-design.md), and implemented except for TF frame checks

## Overview

RobotPipe enables robotics developers to build, configure, and run **Robot Skills** (such as visual servoing, gesture-based control, patrolling, or object collection) on top of deterministic **dataflow Pipelines** in ROS 2. Today, the codebase and documentation conflate the two concepts: YAML files use `skill_name:` for raw `streams`/`nodes` graphs, `SkillRunnerNode` directly parses a `Graph`, and C++ executables hardcode ROS 2 topic bridges.

This brief defines how to:
1. Establish a strict conceptual and architectural boundary between **Pipeline** (the internal graph, synchronization, and calculator execution engine) and **Skill** (a configurable, runnable robot capability built on top of a pipeline).
2. Clean up project positioning by removing C++ compiler version details from headlines/badges and keeping MediaPipe strictly as a brief design-inspiration note.
3. Identify the minimal, highest-leverage features needed next so users can run and configure Skills without writing C++ boilerplate.

---

## Analysis

### 1. Core Architectural Tension: `Pipeline` vs. `Skill`
All review lenses converged on the same structural flaw: `robotpipe` currently treats a `Pipeline` and a `Skill` as the same thing.
* **Runtime Ambiguity:** A first-time ROS 2 user does not know whether a Skill is a ROS 2 Node, a `LifecycleNode`, an Action server (`ExecuteSkill`), or a YAML graph.
* **Resource & Control Risks:** Running multiple Skills independently (e.g., switching from patrolling to object collection) would duplicate camera/sensor subscriptions and inference if each Skill owns an isolated Pipeline. Furthermore, asynchronous packet queues can feed stale perception data into actuator commands unless bounded-rate control and `DropOldest` backpressure are enforced at the Skill boundary.
* **YAGNI Warning:** The Zoom-Out review warns against turning RobotPipe into a full Behavior Tree or navigation orchestrator (`Nav2` and `BehaviorTree.CPP` already own multi-step task state machines). A RobotPipe `Skill` should remain scoped to a **packaged, parameterized perception-action pipeline** exposed via ROS 2 `LifecycleNode` / `ExecuteSkill.action` so external orchestrators can call it as a leaf node.

### 2. Core Contradiction (Inventive Analysis)
* **Contradiction:** Users want **zero-friction configurability** (mapping any robot's ROS 2 topics and parameters to a ready-to-use Skill via YAML without touching C++), **versus** **compile-time type safety and low-latency performance** of strongly-typed `rclcpp` C++ message bridges (`RosSourceAdapter<MsgT>`, `RosSinkAdapter<MsgT>`).
* **Resolution Patterns:**
  1. **Canonical Port Boundary (Extraction + Intermediary):** Keep Pipelines and Calculators strictly on canonical domain types (`Image`, `BoundingBox`, `HandGesture`, `Twist`), and isolate ROS 2 message binding at the Skill boundary.
  2. **Declarative Bridge Registry / Codegen:** Instead of hand-writing `visual_servoing_node.cpp` and `gesture_control_node.cpp` for every new Skill, a generic `SkillRunnerNode` (or build-time/registry adapter) can bind standard ROS 2 message types (`sensor_msgs/Image`, `sensor_msgs/Imu`, `geometry_msgs/Twist`, `geometry_msgs/PoseStamped`, `sensor_msgs/LaserScan`, `nav_msgs/Odometry`) declaratively from `skill.yaml`.
* **Ideal Final Result (IFR):** A user drops in a `skill.yaml` mapping their robot's ROS 2 topics and parameters to a Pipeline's ports and launches it with one command, getting full C++ DDS performance and type-checked validation with zero manual C++ bridge code.

### 3. Observability & Pre-Flight Gaps
* **Silent Stalls:** `SkillRunnerNode` currently logs node/stream counts only at `on_configure`. If `ApproximateTimeSync` stops matching or `DropOldest` drops every frame, the Skill appears `ACTIVE` while doing nothing.
* **Traceability:** `ExecuteSkill` goal UUIDs are not propagated into `Graph` or `Calculator` logs, making runtime debugging difficult.
* **Startup Validation:** Missing required ROS 2 topics or TF frames cause silent hangs instead of fast, actionable startup errors.

### 4. Positioning & Documentation Cleanup
* Remove `C++20` and `Python 3.12` from top-level `README.md` headlines and badges; keep toolchain versions in a dedicated **Requirements / Build** section.
* Remove "analogous to Tasks" and MediaPipe mental models from the core Skill definition; keep MediaPipe as a single-sentence inspiration note.
* State a clear decision rule for users: *"Configure or compose **Skills** for robot behavior and parameters; drop down to **Pipelines** only when adding new sensor/processing nodes or changing data synchronization."*

---

## Goals vs. Non-Goals

### In-Scope Goals
* **Clear Two-Tier Model:** Separate `pipeline.yaml` (pure graph: `streams`, `nodes`, `sync_policy`, `subgraphs`) from `skill.yaml` (name, pipeline reference, `ros_bindings` for topics/QoS, `parameters` mapped to `SidePacket`s, and `ExecuteSkill` action/feedback mapping), with backward-compatible support for legacy single-file YAMLs.
* **Generic Declarative `SkillRunner`:** Eliminate the need to write a new C++ `main()` executable for standard ROS 2 message types by supporting declarative `ros_bindings` in `SkillRunnerNode`.
* **Positioning & Docs Overhaul:** Clean `README.md` (no C++ version in headlines/badges, MediaPipe only as inspiration) and separate/clarify Pipeline vs. Skill documentation.
* **Pre-Flight & Runtime Observability:** Fail fast on missing/mismatched `ros_bindings` or `SidePacket` types, and expose per-stream drop counts / sync match rates via ROS 2 diagnostics or `ExecuteSkill` feedback.

### Out-of-Scope Non-Goals
* **No Behavior Tree / Task Orchestrator:** RobotPipe will not replace `Nav2` or `BehaviorTree.CPP` for multi-step mission planning.
* **No Speculative Hardware-Specific Skills:** Do not add monolithic `patrolling` or `object_collection` stacks tied to specific grippers/nav stacks; keep `robotpipe_skills` focused on configurable reference templates.
* **No Custom `ros2` CLI Replacement:** Lean on standard `ros2 run` / `ros2 launch` / `ros2 action` rather than building a parallel CLI ecosystem.

---

## Alternatives Weighed
* **Dynamic Untyped ROS 2 Blobs:** Erasing all ROS 2 message types to `SerializedMessage` everywhere would allow arbitrary runtime topic binding, but destroys compile-time/pre-flight type safety and adds serialization overhead. Rejected in favor of a typed registry of common ROS 2 adapters + canonical domain types.
* **Full Behavior-Tree Engine Inside RobotPipe:** Rejected to avoid reinventing `BehaviorTree.CPP` and `Nav2`; `ExecuteSkill.action` already allows external orchestrators to invoke RobotPipe Skills as leaf nodes.

---

## Key Decisions & Staging for Next Steps
1. **Terminology Contract:** `Pipeline` = dataflow graph & sync (`robotpipe_core`, `robotpipe_graph`); `Skill` = parameterized, ROS 2-bound robot capability (`robotpipe_ros`, skill packages).
2. **Integration Over Reimplementation:** RobotPipe does not replicate `Nav2`, `BehaviorTree.CPP`, or mission orchestrators. Skills expose standard ROS 2 `LifecycleNode` and `ExecuteSkill` action interfaces so external orchestrators integrate them as leaf nodes.
3. **Installable Skill Packages:** Each Skill is an independent, installable package (containing `skill.yaml`, `pipeline.yaml`, optional custom `Calculator`s, and documentation) separate from the core framework.
4. **Safety by Default (Non-Negotiable):**
   - Pre-flight fail-fast validation of `ros_bindings`, message types, QoS, TF frames, and `SidePacket` contracts before activation.
   - Bounded backpressure (`DropOldest`) on perception streams so stale frames cannot drive actuators.
   - Runtime watchdog & diagnostics (`/diagnostics` + `ExecuteSkill` feedback) detecting sync stalls or missing sensor streams, triggering safe stop / `deactivate()` (e.g., zero velocity output).
5. **Positioning & Docs:** Remove C++ version details from headlines/badges and keep MediaPipe strictly as a brief inspiration note.
6. **Next Implementation Candidates (for `/egm-draft`):**
   - Installable Skill package layout & discovery contract (`skill.yaml` + `ros_bindings` in `SkillRunnerNode`).
   - Safety layer: pre-flight checks, stream/sync watchdog, and safe-stop on deactivation/fault.
   - `README.md` & `docs/` positioning cleanup (Pipeline vs. Skill, no C++ version in headlines, MediaPipe as inspiration only).
