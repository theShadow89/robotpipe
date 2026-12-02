# Guida alla Creazione delle Pipeline in RobotPipe

Questa guida spiega passo dopo passo come progettare, configurare, collegare a ROS 2 e validare una pipeline (**Skill**) in **RobotPipe**.

---

## 1. Concetti Fondamentali

Una pipeline RobotPipe è un grafo diretto di elaborazione dati composto da:

- **Stream (`PacketQueue`)**: canali tipizzati e thread-safe con capacità finita e politica di backpressure (`DropOldest`, `DropNewest`, `Block`).
- **Packet**: contenitore immutabile zero-copy (`shared_ptr`) associato a un `Timestamp` in nanosecondi.
- **Node (`GraphNode`)**: esegue un **`Calculator`** quando la sua politica di sincronizzazione (`InputStreamHandler`) è soddisfatta.
- **Side Packet**: parametri statici di configurazione (es. soglie, guadagni PID, path di modelli) passati al nodo prima di `Open()`.

---

## 2. Scegliere la Politica di Sincronizzazione (`sync_policy`)

Ogni nodo dichiara come sincronizzare i propri stream di ingresso:

| `sync_policy` | Comportamento | Parametri extra | Caso d'uso tipico |
|---|---|---|---|
| `PassThrough` | Esegue subito all'arrivo di un pacchetto (1 ingresso) | — | Filtri, detector, mapper singoli |
| `ExactTimeSync` | Attende pacchetti con `Timestamp` **identico** su tutti gli ingressi | — | Camere stereo hardware-synced |
| `ApproximateTimeSync` | Abbina pacchetti entro una finestra temporale di tolleranza | `slop_ms: 20` | Fusione **Camera (30 Hz) + IMU (100 Hz)** |
| `LatestOnly` | Uno stream `trigger` scatena l'esecuzione; gli altri forniscono l'ultimo valore | `trigger: "IMAGE"` | Controllo con stato giunti o odometria asincrona |

---

## 3. Creare una Pipeline in YAML (Passo-Passo)

### Struttura base

```yaml
skill_name: "MyPerceptionSkill"
version: "1.0.0"

streams:
  - name: "camera_frames"
    capacity: 30
    policy: "DropOldest"
  - name: "object_boxes"
    capacity: 30
    policy: "DropOldest"

nodes:
  - id: "detector"
    calculator: "YoloDetectorCalculator"
    inputs:
      IMAGE: "camera_frames"
    outputs:
      BOXES: "object_boxes"
    side_packets:
      BACKEND: "color_blob"
      TARGET_COLOR: "red"
      CONFIDENCE_THRESHOLD: 0.45
    sync_policy: "PassThrough"
```

### Esempio Multi-Sensore (Camera + IMU con `ApproximateTimeSync`)

Vedi [`robotpipe_skills/config/visual_inertial_fusion.yaml`](../robotpipe_skills/config/visual_inertial_fusion.yaml):

```yaml
  - id: "imu_fusion"
    calculator: "VisualInertialFusionCalculator"
    inputs:
      TARGET_POSE: "camera_poses"
      IMU: "imu_data"
    outputs:
      STABILIZED_POSE: "stabilized_poses"
      TILT_ANGLE_RAD: "tilt_angles"
    sync_policy: "ApproximateTimeSync"
    slop_ms: 20
```

> [!TIP]
> Imposta `slop_ms` leggermente superiore al semi-periodo del sensore più lento o al jitter atteso (es. per IMU a 100 Hz = 10 ms, `slop_ms: 20` garantisce l'abbinamento con ogni frame camera).

---

## 3B. Creare una Pipeline via Codice (C++20 e Python)

Oltre al formato dichiarativo YAML, puoi costruire qualsiasi grafo **interamente via codice** usando [`Graph`](../robotpipe_graph/include/robotpipe/graph/graph.hpp), [`GraphNode`](../robotpipe_graph/include/robotpipe/graph/graph_node.hpp) e gli handler di sincronizzazione.

### In C++20

```cpp
#include "robotpipe/graph/graph.hpp"
#include "robotpipe/core/approximate_time_sync_handler.hpp"
#include "robotpipe/skills/yolo_detector_calculator.hpp"
#include "robotpipe/skills/pose_estimator_calculator.hpp"
#include "robotpipe/skills/visual_inertial_fusion_calculator.hpp"

using namespace robotpipe::core;
using namespace robotpipe::graph;
using namespace robotpipe::skills;

Graph graph;

// 1. Dichiara gli stream
graph.AddStream("camera_frames", 30, OverflowPolicy::kDropOldest);
graph.AddStream("imu_data", 100, OverflowPolicy::kDropOldest);
graph.AddStream("boxes", 30, OverflowPolicy::kDropOldest);
graph.AddStream("cam_poses", 30, OverflowPolicy::kDropOldest);
graph.AddStream("stabilized_poses", 30, OverflowPolicy::kDropOldest);

// 2. Crea e configura i nodi
auto detector = std::make_unique<GraphNode>(
    "detector",
    std::make_unique<YoloDetectorCalculator>(),
    nullptr, // default: PassThroughHandler
    "YoloDetectorCalculator");
detector->ConnectInput("IMAGE", "camera_frames");
detector->ConnectOutput("BOXES", "boxes");
detector->SetSidePacket("TARGET_COLOR", Packet::Make<std::string>(Timestamp::Min(), "red"));

auto pose = std::make_unique<GraphNode>(
    "pose", std::make_unique<PoseEstimatorCalculator>(), nullptr, "PoseEstimatorCalculator");
pose->ConnectInput("BOXES", "boxes");
pose->ConnectOutput("TARGET_POSE", "cam_poses");

auto fusion = std::make_unique<GraphNode>(
    "imu_fusion",
    std::make_unique<VisualInertialFusionCalculator>(),
    std::make_unique<ApproximateTimeSyncHandler>(ApproximateTimeSyncHandler::FromMilliseconds(20)),
    "VisualInertialFusionCalculator");
fusion->ConnectInput("TARGET_POSE", "cam_poses");
fusion->ConnectInput("IMU", "imu_data");
fusion->ConnectOutput("STABILIZED_POSE", "stabilized_poses");

// 3. Aggiungi al grafo e avvia i worker asincroni
graph.AddNode(std::move(detector));
graph.AddNode(std::move(pose));
graph.AddNode(std::move(fusion));
graph.Start(2);
```

Puoi anche comporre sottografi programmaticamente con [`SubgraphCalculator`](../robotpipe_graph/include/robotpipe/graph/subgraph_calculator.hpp):

```cpp
auto sub_calc = std::make_unique<SubgraphCalculator>(
    child_graph,
    std::unordered_map<std::string, std::string>{{"SUB_IN", "child_in"}},
    std::unordered_map<std::string, std::string>{{"SUB_OUT", "child_out"}},
    "MySubgraph");
auto sub_node = std::make_unique<GraphNode>("sub_stage", std::move(sub_calc));
sub_node->ConnectInput("SUB_IN", "parent_in");
sub_node->ConnectOutput("SUB_OUT", "parent_out");
parent_graph.AddNode(std::move(sub_node));
```

### In Python (`robotpipe`)

```python
import robotpipe as rp

g = rp.Graph()
g.AddStream("in_stream", 10, rp.OverflowPolicy.DropOldest)
g.AddStream("out_stream", 10, rp.OverflowPolicy.DropOldest)

node = rp.GraphNode("my_node", MyCustomCalculator(), rp.PassThroughHandler(), "MyCustomCalculator")
node.ConnectInput("IN", "in_stream")
node.ConnectOutput("OUT", "out_stream")
g.AddNode(node)

# Oppure per annidare un sottografo:
# g.AddSubgraphNode("sub", child_graph, {"X": "s_in"}, {"Y": "s_out"}, {"X": "in_stream"}, {"Y": "out_stream"})

g.Open()
g.PushInput("in_stream", rp.Packet.MakeInt(42, rp.Timestamp.FromMilliseconds(10)))
while g.Step():
    pass
ok, pkt = g.PopOutput("out_stream", 50)
```

> [!NOTE]
> Anche con [`SkillRunnerNode`](../robotpipe_ros/include/robotpipe/ros/skill_runner_node.hpp) in ROS 2 puoi popolare `runner->GetGraph()` direttamente via codice (o usare `SetInlineYaml(...)`) prima di chiamare `configure()` e `activate()`.

---

## 4. Composizione Gerarchica con Subgraph

Per mantenere le pipeline modulari e riutilizzabili, puoi incapsulare interi grafi come nodi `SubgraphCalculator` in due modi:

### A) Subgraph Inline (`subgraphs:` + `subgraph:`)

Vedi [`robotpipe_skills/config/gesture_robot_control.yaml`](../robotpipe_skills/config/gesture_robot_control.yaml):

```yaml
subgraphs:
  hand_perception:
    inputs:
      IMAGE: "cam_in"
    outputs:
      GESTURE: "gesture_out"
    streams:
      - name: "cam_in"
      - name: "gesture_out"
    nodes:
      - id: "gesture_detector"
        calculator: "HandGestureDetectorCalculator"
        inputs: { IMAGE: "cam_in" }
        outputs: { GESTURE: "gesture_out" }

streams:
  - name: "camera_frames"
  - name: "detected_gestures"

nodes:
  - id: "perception_stage"
    subgraph: "hand_perception"
    inputs:
      IMAGE: "camera_frames"
    outputs:
      GESTURE: "detected_gestures"
    side_packets:
      # Override mirato su un nodo interno: <node_id>.<TAG>
      gesture_detector.MIN_AREA: 1500.0
```

### B) Subgraph da File Esterno (`subgraph_file:`)

```yaml
nodes:
  - id: "perception_stage"
    subgraph_file: "subgraphs/hand_perception.yaml"
    inputs:
      IMAGE: "camera_frames"
    outputs:
      GESTURE: "detected_gestures"
```

---

## 5. Feedback Loop con `Delay1Calculator` (Z⁻¹)

Il `GraphValidator` blocca i cicli causali per prevenire deadlock. Se hai bisogno di un anello di retroazione (es. filtro esponenziale o controllore con stato precedente), inserisci un **`Delay1Calculator`**:

```yaml
  - id: "state_delay"
    calculator: "Delay1Calculator"
    inputs:
      INPUT: "current_state"
    outputs:
      OUTPUT: "prev_state"
    side_packets:
      INITIAL_VALUE: 0.0
      PRIME_ON_OPEN: true
```

---

## 6. Scrivere un Custom `Calculator`

### In C++20

```cpp
#include "robotpipe/core/calculator.hpp"
#include "robotpipe/graph/calculator_registry.hpp"

class GainCalculator : public robotpipe::core::Calculator {
public:
    robotpipe::core::Status InitContract(robotpipe::core::CalculatorContract* contract) override {
        auto s1 = contract->AddInput<double>("IN");
        if (!s1.ok()) return s1;
        auto s2 = contract->AddOutput<double>("OUT");
        if (!s2.ok()) return s2;
        return contract->AddSidePacket<double>("GAIN", /*optional=*/true);
    }

    robotpipe::core::Status Open(robotpipe::core::CalculatorContext* ctx) override {
        if (ctx->HasSidePacket("GAIN")) {
            gain_ = ctx->SidePacket("GAIN").Get<double>();
        }
        return robotpipe::core::Status::Ok();
    }

    robotpipe::core::Status Process(robotpipe::core::CalculatorContext* ctx) override {
        double val = ctx->Input("IN").Get<double>();
        return ctx->Output("OUT",
            robotpipe::core::Packet::Make<double>(ctx->InputTimestamp(), val * gain_));
    }

private:
    double gain_{1.0};
};
```

Registra il calculator prima di chiamare `YamlParser::ParseFile`:

```cpp
robotpipe::graph::CalculatorRegistry::Instance().Register(
    "GainCalculator",
    []() { return std::make_unique<GainCalculator>(); });
```

### In Python (`robotpipe`)

```python
import robotpipe as rp

class GainCalculator(rp.Calculator):
    def InitContract(self, contract):
        contract.AddAnyInput("IN")
        contract.AddAnyOutput("OUT")
        return rp.Status.Ok()

    def Process(self, ctx):
        val = ctx.Input("IN").as_double()
        return ctx.Output("OUT", rp.Packet.MakeDouble(val * 2.0, ctx.InputTimestamp()))

rp.CalculatorRegistry.Instance().Register("GainCalculator", lambda: GainCalculator())
```

---

## 7. Collegare la Pipeline ai Topic ROS 2 (`SkillRunnerNode`)

Usa [`SkillRunnerNode`](../robotpipe_ros/include/robotpipe/ros/skill_runner_node.hpp) per collegare i topic ROS 2 agli stream del grafo senza modificare i `Calculator`:

```cpp
auto node = std::make_shared<robotpipe::ros::SkillRunnerNode>("my_skill_runner");
node->set_parameter(rclcpp::Parameter("skill_yaml_path", "/path/to/skill.yaml"));

// Topic ROS 2 -> Stream di ingresso del grafo
node->RegisterSourceBridge<sensor_msgs::msg::Image>("/camera/image_raw", "camera_frames", rclcpp::SensorDataQoS());
node->RegisterSourceBridge<sensor_msgs::msg::Imu>("/imu/data", "imu_data", rclcpp::QoS(100));

// Stream di uscita del grafo -> Topic ROS 2
node->RegisterSinkBridge<geometry_msgs::msg::Twist>("/cmd_vel", "robot_cmd_vel", rclcpp::QoS(10));

node->configure();
node->activate();
```

---

## 8. Validazione, Visualizzazione, Telemetria e Record/Replay

- **Validazione statica pre-esecuzione**: `GraphValidator::Validate(graph)` viene invocato automaticamente da `graph.Open()` e controlla tipi dei port, stream mancanti, side packet obbligatori e cicli illegali.
- **Export visuale (DOT / Mermaid)**:
  ```cpp
  std::string mermaid = graph.ToMermaid();
  std::string dot = graph.ToDot();
  ```
- **Telemetria per-nodo**:
  ```cpp
  auto telemetry = graph.GetTelemetry();
  // telemetry.nodes["imu_fusion"].execution_count
  // telemetry.nodes["imu_fusion"].MeanExecutionTimeUs()
  ```
- **Record & Replay deterministico**:
  ```cpp
  auto recorder = std::make_shared<robotpipe::graph::GraphRecorder>();
  recorder->Start("/tmp/session.rprec");
  graph.AttachRecorder(recorder, {"detected_gestures"});
  // ... esecuzione ...
  recorder->Stop();

  robotpipe::graph::GraphReplayer replayer;
  replayer.LoadFromFile("/tmp/session.rprec");
  replayer.ReplayAllSync(graph);
  ```

---

## Checklist Rapida per Nuove Pipeline

1. Definisci tutti gli `streams` con capacità e policy adeguate alla frequenza dei sensori.
2. Verifica i nomi esatti dei port (`inputs` / `outputs` / `side_packets`) rispetto a `InitContract()` di ogni `Calculator`.
3. Usa `ApproximateTimeSync` + `slop_ms` quando unisci sensori con clock o frequenze diverse (es. Camera + IMU).
4. Raggruppa blocchi logici (es. percezione vs controllo) con `subgraphs:` per poterli testare e riutilizzare separatamente.
5. Esporta con `ToMermaid()` e verifica la telemetria con `GetTelemetry()` durante i test.
