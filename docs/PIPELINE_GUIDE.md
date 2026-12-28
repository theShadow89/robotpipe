# Guida a Pipeline e Skill in RobotPipe

RobotPipe distingue due concetti:

| | Pipeline | Skill |
|---|---|---|
| **Cos'è** | Il grafo che elabora i dati | Una capacità del robot, pronta da eseguire su ROS 2 |
| **File** | `pipeline.yaml` | `skill.yaml`, che fa riferimento a una Pipeline |
| **Contiene** | Stream, nodi, sincronizzazione, subgraph | Topic, parametri, sicurezza, action |
| **Conosce ROS 2** | No | Sì |

**Quale modificare?** Lavora sulla **Skill** per adattare topic, parametri e sicurezza al tuo robot. Passa alla **Pipeline** solo per cambiare i nodi di elaborazione o la sincronizzazione dei dati.

- [Parte 1: Pipeline](#parte-1-pipeline)
- [Parte 2: Skill](#parte-2-skill)
- [Checklist](#checklist)

---

## Parte 1: Pipeline

### 1.1 Concetti

Una Pipeline è un grafo diretto di elaborazione dati composto da:

- **Stream (`PacketQueue`)**: canali tipizzati e thread-safe con capacità finita e politica di backpressure (`DropOldest`, `DropNewest`, `Block`).
- **Packet**: contenitore immutabile zero-copy (`shared_ptr`) associato a un `Timestamp` in nanosecondi.
- **Node (`GraphNode`)**: esegue un **`Calculator`** quando la sua politica di sincronizzazione (`InputStreamHandler`) è soddisfatta.
- **Side Packet**: parametri statici di configurazione (es. soglie, guadagni PID, path di modelli) passati al nodo prima di `Open()`. Una Skill li espone come `parameters`.

### 1.2 Scegliere la politica di sincronizzazione (`sync_policy`)

Ogni nodo dichiara come sincronizzare i propri stream di ingresso:

| `sync_policy` | Comportamento | Parametri extra | Caso d'uso tipico |
|---|---|---|---|
| `PassThrough` | Esegue subito all'arrivo di un pacchetto (1 ingresso) | — | Filtri, detector, mapper singoli |
| `ExactTimeSync` | Attende pacchetti con `Timestamp` **identico** su tutti gli ingressi | — | Camere stereo hardware-synced |
| `ApproximateTimeSync` | Abbina pacchetti entro una finestra temporale di tolleranza | `slop_ms: 20` | Fusione **Camera (30 Hz) + IMU (100 Hz)** |
| `LatestOnly` | Uno stream `trigger` scatena l'esecuzione; gli altri forniscono l'ultimo valore | `trigger: "IMAGE"` | Controllo con stato giunti o odometria asincrona |

Una `sync_policy` o una `policy` di stream sconosciuta fa fallire il caricamento. Le `policy` valide sono `DropOldest` (predefinita), `DropNewest` e `Block`.

### 1.3 Scrivere una Pipeline in YAML

#### Struttura base

```yaml
name: "my_perception"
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

#### Esempio Multi-Sensore (Camera + IMU con `ApproximateTimeSync`)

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

> [!NOTE]
> In `pipeline.yaml` non compaiono topic ROS 2, QoS o regole di sicurezza: appartengono a `skill.yaml` (Parte 2).

### 1.4 Costruire una Pipeline via codice (C++ e Python)

Oltre al formato dichiarativo YAML, puoi costruire qualsiasi grafo **interamente via codice** usando [`Graph`](../robotpipe_graph/include/robotpipe/graph/graph.hpp), [`GraphNode`](../robotpipe_graph/include/robotpipe/graph/graph_node.hpp) e gli handler di sincronizzazione.

#### In C++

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

#### In Python (`robotpipe`)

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

### 1.5 Composizione gerarchica con i subgraph

Per mantenere le pipeline modulari e riutilizzabili, puoi incapsulare interi grafi come nodi `SubgraphCalculator` in due modi:

#### A) Subgraph Inline (`subgraphs:` + `subgraph:`)

Vedi [`gesture_control/pipeline.yaml`](../robotpipe_skills/config/gesture_control/pipeline.yaml):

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

#### B) Subgraph da File Esterno (`subgraph_file:`)

```yaml
nodes:
  - id: "perception_stage"
    subgraph_file: "subgraphs/hand_perception.yaml"
    inputs:
      IMAGE: "camera_frames"
    outputs:
      GESTURE: "detected_gestures"
```

### 1.6 Anelli di retroazione con `Delay1Calculator` (Z⁻¹)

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

### 1.7 Scrivere un `Calculator`

#### In C++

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

Registralo con il nome da usare nel YAML:

```cpp
ROBOTPIPE_REGISTER_CALCULATOR("GainCalculator", GainCalculator);
```

La macro registra il `Calculator` quando la libreria che lo contiene viene caricata. Una Skill la carica con `libraries` (vedi [2.5](#25-creare-un-pacchetto-skill-installabile)).

> [!IMPORTANT]
> `Open()` viene chiamato a ogni riavvio della Pipeline: reimposta lì lo stato accumulato, come contatori e filtri.

#### In Python (`robotpipe`)

```python
import robotpipe as rp

class GainCalculator(rp.Calculator):
    def InitContract(self, contract):
        contract.AddAnyInput("IN")
        contract.AddAnyOutput("OUT")
        return rp.Status.Ok()

    def Process(self, ctx):
        val = ctx.Input("IN").as_float()
        return ctx.Output("OUT", rp.Packet.MakeFloat(val * 2.0, ctx.InputTimestamp()))

rp.CalculatorRegistry.Instance().Register("GainCalculator", lambda: GainCalculator())
```

### 1.8 Validazione, visualizzazione, telemetria e record/replay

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

## Parte 2: Skill

Una Skill rende una Pipeline utilizzabile su un robot. La descrive il file `skill.yaml`, che `robotpipe_skill_runner` esegue senza bisogno di scrivere un `main()` in C++.

### 2.1 Eseguire una Skill

```bash
ros2 run robotpipe robotpipe_skill_runner --ros-args \
  -p skill_yaml_path:=robotpipe_skills/visual_servoing
```

`skill_yaml_path` accetta:

- `<pacchetto>/<skill>`, per una Skill installata;
- il percorso di un file `skill.yaml`.

Parametri e topic si cambiano all'avvio, senza modificare i file:

```bash
ros2 run robotpipe robotpipe_skill_runner --ros-args \
  -p skill_yaml_path:=robotpipe_skills/visual_servoing \
  -p skill_parameters.visual_servoing.DESIRED_DISTANCE:=1.2 \
  -r /camera/image_raw:=/front_camera/image \
  -r /cmd_vel:=/robot/cmd_vel
```

> [!WARNING]
> Sono modificabili solo i parametri elencati in `parameters` del `skill.yaml`. Un altro nome passato con `-p` viene ignorato senza errori.

Per provare `visual_servoing` in simulazione, senza robot, installa `ros-jazzy-ros-gz` ed esegui il comando qui sotto. Con `headless:=true` Gazebo parte senza finestra.

```bash
ros2 launch robotpipe_skills visual_servoing_sim.launch.py
```

`visual_servoing` riconosce il bersaglio dal colore. Per usare un modello ONNX aggiungi `-p skill_parameters.yolo_detector.MODEL_PATH:=<file>` e scegli la classe con `yolo_detector.TARGET_CLASS_ID`. Sono supportati i formati di YOLOv5 e YOLOv8 (anche v9 e 11), riconosciuti in automatico; `yolo_detector.MODEL_FORMAT` li impone. I modelli con soppressione dei duplicati integrata, come YOLOv10, non sono supportati.

Skill fornite con RobotPipe:

| Skill | Cosa fa | File |
|---|---|---|
| `robotpipe_skills/visual_servoing` | Porta il robot a una distanza fissata da un oggetto visto dalla camera | [`visual_servoing/`](../robotpipe_skills/config/visual_servoing/) |
| `robotpipe_skills/gesture_control` | Guida il robot con i gesti della mano | [`gesture_control/`](../robotpipe_skills/config/gesture_control/) |

### 2.2 Scrivere `skill.yaml`

Questo esempio adatta la Pipeline di visual servoing a un altro robot, senza copiarla:

<!-- example: my_robot_skill.yaml -->
```yaml
skill_name: "approach_target"
version: "1.0.0"
pipeline: "package://robotpipe_skills/config/visual_servoing/pipeline.yaml"
libraries: ["robotpipe_skills"]

parameters:
  yolo_detector.TARGET_COLOR: "blue"
  pose_estimator.REAL_OBJECT_WIDTH: 0.30
  visual_servoing.DESIRED_DISTANCE: 0.8

ros_bindings:
  sources:
    - stream: "camera_frames"
      topic: "/front_camera/image"
      msg_type: "sensor_msgs/msg/Image"
      qos: "sensor_data"
      max_age_ms: 500
  sinks:
    - stream: "robot_cmd_vel"
      topic: "/robot/cmd_vel"
      msg_type: "geometry_msgs/msg/Twist"
      safe_stop_value: "zero"
      command_timeout_ms: 500
      max_age_ms: 500

safety:
  input_timeout_ms: 2000

action:
  feedback_stream: "telemetry_error"
  convergence_threshold: 0.05
  timeout_ms: 30000
```

| Campo | Significato |
|---|---|
| `skill_name`, `version` | Nome e versione della Skill. |
| `pipeline` | Obbligatorio. Percorso relativo a `skill.yaml`, assoluto, oppure `package://<pacchetto>/<percorso>`. |
| `libraries` | Librerie da caricare prima della Pipeline, con i `Calculator` o i tipi ROS della Skill. `foo` indica `libfoo.so`; un nome con `/` è un percorso. |
| `parameters` | Valori predefiniti dei side packet. La chiave è `<nodo>.<TAG>`, `<nodo subgraph>.<nodo interno>.<TAG>`, oppure `<TAG>` per tutti i nodi. |
| `ros_bindings.sources` | Topic in ingresso. `required: false` esclude il topic da `input_timeout_ms`; `max_age_ms` scarta i messaggi vecchi. |
| `ros_bindings.sinks` | Topic in uscita, con le eventuali regole di arresto. |
| `required_transforms` | Trasformate TF senza le quali la Skill non parte (vedi [2.3](#23-sicurezza)). |
| `safety` | Controlli durante l'esecuzione (vedi [2.3](#23-sicurezza)). |
| `action` | Facoltativo: espone la Skill come action (vedi [2.4](#24-usare-la-skill-da-un-orchestratore)). |

`qos` vale `default` (affidabile, coda di 10) o `sensor_data`. I tipi di messaggio disponibili sono:

- `sensor_msgs/msg/Image` e `sensor_msgs/msg/Imu`
- `geometry_msgs/msg/PoseStamped` e `geometry_msgs/msg/Twist`
- `std_msgs/msg/Float64` e `std_msgs/msg/String`

Lo stream deve trasportare lo stesso tipo di messaggio del topic. Per esempio, uno stream di `double` non si collega a un topic `Float64`.

### 2.3 Sicurezza

**Prima dell'avvio** la configurazione fallisce, con un messaggio che indica il problema, in presenza di:

- chiavi sconosciute nel `skill.yaml`;
- stream inesistenti;
- tipi di messaggio non supportati o incompatibili;
- parametri che nessun `Calculator` accetta;
- errori nel grafo.

**All'attivazione** la Skill non parte se:

- i nodi già presenti su un topic obbligatorio in ingresso, o su un topic in uscita, usano tutti un altro tipo di messaggio (per esempio `TwistStamped` invece di `Twist`) o un QoS incompatibile;
- manca una trasformata TF elencata in `required_transforms`. La Skill la attende per `safety.transform_timeout_ms` (predefinito: 10 secondi).

```yaml
required_transforms:
  - {from: "camera_optical_frame", to: "base_link"}
```

Il controllo TF verifica che i due frame siano collegati, non che la posizione della camera sia giusta. Se un nodo incompatibile compare dopo l'avvio, il runner lo segnala nei log e nel motivo dell'arresto.

**Durante l'esecuzione** ogni controllo si attiva solo se ne imposti il tempo limite:

| Impostazione | Quando interviene | Effetto |
|---|---|---|
| `max_age_ms` (nel source) | Un messaggio ha un timestamp più vecchio del limite, o altrettanto nel futuro | Scarta il messaggio, che non conta come ricevuto. |
| `max_age_ms` (nel sink) | Un comando deriva da dati più vecchi del limite, per esempio perché il detector è lento | Scarta il comando. |
| `command_timeout_ms` (nel sink) | Non arrivano nuovi comandi, per esempio perché il bersaglio è uscito dall'immagine | Pubblica zero. La Skill resta attiva e riprende al comando successivo. |
| `safety.input_timeout_ms` | Un ingresso obbligatorio smette di arrivare | Pubblica zero e disattiva la Skill. |
| `safety.startup_timeout_ms` | Dopo l'avvio non arriva ancora nessun ingresso. Vale solo con `input_timeout_ms`; predefinito: 10 secondi, `0` per attendere senza limite | Pubblica zero e disattiva la Skill. |
| `safety.sync_stall_timeout_ms` | Un nodo con più ingressi riceve pacchetti ma non riesce ad abbinarli | Pubblica zero e disattiva la Skill. |

`max_age_ms` confronta il timestamp dei messaggi con l'orologio del runner:

- se camera e runner sono su computer diversi, sincronizza gli orologi (per esempio con `chrony`), altrimenti i messaggi vengono scartati;
- in simulazione avvia il runner con `use_sim_time:=true`;
- nel source serve un messaggio con `header`. Se il driver lascia il timestamp a zero, l'età non è verificabile e il runner lo segnala.

Da solo `max_age_ms` non ferma il robot: abbinalo a `command_timeout_ms`, che pubblica zero quando i comandi vengono scartati.

Collegarsi a un topic può richiedere qualche secondo: per questo l'avvio ha un limite proprio. Dal primo messaggio ricevuto, su qualsiasi ingresso, vale `input_timeout_ms` per tutti gli ingressi obbligatori.

`safe_stop_value: "zero"` fa pubblicare il valore zero anche quando la Skill viene disattivata o il runner termina con Ctrl+C. È disponibile per `Twist` e `Float64`. Se manca, l'ultimo comando resta in vigore e il runner lo segnala con un avviso.

> [!CAUTION]
> L'arresto è un messaggio pubblicato dal processo: non può partire se il processo viene ucciso o la rete cade. Mantieni sul robot un timeout dei comandi e un arresto di emergenza indipendenti.

Dopo un arresto per timeout, risolvi la causa e riattiva la Skill:

```bash
ros2 lifecycle set /robotpipe_skill_runner activate
```

Lo stato è pubblicato su `/diagnostics` con la frequenza `safety.diagnostics_rate_hz` (predefinita: 2 Hz). Comprende i pacchetti scartati, le esecuzioni e gli errori di ogni nodo. Lo `skill_execution_id`, presente anche nei log, distingue un'esecuzione dall'altra.

### 2.4 Usare la Skill da un orchestratore

Il runner è un `LifecycleNode`. Senza la sezione `action` si attiva subito; con `action` resta in attesa di goal `ExecuteSkill`, che Nav2, BehaviorTree.CPP o la riga di comando possono inviare:

```bash
ros2 action send_goal --feedback /execute_skill robotpipe_msgs/action/ExecuteSkill \
  "{skill_name: approach_target, side_packet_keys: [visual_servoing.DESIRED_DISTANCE], side_packet_values: ['1.05']}"
```

I parametri del goal valgono solo per quell'esecuzione. L'esito dipende da questi campi:

| Campo di `action` | Predefinito | Significato |
|---|---|---|
| `name` | `execute_skill` | Nome della action. |
| `feedback_stream` | obbligatorio | Stream di `double`, pubblicato come `metric_value`. |
| `convergence_threshold` | `0.01` | Il goal riesce quando il valore assoluto della metrica resta entro questa soglia. |
| `required_convergence_cycles` | `5` | Quante letture consecutive devono rispettare la soglia. |
| `timeout_ms` | `10000` | Durata massima, dopo la quale il goal fallisce. |
| `feedback_rate_hz` | `20` | Frequenza del feedback. |

Il goal fallisce anche in caso di arresto di sicurezza. Alla fine di ogni goal la Skill viene disattivata.

### 2.5 Creare un pacchetto Skill installabile

Una Skill si distribuisce come un normale pacchetto ROS 2, senza modificare RobotPipe. Questo pacchetto limita la velocità dei comandi:

```
speed_limiter/
├── package.xml
├── CMakeLists.txt
├── skill.yaml
├── pipeline.yaml
└── src/speed_limiter_calculator.cpp    # solo se servono Calculator propri
```

<!-- example: speed_limiter/package.xml -->
```xml
<?xml version="1.0"?>
<package format="3">
  <name>speed_limiter</name>
  <version>1.0.0</version>
  <description>Limits the robot speed.</description>
  <maintainer email="you@example.com">you</maintainer>
  <license>Apache-2.0</license>
  <buildtool_depend>ament_cmake</buildtool_depend>
  <depend>robotpipe</depend>
  <depend>geometry_msgs</depend>
  <export><build_type>ament_cmake</build_type></export>
</package>
```

<!-- example: speed_limiter/CMakeLists.txt -->
```cmake
cmake_minimum_required(VERSION 3.22)
project(speed_limiter LANGUAGES CXX)
find_package(ament_cmake REQUIRED)

# Solo se servono Calculator propri
find_package(geometry_msgs REQUIRED)
find_path(ROBOTPIPE_INCLUDE_DIR robotpipe/core/calculator.hpp REQUIRED)
find_library(ROBOTPIPE_CORE robotpipe_core REQUIRED)
find_library(ROBOTPIPE_GRAPH robotpipe_graph REQUIRED)
add_library(speed_limiter SHARED src/speed_limiter_calculator.cpp)
target_compile_features(speed_limiter PRIVATE cxx_std_20)
target_include_directories(speed_limiter PRIVATE ${ROBOTPIPE_INCLUDE_DIR})
target_link_libraries(speed_limiter PRIVATE ${ROBOTPIPE_CORE} ${ROBOTPIPE_GRAPH} ${geometry_msgs_TARGETS})
install(TARGETS speed_limiter DESTINATION lib)

install(FILES skill.yaml pipeline.yaml DESTINATION share/${PROJECT_NAME})
ament_index_register_resource(robotpipe_skills) # Rende la Skill visibile al runner
ament_package()
```

<!-- example: speed_limiter/pipeline.yaml -->
```yaml
name: "speed_limiter"
version: "1.0.0"
streams:
  - name: "requested"
    capacity: 10
    policy: "DropOldest"
  - name: "limited"
    capacity: 10
    policy: "DropOldest"
nodes:
  - id: "limiter"
    calculator: "SpeedLimiterCalculator"
    inputs: { CMD: "requested" }
    outputs: { CMD: "limited" }
    sync_policy: "PassThrough"
```

<!-- example: speed_limiter/skill.yaml -->
```yaml
skill_name: "speed_limiter"
version: "1.0.0"
pipeline: "pipeline.yaml"
libraries: ["speed_limiter"]
parameters:
  limiter.MAX_LINEAR: 0.2
ros_bindings:
  sources:
    - { stream: "requested", topic: "/cmd_vel_raw", msg_type: "geometry_msgs/msg/Twist" }
  sinks:
    - stream: "limited"
      topic: "/cmd_vel"
      msg_type: "geometry_msgs/msg/Twist"
      safe_stop_value: "zero"
      command_timeout_ms: 500
```

<!-- example: speed_limiter/src/speed_limiter_calculator.cpp -->
```cpp
#include <robotpipe/core/calculator.hpp>
#include <robotpipe/graph/calculator_registry.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <algorithm>

using namespace robotpipe::core;
using geometry_msgs::msg::Twist;

class SpeedLimiterCalculator : public Calculator {
public:
    Status InitContract(CalculatorContract* contract) override {
        if (auto s = contract->AddInput<Twist>("CMD"); !s.ok()) return s;
        if (auto s = contract->AddOutput<Twist>("CMD"); !s.ok()) return s;
        return contract->AddSidePacket<double>("MAX_LINEAR");
    }
    Status Open(CalculatorContext* ctx) override {
        max_linear_ = ctx->SidePacket("MAX_LINEAR").Get<double>();
        return Status::Ok();
    }
    Status Process(CalculatorContext* ctx) override {
        Twist cmd = ctx->Input("CMD").Get<Twist>();
        cmd.linear.x = std::clamp(cmd.linear.x, -max_linear_, max_linear_);
        return ctx->Output("CMD", Packet::MakeCopy(cmd, ctx->InputTimestamp()));
    }

private:
    double max_linear_{0.0};
};

ROBOTPIPE_REGISTER_CALCULATOR("SpeedLimiterCalculator", SpeedLimiterCalculator);
```

Compila il pacchetto nello stesso workspace di RobotPipe ed eseguilo:

```bash
colcon build --packages-up-to speed_limiter
source install/setup.bash
ros2 run robotpipe robotpipe_skill_runner --ros-args -p skill_yaml_path:=speed_limiter/speed_limiter
```

Per pubblicare più Skill dallo stesso pacchetto, elencale una per riga con il percorso relativo alla cartella di installazione:

```cmake
ament_index_register_resource(robotpipe_skills CONTENT
"slow share/${PROJECT_NAME}/slow/skill.yaml
fast share/${PROJECT_NAME}/fast/skill.yaml
")
```

### 2.6 Usare altri tipi di messaggio

Registra il tipo in una libreria elencata in `libraries`. Quella libreria deve collegarsi anche a `robotpipe_ros`:

```cpp
#include <robotpipe/ros/ros_bridge_registry.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

static const bool registered = [] {
    robotpipe::ros::RosBridgeRegistry::Instance()
        .RegisterStandardType<sensor_msgs::msg::LaserScan>("sensor_msgs/msg/LaserScan");
    return true;
}();
```

Per un comando che ha un valore di riposo, passa quel messaggio come secondo argomento: abilita `safe_stop_value: "zero"`.

### 2.7 Collegare una Pipeline a ROS 2 da C++

Quando serve codice proprio nel nodo, usa direttamente [`SkillRunnerNode`](../robotpipe_ros/include/robotpipe/ros/skill_runner_node.hpp). Puoi passargli un `skill.yaml`, oppure costruire il grafo con `GetGraph()` e collegare i topic a mano:

```cpp
auto node = std::make_shared<robotpipe::ros::SkillRunnerNode>("my_skill_runner");
auto& graph = node->GetGraph(); // Aggiungi qui stream e nodi, come in 1.4

node->RegisterSourceBridge<sensor_msgs::msg::Image>("/camera/image_raw", "camera_frames", rclcpp::SensorDataQoS());
node->RegisterSinkBridge<geometry_msgs::msg::Twist>("/cmd_vel", "robot_cmd_vel", rclcpp::QoS(10));

node->configure();
node->activate();
```

> [!WARNING]
> I collegamenti fatti a mano non hanno arresto di sicurezza né controlli sui timeout, che dipendono da `skill.yaml`. Vale anche per gli eseguibili `visual_servoing_node` e `gesture_control_node`.

### 2.8 Migrare un file singolo della versione 0.1

I file con `skill_name`, `streams` e `nodes` insieme funzionano ancora, ma il runner segnala che sono deprecati. Per separarli:

1. Sposta `streams`, `nodes` e `subgraphs` in `pipeline.yaml`.
2. Sposta in `parameters` i `side_packets` da regolare, con la chiave `<nodo>.<TAG>`.
3. Descrivi in `ros_bindings` i topic che prima collegavi in C++.
4. Imposta `safe_stop_value` e i timeout.

Puoi confrontare [`gesture_robot_control.yaml`](../robotpipe_skills/config/gesture_robot_control.yaml) con la versione separata in [`gesture_control/`](../robotpipe_skills/config/gesture_control/).

---

## Checklist

**Pipeline**

1. Assegna a ogni stream una capacità e una policy adatte alla frequenza del sensore; per la percezione usa `DropOldest`.
2. Verifica i nomi delle porte e dei side packet in `InitContract()` di ogni `Calculator`.
3. Usa `ApproximateTimeSync` con `slop_ms` per unire sensori con frequenze diverse.
4. Raggruppa i blocchi logici con `subgraphs:` per provarli e riutilizzarli separatamente.

**Skill**

1. Imposta `safe_stop_value: "zero"` su ogni comando di velocità.
2. Imposta `command_timeout_ms` e `input_timeout_ms` in base alla frequenza reale dei sensori.
3. Imposta `max_age_ms` su camera e comandi, e tieni sincronizzati gli orologi.
4. Dichiara in `required_transforms` i frame TF che servono alla Skill.
5. Elenca in `parameters` tutto ciò che cambia da un robot all'altro.
6. Prova sul robot l'arresto: copri la camera, scollegala e premi Ctrl+C.
