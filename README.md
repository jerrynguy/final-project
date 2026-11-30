# Autonomous Robot with LLM Mission Planning & Self-Tuning (ACE)

A mobile robot that takes a plain-English command, e.g. *"explore for 30 seconds, and if you see a person, follow them"*,
turns it into a validated mission plan with an LLM, runs it with YOLO + LiDAR perception, and after each mission
**reads its own logs and re-tunes its navigation parameters** (Agentic Context Engineering).

Graduation project, HCMC University of Technology and Engineering (Mechatronics). Every result below comes from the **physical robot**, not simulation.

📄 **[Full technical details →](docs/DETAILS.md)**

**Stack:** Python · ROS2 Humble (Nav2, SLAM Toolbox) · NVIDIA NeMo Agent Toolkit · Llama-3.1-70B via NIM · YOLO11n · Docker · Raspberry Pi 5 · STM32

---

## Architecture

```mermaid
flowchart LR
    U["User prompt"] --> P["LLM mission parser<br/>(text → typed mission graph)"]
    P --> RT["20 Hz control loop (no LLM)<br/>YOLO11n + LiDAR fusion → reactive navigator"]
    RT --> LA["Log analyzer<br/>(deterministic pattern mining)"]
    LA --> AL["ACE learner (LLM)<br/>root cause + parameter suggestions"]
    AL --> PM["Safety envelope + confidence gate"]
    PM -.->|next mission| RT
```

The LLM runs **once before** a mission (parsing) and **once after** it (learning), and never inside the real-time loop.

## Key engineering decisions

- **The LLM acts as a compiler.** At temperature 0 it emits a mission DSL (6 step types, conditionals). Output must pass JSON and schema validation, and anything the robot can't do is mapped to `"unsupported"` instead of being made up.
- **Code detects, the LLM interprets.** Failure patterns such as oscillation ("death pendulum") and abort hotspots are mined in code before the model is asked anything, so the same logs always give the same evidence.
- **The LLM proposes, code decides.** Every suggested change must fall inside a fixed safety envelope (10 tunable parameters, distance thresholds are off-limits) and score confidence ≥ 0.75. Anything below that goes to human review. All changes are logged and can be rolled back.
- **Sensor fusion without calibration.** The camera and LiDAR are mechanically aligned, so a bounding-box bearing maps straight to a LiDAR bearing. A monocular fallback estimates distance when the LiDAR can't see the object.
- **YOLO11n was picked for latency.** It runs at 56 ms on the Pi 5 CPU and is more accurate than YOLOv8n with fewer FLOPs.
- **Two Python versions in one system.** The agent stack needs Python 3.11 and ROS2 Humble needs 3.10. Docker runs both, and they talk over IPC.

## Results (measured on hardware)

| Experiment | Result |
|---|---|
| Exploration, baseline → after ACE (n=3) | Abort rate 61.4% → 54.5%, stuck episodes 6.7 → 4.7 |
| ACE vs Bayesian optimisation vs random search (20 missions each) | **No significant difference** (ANOVA p = 0.167). ACE was slightly worse |
| Follow-person | Unreliable: a camera 14 cm above the floor sees only legs, so YOLO confidence is 0.29–0.53 |

**What I learned.** The ACE loop worked as designed: it rejected unsafe changes, deferred low-confidence ones and never thrashed.
But the controller's real faults had already been fixed by algorithm changes, so tuning 10 numbers had little left to gain.
I also documented three LLM failure modes the metrics exposed:
1. The model copied a worked example from its prompt verbatim.
2. Telling it to give >70% confidence made the confidence gate meaningless.
3. It misread the direction of its own parameter history.

## Quick start

```bash
./docker/build_container.sh && ./docker/init_volumes.sh && ./docker/run_hybrid_container.sh
./docker/start_robot_stack_explore.sh        # or start_robot_stack_patrol.sh (Nav2)

nat run --config_file /workspace/mounted_code/src/multi_function_agent/configs/config.yml \
        --input 'Control robot using rtsp://172.17.0.1:8554/robotcam and explore 120 seconds, if you see a person follow them, otherwise stop'
```

Requires an NVIDIA NIM API key and an RTSP camera stream (Gazebo or the real robot).

## Code map

```
src/multi_function_agent/_robot_vision_controller/
├── main.py                       # perception → decision → action loop
├── core/parser/                  # LLM mission parsers (simple + composite)
├── core/ace/                     # log_analyzer · ace_learner · parameter_manager
├── core/mission_controller/      # mission state machine
├── perception/                   # YOLO ↔ LiDAR fusion, frontier detection
└── navigation/navigation_reasoner.py   # reactive policy tuned by ACE
```

Full technical write-up (parser design, sensor fusion, safety envelope, all experiments): **[docs/DETAILS.md](docs/DETAILS.md)**

## License

Apache 2.0
