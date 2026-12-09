# Architecture diagrams

All four diagrams describe the code as it is in this repository. File names are given so each
box can be checked against the source.

## A. System architecture

```mermaid
flowchart LR
    CARLA["CARLA 0.9.9 server<br/>vehicle physics and town"]
    PY["simulatorAPI.py<br/>Python client (pygame)"]
    SRV["main.cpp<br/>C++ WebSocket server<br/>127.0.0.1:4567"]
    PLAN["Behavior FSM + spiral planner<br/>behavior_planner_FSM.cpp<br/>motion_planner.cpp"]
    REF["Reference trajectory<br/>x, y, v points"]
    AIM["Aim point<br/>first point ahead, at least 3 m away<br/>control_utils.h"]
    SPID["Steering PID<br/>input: heading error"]
    VPID["Speed PID<br/>input: speed error"]
    MAP["Pedal mapping<br/>u &gt; 0 throttle, u &lt; 0 brake"]
    LOG[("pid_telemetry.csv<br/>pid_run_config.txt")]

    CARLA -- "pose, speed, yaw, sim time (feedback)" --> PY
    PY -- "JSON: traj_x/y/v, yaw, vehicle_yaw,<br/>velocity, time, location, tl_state" --> SRV
    SRV --> PLAN --> REF
    REF --> AIM --> SPID
    REF -- "target speed" --> VPID
    VPID --> MAP
    SPID -- "steer" --> SRV
    MAP -- "throttle, brake" --> SRV
    SRV -- "JSON: steer, throttle, brake, new trajectory" --> PY
    PY -- "VehicleControl" --> CARLA
    SRV --> LOG
```

Not shown because they are outside the control loop: the optional screen recorder
(`record_run.sh`) and the plotting scripts.

## B. Feedback loops

Two independent loops run once per received telemetry message (median 0.56 s apart in the archived
runs, about 1.8 Hz; see [CONTROLLER_EVALUATION.md](CONTROLLER_EVALUATION.md)).

```mermaid
flowchart LR
    subgraph Lateral["Lateral loop"]
        direction LR
        R1["Desired heading<br/>atan2 to the aim point"] --> E1(("−"))
        E1 -- "e = wrap(desired − yaw)" --> P1["Steering PID<br/>Kp 0.70  Ki 0.002  Kd 0.05<br/>limit ±1.2"]
        P1 -- "steer, clamped to ±1 by the client" --> V1["Vehicle"]
        V1 -- "vehicle_yaw" --> E1
    end
    subgraph Longitudinal["Longitudinal loop"]
        direction LR
        R2["Target speed<br/>from the velocity profile"] --> E2(("−"))
        E2 -- "e = target − speed" --> P2["Speed PID<br/>Kp 0.15  Ki 0.05  Kd 0<br/>limit ±1"]
        P2 -- "u" --> M["throttle = max(u, 0)<br/>brake = max(−u, 0)"]
        M --> V2["Vehicle"]
        V2 -- "velocity" --> E2
    end
```

## C. PID internals (`pid_controller.cpp`)

```mermaid
flowchart TB
    DT["UpdateDeltaTime(dt)<br/>dt usable only if finite, &gt; 0 and ≤ 1 s,<br/>else delta = 0"]
    ERR["UpdateError(e)<br/>non-finite e: ignored, history restarts"]
    P["P term = Kp · e"]
    D["D term = Kd · (e − e_prev) / dt<br/>0 on the first sample, after a gap<br/>or when dt = 0"]
    I["Integral candidate = ∫ + e · dt<br/>only when dt &gt; 0"]
    AW{"Anti-windup:<br/>output already past a limit<br/>and e pushes further?"}
    HOLD["keep old integral"]
    ACC["accept candidate"]
    I2["I term = Ki · integral"]
    SUM(("Σ"))
    SAT["Saturate to [min, max]"]
    OUT["u"]

    DT --> ERR
    ERR --> P --> SUM
    ERR --> D --> SUM
    ERR --> I --> AW
    AW -- yes --> HOLD --> I2
    AW -- no --> ACC --> I2
    I2 --> SUM --> SAT --> OUT
```

A gap longer than 1 s adds nothing to the integral and restarts the derivative history
(the first sample after the gap has no derivative). The integral value is kept. This is checked by
`test_control.cpp`.

## D. Controller evaluation pipeline (`analyze_runs.py`)

```mermaid
flowchart LR
    TEL[("runs/&lt;id&gt;/pid_telemetry.csv<br/>pid_run_config.txt")]
    VAL{"≥ 10 rows?"}
    INV["marked invalid<br/>(run03, run12), kept in the CSV"]
    MET["Per-run metrics<br/>time stamps = sim_time"]
    RM["RMSE, MAE<br/>heading and speed"]
    OV["Overshoot<br/>settling time"]
    SM["Smoothness<br/>steer and throttle variation"]
    SAT["Saturation fractions<br/>pedal exclusivity"]
    CSV[("reports/controller_comparison.csv")]
    FIG["Figures<br/>project/results/evaluation/"]
    CI["CI: recompute and compare"]

    TEL --> VAL
    VAL -- no --> INV --> CSV
    VAL -- yes --> MET
    MET --> RM & OV & SM & SAT --> CSV
    CSV --> FIG
    CSV --> CI
```
