# Comms-Denied Autonomy Agent — High-Level Architecture

A single autonomous agent flies a simulated quadcopter (PX4 SITL on Unreal Engine 5)
through a course of visual puzzles with **no human input, no reliable GPS**. It perceives
through the onboard camera + telemetry, decides, and commands the drone over MAVLink.

The design is organized around one principle the rubric forces: **decouple slow "thinking"
from fast "reflexes"** so the flight controller never loses its setpoint stream or its
position estimate, no matter how slow perception/decision gets.

---

## Architecture diagram

```mermaid
flowchart TB
    subgraph SIM["Simulator — PX4 SITL on Unreal Engine 5"]
        PX4["PX4 Flight Controller<br/>EKF2 estimator + low-level stabilization"]
        CAM["Onboard camera<br/>RGB (maybe depth / segmentation)"]
    end

    subgraph IO["Interfaces"]
        MAV["MAVLink link (MAVSDK)<br/>control + telemetry"]
        VID["Video ingest<br/>WebRTC stream -> decoded frames"]
    end

    subgraph FAST["FAST LOOP — reflexes (10-30 Hz, must never stall)"]
        CV["Perception: OpenCV<br/>class-agnostic detect -> count -> attributes<br/>(color / shape / size)"]
        GATE{"CV confident?<br/>salient blob found,<br/>count stable, unambiguous"}
        VIO["State estimation<br/>optical-flow / VIO -> pose + velocity"]
        CTRL["Control<br/>offboard setpoint streamer"]
    end

    subgraph SLOW["SLOW LOOP — deliberation (every 1-3 s, cloud calls OK)"]
        VLM["VLM fallback<br/>resolve ambiguous / semantic cues"]
        DEC["Decision / task logic<br/>state machine + current-segment goal"]
        MEM["Memory<br/>carry early cues forward to later segments"]
    end

    WM["Shared World Model / Blackboard<br/>(latest-value-wins, non-blocking)"]
    LOG["Logging & Dashboard<br/>each decision linked to its triggering cue<br/>(required deliverable)"]

    %% --- perception path ---
    CAM -->|frames| VID
    VID --> CV
    CV --> GATE
    GATE -->|yes: use CV result| WM
    GATE -->|no: enqueue async| VLM
    VLM -->|semantic label / target| WM

    %% --- no-GPS state-estimate loop (unlocks position control) ---
    VID --> VIO
    PX4 -->|IMU / attitude / altitude| MAV
    MAV -->|telemetry| VIO
    VIO -->|VISION_POSITION_ESTIMATE / ODOMETRY| MAV
    MAV -->|external estimate -> EKF2| PX4

    %% --- decision + control path ---
    WM --> DEC
    DEC <--> MEM
    DEC -->|target goal| WM
    WM --> CTRL
    CTRL -->|continuous setpoint stream, no pauses| MAV
    MAV -->|offboard setpoints| PX4

    %% --- observability ---
    CV -.-> LOG
    VLM -.-> LOG
    DEC -.-> LOG
    WM -.-> LOG
```

---

## How to read it

| Loop | Rate | Owns | Hard rule |
|------|------|------|-----------|
| **Fast (reflexes)** | 10–30 Hz | OpenCV perception, VIO estimate, setpoint streaming | Must **never** block — if the setpoint stream OR the vision-estimate stream pauses >~0.5 s, PX4 drops out of Offboard / loses its position fix |
| **Slow (deliberation)** | every 1–3 s | VLM fallback, decision/task logic, memory | May be slow/jittery; runs **off** the flight-critical path |
| **Glue** | — | Shared World Model + Logging | Latest-value-wins so slow work never stalls fast work |

---

## The OpenCV-first / VLM-fallback decision

OpenCV runs on **every frame** (cheap, deterministic, low-latency). It is written
**class-agnostic** — it detects whatever salient colored objects are present and reasons
relationally (counts, largest, odd-one-out) rather than hunting a hard-coded target — so it
generalizes to the held-out scene's unseen colors/objects.

The VLM is invoked **only when OpenCV is not confident**:

- no salient blob found where the segment expects a cue, **or**
- the object count is ambiguous / unstable across consecutive frames, **or**
- the cue is semantic ("which marker means *land here*?") and pixels alone can't answer.

On escalation the frame is **enqueued asynchronously** to the VLM (slow loop). The fast loop
**keeps flying on the last known goal** meanwhile; when the VLM returns, it updates the World
Model and the agent acts on the refined answer. This buys the VLM's generalization for the
*decision* without ever putting its latency in the *control loop*.

---

## Key invariants (why the agent stays airborne)

1. **Setpoint stream never pauses** — control loop streams ≥2 Hz (we run ~20 Hz) continuously.
2. **Vision/VIO estimate never pauses** — in Hard mode this is what unlocks position control;
   if it stops, EKF2 loses its fix and position setpoints get rejected.
3. **Slow work is always async** — VLM and planning write to the blackboard; they never block
   the fast loop.
4. **Every decision is logged with its cue** — required deliverable and the primary debugging tool.

---

## Mapping to the challenge requirements

| Course demand (from the technical guide) | Component that handles it |
|---|---|
| Read visual cues and navigate by them | Perception (CV) → Decision |
| Carry information forward across segments | **Memory** in the slow loop |
| Perceive attributes **and** quantities | CV attributes + counts; VLM on low confidence |
| Navigate with no external cue / no GPS | **VIO → external estimate → EKF2** |
| Single out one specific target among similar | CV relational rules (odd-one-out / largest) |
| Show how it perceives & decides | **Logging & Dashboard** |

---

*Practice components already built in this repo:* `offboard_square.py` (Offboard streaming),
`cv_perception.py` (class-agnostic CV), `nogps_flight.py` + `validate_vision.py` (no-GPS
external-estimate loop). This diagram is the target these pieces assemble into.
