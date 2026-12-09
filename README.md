# ROS2 Fault-Tolerant Autonomous Mobile Robot

[![Python CI](https://github.com/sohee-tech/ros2-fault-tolerant-robot/actions/workflows/python-ci.yml/badge.svg)](https://github.com/sohee-tech/ros2-fault-tolerant-robot/actions/workflows/python-ci.yml)

**Fault diagnosis, degraded control, safe stop, and recovery during Nav2 warehouse missions.**

> **한 줄 요약:** Nav2로 창고 waypoint 임무를 수행하는 TurtleBot3에서 LiDAR·Odometry·제어 지연·Navigation 프로세스 이상을 실제로 주입하고, 고장 수준에 따라 **감속 → Safe Stop → 복구 → 임무 재개**를 수행하는 ROS2 기반 fault-tolerant AMR 시스템입니다.

![Warehouse AMR environment](docs/images/amr_warehouse.png)

<!-- SAFE-RESUME-MOBILE-2026-11 -->
## Safe Resume Gate & QR mobile monitoring (Nov 2026)

**Fault response continues beyond the emergency stop:** a robot may resume its warehouse delivery only after its safety checks pass. A **read-only mobile monitor** makes the current status, fault cause, recovery stage and mission progress visible to an operator on a phone, with no separate app or account.

| Feature | Implementation / verification |
|---|---|
| **Safe Resume Gate** | LiDAR, validated odometry, Nav2 lifecycle, AMCL localization, forward obstacle clearance, control latency, and overall monitor health; approval after 3 s of stable valid conditions. |
| **Fail-closed motion gating** | Missing, stale, or unhealthy inputs block restart. Nav2 velocity is held at zero if permission is missing/expired. |
| **Recovery and mission continuity** | Existing Nav2 recovery and waypoint runner resume the interrupted delivery when authorized. |
| **Operator monitoring** | LAN QR code → responsive mobile dashboard, live WebSocket updates, diagnosed fault status, location, recovery progress, alert history, and Safe Resume reason. |
| **Background phone alerts (Dec 2026)** | PWA service worker + Web Push (RFC 8291/8292, no extra package) over a local HTTPS port: a CRITICAL fault reaches a locked phone with robot ID, cause, location and response; one notification per fault episode; tapping it opens the monitor. Verified on a real iPhone (iOS 18.6). |
| **Read-only safety separation** | The web service does not publish robot motion commands or invoke recovery services. |
| **Observed tests** | Final demo scenario 36/36 (1 of 3 runs, see below), Safe Resume integration 176/176 and web monitor 75/75 in the latest runs; a real iPhone received the lock-screen fault alerts. Details and intermittent results: [Automated verification](#automated-verification). |

**Demo:** `./setup_web_monitor.sh` once, then `./run_web_demo.sh` (see [Run the project](#run-the-project)). The phone must reach the laptop on the same LAN. Some campus Wi-Fi networks isolate clients; use a permitted hotspot or router in that case. QR codes contain a network-local address, not a globally accessible service.

A successful unit or integration test is **not** a functional-safety certification. Open issues are listed under [Known limitations](#known-limitations).

---

## Why this project?

Autonomous mobile robots usually operate under the assumption that sensors, control messages, and navigation processes remain healthy.

This project focuses on the opposite case:

> **What should the robot do when a sensor becomes unavailable, odometry becomes implausible, control commands are delayed, or a navigation process fails?**

Instead of only detecting an error, the system evaluates fault severity and changes robot behavior in stages:

**NORMAL → WARNING → DEGRADED → CRITICAL**

- **WARNING** — detect and monitor abnormal behavior
- **DEGRADED** — continue operation with reduced performance
- **CRITICAL** — override normal commands and force a safe stop
- **RECOVERY** — return to normal operation only after a healthy hold period

The current system runs a real Nav2 waypoint mission in a warehouse simulation while the fault-tolerant layer supervises and overrides the navigation output when required.

---

## At a glance

| Item | Current implementation |
|---|---|
| Robot | TurtleBot3 Burger |
| Middleware | ROS2 Humble |
| Navigation | Nav2 + AMCL + DWB |
| Simulation | Gazebo Classic 11 |
| Environment | Reproducible warehouse / AMR world |
| Faults | LiDAR dropout, odometry anomaly, control latency, navigation-process failure |
| Response | Warning, sample rejection, speed degradation, independent safe stop, recovery |
| Safety arbitration | `twist_mux` with independent high-priority safety command |
| Restart safety | Safe Resume Gate: fail-closed permit in the Nav2 command path |
| Monitoring | tkinter dashboard, read-only QR mobile web monitor (FastAPI + WebSocket), CSV / JSON result logging |
| Verification | Automated fault, regression, integrated-demo, and Nav2 mission tests |

---

## System architecture

```mermaid
flowchart LR
    G[Goal / Waypoints] --> N[Nav2 Planner & Controller]
    N --> RAW[/cmd_vel_nav_raw/]

    RAW --> D[Control Delay Injector]
    D --> SL[Speed Limiter]
    SL --> M[twist_mux]

    IDLE[Idle Stop] --> M
    SAFE[High-Priority Safety Stop] --> M
    M --> CMD[/cmd_vel/]
    CMD --> ROBOT[TurtleBot3]

    LRAW[/scan_raw/] --> LF[LiDAR Fault Injector]
    LF --> SCAN[/scan/]

    ORAW[/odom_raw/] --> OF[Odometry Fault Injector]
    OF --> ODOM[/odom/]

    SCAN --> HM[Health Monitor]
    ODOM --> HM
    D --> HM
    HB[Navigation Heartbeat] --> HM

    HM -->|DEGRADED: speed limit| SL
    HM -->|CRITICAL: zero velocity| SAFE

    HM --> GATE[Safe Resume Gate]
    SCAN --> GATE
    AMCL[AMCL pose] --> GATE
    REC[Nav2 Recovery Manager] --> GATE
    GATE -->|permit, expires by itself| SL
    GATE -->|approved| MR[Mission Runner]

    HM -.->|subscribe only| WEB[Web Monitor]
    GATE -.->|subscribe only| WEB
    WEB -->|WebSocket, LAN| PHONE[Phone browser]
```

A key design rule is that **normal navigation never owns the final robot command directly**.  
Nav2 output passes through the fault-tolerant control layer before reaching `/cmd_vel`.

---

## Fault scenarios

| Fault | How it is injected | Detection | Response |
|---|---|---|---|
| **LiDAR dropout** | Stop forwarding real `/scan` messages | Scan message age | WARNING → DEGRADED → CRITICAL → Safe Stop |
| **Odometry anomaly** | Change `twist.linear.x` to an implausible value (e.g. 2.5 m/s) | Speed bound, acceleration bound, command consistency | Reject bad sample; persistent fault → DEGRADED speed |
| **Control latency** | Actually hold navigation commands for 300 / 700 ms | Measured receive-to-publish latency | 300 ms → DEGRADED, 700 ms → CRITICAL Safe Stop |
| **Navigation process failure** | Terminate the navigation command-source process | Heartbeat age + PID change | Idle stop / Safe Stop → process respawn → healthy hold → resume |

These are **real data-flow or process faults**, not only Boolean fault flags.

---

## Fault-response policy

| System state | Robot behavior |
|---|---|
| **NORMAL** | Normal Nav2 command, up to 0.20 m/s |
| **WARNING** | Continue operation while monitoring |
| **DEGRADED** | Limit final velocity to approximately 0.10 m/s |
| **CRITICAL** | High-priority zero command overrides navigation |
| **RECOVERY** | Keep degraded/stopped state until healthy data is stable for ~2 s |

Hysteresis and consecutive-sample conditions are used to avoid state chattering.

---

## Autonomous warehouse mission

The final simulation environment is a **14 m × 10 m indoor warehouse** with shelves, narrow aisles, intersections, pallets, a start zone, charging area, and delivery zone.

The world and occupancy map are generated from the same geometry definition so they remain reproducible and aligned.

Current mission:

```text
Start
  ↓
Central Intersection
  ↓
East Cross Aisle
  ↓
North-East Narrow Aisle
  ↓
Delivery Zone
```

### Representative Nav2 result

| Metric | Result |
|---|---:|
| Waypoints reached | **4 / 4** |
| Mission success | **True** |
| Mission time | **122.9 s** |
| Distance travelled | **19.0 m** |
| Collision count | **0** |
| Minimum map clearance | **0.398 m** |
| Final goal-position error | **0.132 m** |
| Mission retries | **0** |

During this mission, LiDAR, odometry, and control-latency faults are injected while Nav2 is actively navigating. After the fault response and recovery hold, the mission continues to the final Delivery goal.

---

## Representative fault results

| Scenario | Measured behavior |
|---|---|
| **LiDAR dropout** | CRITICAL in ~**0.95 s**, final command **0.00 m/s**, stopped-window movement **0.0 mm**, recovery to NORMAL ~**2.14 s** |
| **Odometry anomaly** | Injected **2.5 m/s** value rejected; persistent anomaly → DEGRADED in ~**0.15 s**; final velocity limited to **0.10 m/s** |
| **300 ms control delay** | Measured latency ~**0.303 s**, system enters DEGRADED |
| **700 ms control delay** | Measured latency ~**0.703 s**, CRITICAL in ~**0.46 s**, final command **0.00 m/s**, stopped-window movement **0.0 mm** |
| **Navigation process crash** | Old PID disappears, a new process is respawned, robot remains stopped until the healthy hold completes, then motion resumes |

Selected machine-readable results are committed under:

- `results/final_summary.csv`
- `results/final_summary.json`
- `results/nav2_summary.csv`
- `results/nav2_summary.json`

Raw runtime logs are intentionally excluded from Git.

---


## Nav2 Lifecycle Recovery

The Nav2 stack is now supervised at runtime and can recover from lifecycle faults and an actual controller process crash while the warehouse mission is active.

Monitored lifecycle nodes:

- `controller_server`
- `planner_server`
- `bt_navigator`
- `behavior_server`

The recovery manager checks lifecycle state at runtime and treats inactive, missing, or unresponsive nodes as a navigation-stack fault. The Nav2 stack state is integrated into the same system severity model used by the sensor and control faults.

Representative behavior:

- controller or planner deactivation is detected and escalates to CRITICAL
- the high-priority safety path forces the robot to stop
- the lifecycle manager is used to restore the navigation stack
- after a healthy hold, the active waypoint mission resumes
- an actual `controller_server` process crash is detected, respawned with a new PID, restored to ACTIVE, and the mission continues
- a recovery-block mode verifies that failed recovery keeps the robot in CRITICAL with zero movement

Validated odometry is also connected to the relevant Nav2 velocity-feedback path:

```text
Gazebo /odom_raw
      |
      v
odom_fault_injector
      |
      v
     /odom
      |
      v
health_monitor plausibility check
      |
      v
/odom_validated
      |
      +--> controller_server
      +--> bt_navigator
```

Implausible odometry samples are therefore rejected before they are used as Nav2 velocity feedback, while the odom-to-base TF and AMCL localization path remain unchanged.

### Recovery verification

Before the Safe Resume Gate was added, the automated Nav2 recovery test passed **42/42 checks in three consecutive runs**. Current results are under [Automated verification](#automated-verification).

Representative results:

| Scenario | Result |
|---|---|
| Controller deactivate | CRITICAL stop → lifecycle recovery → mission resume |
| Planner deactivate | CRITICAL stop → lifecycle recovery → mission resume |
| Controller process crash | Old PID disappears → new PID respawned → stack ACTIVE → mission resume |
| Recovery blocked | Max attempts reached → CRITICAL maintained → 0.0 mm movement |
| Recovery unblocked | Stack recovers → NORMAL → mission resumes |
| Odometry corruption | 2.5 m/s corrupted sample rejected from `/odom_validated` |

The extended recovery mission reached **5/5 waypoints** and completed the Delivery mission with **0 collisions**.

Selected results:

- `results/nav2_recovery_summary.csv`
- `results/nav2_recovery_summary.json`

## Safe Resume Gate

`/health/state` returning to NORMAL is not enough to move again. `fault_monitor/safe_resume_gate.py` re-checks every condition and grants a permit only after all of them have held for **3 s**.

| Condition | Required for approval |
|---|---|
| LiDAR | Fresh scan, rate, usable rays, health NORMAL |
| Odometry | Health NORMAL, fresh validated odometry, no recent rejected sample |
| Nav2 | All monitored servers ACTIVE, recovery manager IDLE |
| Localization | Fresh `/amcl_pose`, `map` frame, covariance within limits |
| Forward clearance | Free distance >= speed x (reaction + latency) + braking + margin + robot radius |
| Control | Fresh latency sample, <= 100 ms |
| System | `health_monitor` alive, state NORMAL |

States: `WAITING`, `VERIFYING`, `APPROVED`, `BLOCKED`. Thresholds are in `src/fault_bringup/config/safe_resume.yaml`.

- **Fail-closed:** `speed_limiter` forwards Nav2 commands only while a true permit is fresher than 0.5 s. If the gate is missing, crashed or hung, the Nav2 channel closes by itself.
- **Single stop path:** `/cmd_vel_safety` remains published only by `health_monitor`; the gate never publishes velocity.
- **Mission:** the waypoint runner stays PAUSED while denied and resumes the same waypoint when approved.
- **After approval:** CRITICAL, stale or invalid data, or insufficient clearance revoke the permit at once. WARNING and DEGRADED stay with the existing speed limit and do not revoke it.

---

## QR mobile monitoring

`src/fault_web` is a separate, read-only process: it publishes nothing to the robot and calls no robot service, so stopping it does not affect fault handling.

- **Alerts:** one alert per fault episode, immediately on CRITICAL, with robot ID, time, cause, state, location, stop status, recovery stage, Safe Resume status and whether an operator is needed.
- **Causes:** only what diagnostics show, for example "LiDAR data reception stopped", never an unproven hardware claim.
- **Old data is never shown as current:** no diagnostic data gives UNKNOWN, an invalid pose is shown as the last confirmed position with its time, and a lost connection is marked on the page while it reconnects.
- **QR page:** shows the detected LAN address, updates when the network changes, and reports how far each phone got (page request, JavaScript, WebSocket) to separate network problems from browser problems.
- **Background phone alerts:** while the page is closed or the phone is locked, a CRITICAL fault is pushed to subscribed phones (service worker `static/sw.js`, encryption and VAPID signing in `fault_web/webpush.py`, policy in `push_notifier.py`).
  - Content: `[AMR-01] 긴급 장애 발생` with cause (from diagnostics), location, response (safe stop) and time.
  - Deduplication: one emergency notification per fault episode, plus one "administrator action required" if the fault is not resolved after 30 s, plus "✅ 정상 복구" when it is resolved. A fault that flaps inside one episode is not notified again; the same fault after recovery is. Alerts that existed before a server restart are never re-sent.
  - Tapping the notification opens (or focuses) the monitor page.
  - Phones allow push only on https, so the monitor also serves port 8443 with a certificate from a local CA (`fault_web/tls.py`). The CA is name-constrained to private IPv4 ranges and `localhost`; keys stay in `.webpush/` (mode 600, git-ignored). The phone installs the CA once; setup steps: `src/fault_web/README.md`.
  - Subscribe / unsubscribe / test endpoints change only the list of phones to notify; push endpoints are restricted to known push services (no arbitrary outgoing requests).
- **Rear / rotation clearance (display only):** the page shows the free distance behind the robot and around it for in-place rotation, computed from `/scan`. It is not part of the Safe Resume decision (see [Known limitations](#known-limitations)).

---

## Dashboard

The monitoring dashboard shows the system state in real time:

- overall **NORMAL / WARNING / DEGRADED / CRITICAL** state
- individual LiDAR, odometry, control-latency, and navigation health
- scan age, odometry validity, measured control latency, navigation heartbeat / PID
- target velocity, final command, measured odometry velocity
- degraded speed limit and safety-stop state
- waypoint mission progress
- recent fault and state-transition events
- buttons for manual fault injection

The same services used by the automated tests are used by the dashboard, so the UI does not contain separate fault logic.

---

## Engineering decisions

### 1. Independent safety command path

The safety command does not compete with Nav2 at the same priority.

```text
/cmd_vel_safety      priority 255
/cmd_vel_nav_limited priority 10
/cmd_vel_idle_stop   priority 1
```

This allows a CRITICAL state to override a continuing non-zero Nav2 command.

### 2. Fail-safe behavior when navigation commands disappear

A low-priority zero-velocity source remains active.  
If the normal navigation publisher disappears, `twist_mux` falls back to the idle-stop command instead of leaving the robot on a stale velocity command.

### 3. Fault injection changes the real signal path

Examples:

- LiDAR: `/scan_raw → injector → /scan`
- Odometry: `/odom_raw → injector → /odom`
- Control latency: navigation commands are actually queued and delayed
- Navigation failure: the process is actually terminated and respawned

### 4. Reproducible simulation environment

The warehouse world and 2D occupancy map are generated from the same obstacle geometry rather than maintained independently.

---

## Automated verification

| Test suite | Result |
|---|---:|
| Fault 1 — LiDAR | **23 / 23 PASS** |
| Fault 2 — Odometry | **21 / 21 PASS** |
| Fault 3 — Control latency | **36 / 36 PASS** |
| Fault 4 — Navigation process | **36 / 36 PASS** |
| Integrated fault demo | **25 / 25 PASS** |
| Nav2 warehouse fault demo | **25 / 25 PASS** |
| Nav2 lifecycle recovery | **42 / 42 PASS** in the latest run, intermittent (below) |
| Safe Resume Gate (T0-T8) | **176 / 176 PASS** in the latest run, intermittent (below) |
| Web monitor with Gazebo faults and real browsers | **75 / 75 PASS** |
| **Final demo scenario + phone push (Dec 2026)** | **36 / 36 PASS** in the latest run, 1 of 3 runs (below) |
| Unit tests (`fault_monitor`, `fault_web`) | **51 / 51 PASS** |

The first six suites were run once on the Safe Resume code. While a request is denied, the Safe Resume test also publishes 0.2 m/s on Nav2's output topic and requires final `/cmd_vel` = 0 and no ground-truth motion (at most 0.1 mm measured).

**Intermittent:** the check "goal position error < 0.25 m" does not pass in every run, and when it fails that suite fails.

| Code / test | Measured error | Runs failing the check |
|---|---|---:|
| Before Safe Resume, recovery test | 0.119 - 0.256 m | 1 of 6 |
| Current, recovery test | 0.216 - 0.284 m | 2 of 4 |
| Current, Safe Resume test | 0.136 - 0.334 m | 1 of 3 |

The cause is not confirmed, and the samples are too few to rule out an effect of the gate. The threshold was not relaxed.

The web monitor suite was last run before the later mobile-page changes (device diagnostics, connection-error messages); those changes were checked only with the unit tests and the emulated mobile browser check below.

### Final demo scenario (`./run_final_demo_test.sh`, 2026-12-09)

Normal driving → LiDAR fault → safe stop → administrator alert (web page + push with the monitor page closed) → fault cleared → Safe Resume → mission resumes → Nav2 controller crash and automatic recovery → delivery complete. The push goes through Mozilla's real push service to a real headless Firefox. Motion is measured on Gazebo ground truth (`/odom_raw`) and the final `/cmd_vel`.

| Measured in the passing run | Result |
|---|---|
| LiDAR fault → CRITICAL | 0.89 s |
| Safe stop | 0.0 mm moved; 0.2 m/s commands injected on Nav2's output during the fault were blocked (`/cmd_vel` 0, 0.0 mm) |
| Push | accepted by the push service 0.29 s after CRITICAL; shown by the service worker with the page closed; 1 notification during 12 s+ of CRITICAL; replaced by "정상 복구" (same tag) |
| Safe Resume | VERIFYING 2.24 s after the fault cleared, APPROVED after 3.00 s; commands injected while VERIFYING blocked; 0.0 mm before approval; moving 0.1 s after approval |
| Existing Nav2 automatic recovery | recovered, mission continued |
| Delivery | COMPLETE 5/5, goal error 0.221 m (< 0.25 m), min map clearance 0.344 m |
| Web server SIGINT | clean exit (rc 0) |

Runs (none were discarded; logs of failed runs are kept locally):

| Run | Result | Cause |
|---|---|---|
| 2026-12-08 | 34 / 36 FAIL | Laptop suspended during the run: one push failed with `Network is unreachable`, the mission timed out frozen at 0/5 |
| 2026-12-09 14:34 | 6 / 7 FAIL (stopped in setup) | Test notification accepted by the push service (201) but not seen in the browser ~3 s later. 6 of 6 standalone deliveries arrived within 0.22 s; **cause not confirmed** (late vs. lost cannot be told from that run). A diagnostic was added that, on failure, keeps watching for 30 s; the check itself is unchanged |
| 2026-12-09 14:36 | **36 / 36 PASS** | |

After this run, one fix was made only in the web server's shutdown path (below) and checked with the Ctrl+C test; the 36/36 scenario was not repeated after it.

### Real phone (2026-12-09, by hand)

iPhone, iOS 18.6, home-screen web app, same Wi-Fi as the PC, CA installed and fingerprint compared:

| Check | Result |
|---|---|
| Install CA → open https address → subscribe | PASS |
| Test notification on the locked screen | PASS, arrived immediately |
| LiDAR fault: "긴급 장애 발생" with cause / location / safe stop | PASS (accepted by Apple 0.94 s after CRITICAL; robot 0.1 mm moved, `/cmd_vel` 0) |
| No repeated notification while the fault persisted | PASS (only the designed "관리자 조치 필요" after 30 s) |
| "✅ 정상 복구" after Safe Resume (VERIFYING → APPROVED in 3.14 s, 0.0 mm before approval) | PASS |
| Tapping the notification opens the monitor | PASS |
| Replacing the earlier notification (same tag) | **No on iOS 18.6**: the three notifications stack (accepted as is). Replacement was seen only in Firefox |

**Not verified:** Android (Chrome), campus Wi-Fi, a fully closed desktop browser (desktop browsers receive push only while the browser process runs).

### Shutdown with one Ctrl+C

`run_web_demo.sh gui:=false` was started in a real pseudo-terminal and one Ctrl+C was typed: **PASS in 3 runs**: script exited in 1.3-2.0 s, all 27 launched nodes "finished cleanly", 30 processes of that run gone, ports 8080/8443 free, no other process affected. The last run kept a WebSocket client connected (see the fix below).

Ending the phone demo (Gazebo GUI, ~10 min run, iPhone connected) showed two problems:
- **Web server traceback (fixed):** after the HTTPS server stopped first, the shutdown code forced the HTTP server to exit and cancelled the phone's open WebSocket. Now the other server is only asked to stop gracefully; reproduced and fixed with a connected client (1 → 0 tracebacks), then confirmed in the full-system Ctrl+C test above.
- **`planner_server` hung on shutdown (not fixed):** it stalled while deactivating its costmap, and ROS 2 launch escalated SIGINT → SIGTERM → SIGKILL by itself. Cleanup still completed (no process or port left), and several nodes exited with code -2 (a second SIGINT while shutting down). Seen once, not in the 3 headless runs; cause not confirmed.

---

## Run the project

### Environment

- Ubuntu 22.04
- ROS2 Humble
- Gazebo Classic 11
- TurtleBot3 Burger
- Nav2
- `twist_mux`
- Python 3 / rclpy

> Current helper scripts assume the workspace path is `~/capstone_fault_ws`.

Build:

```bash
cd ~/capstone_fault_ws
colcon build --symlink-install
source env.sh
```

### Mobile monitoring demo

```bash
./setup_web_monitor.sh    # once: creates .venv_web, system Python is not changed
./run_web_demo.sh         # Gazebo + Nav2 + dashboard + mission + web monitor + QR page; Ctrl+C stops everything
./run_web_monitor.sh      # or attach only the monitor to a running system
```

Scan the QR code shown on the PC with a phone on the same network. Faults are injected with the dashboard buttons. Hotspot and troubleshooting notes: `src/fault_web/README.md`.

### Warehouse + Nav2 + dashboard

```bash
./run_nav2.sh dashboard:=true autostart_mission:=true
```

### Automated Nav2 + fault demo

```bash
./run_nav2_demo.sh
```

This runs the warehouse waypoint mission while automatically injecting Fault 1 / 2 / 3 and writes `results/nav2_summary.*`.

### Warehouse integrated fault demo

```bash
./run_warehouse_demo.sh
```

### Individual regression tests

```bash
./run_fault1_test.sh
./run_fault2_test.sh
./run_fault3_test.sh
./run_fault4_test.sh
./run_nav2_recovery_test.sh
./run_safe_resume_test.sh
./run_web_monitor_test.sh    # first: ./setup_web_monitor.sh --test
./run_final_demo_test.sh     # final scenario + real push (internet needed); prevent sleep:
# systemd-inhibit --what=sleep:idle:handle-lid-switch ./run_final_demo_test.sh
```

---

## Repository structure

```text
.
├── src/
│   ├── fault_injector/      # LiDAR, odometry, control-delay, navigation fault injection
│   ├── fault_monitor/       # health monitoring, speed limiting, idle stop, Nav2 recovery, Safe Resume Gate
│   ├── fault_bringup/       # launch, dashboard, Nav2 mission, maps, worlds, configs
│   └── fault_web/           # read-only alerts, FastAPI + WebSocket server, mobile page, QR code
├── docs/images/             # presentation / portfolio images
├── results/                 # selected quantitative summaries
├── run_nav2.sh
├── run_nav2_demo.sh
├── run_web_demo.sh
├── run_web_monitor.sh
├── run_warehouse_demo.sh
├── run_integrated_demo.sh
└── run_fault*_test.sh
```

---

## Current status

### Completed

- [x] TurtleBot3 + Gazebo simulation baseline
- [x] LiDAR dropout detection and Safe Stop
- [x] Odometry plausibility monitoring and degraded control
- [x] Real control-latency injection and response
- [x] Navigation process failure / respawn test
- [x] Independent safety arbitration with `twist_mux`
- [x] Monitoring dashboard
- [x] Reproducible warehouse AMR environment
- [x] Nav2 4-waypoint autonomous mission
- [x] Fault 1 / 2 / 3 response during active Nav2 navigation
- [x] Automated regression and quantitative summaries
- [x] Nav2 lifecycle-node failure detection and automatic recovery
- [x] Validated odometry in the Nav2 velocity-feedback path
- [x] Safe Resume Gate with fail-closed motion permit
- [x] Administrator alerts and read-only QR mobile monitor
- [x] Background phone push alerts (PWA + Web Push over local HTTPS), verified on a real iPhone

### Planned

- [ ] Scenario manager for reproducible multi-fault experiments
- [ ] Expanded quantitative evaluation
- [ ] Optional real-robot deployment

---

## Known limitations

- **Goal-position error:** intermittently above 0.25 m; not fixed. Analysis: Nav2's goal checker accepts the goal on the AMCL pose within 0.15 m, so the ground-truth error is bounded by 0.15 m + AMCL error. In all 7 logged Safe Resume runs this bound held, and both failures (0.254 m, 0.334 m) had AMCL errors of 0.210 m and 0.205 m. The passing final run reached 0.221 m with an AMCL error of 0.281 m at the goal (the Safe Resume suite's "AMCL < 0.25 m" check would have failed). AMCL accuracy is therefore the likely cause; AMCL parameters were not changed or tested, and the threshold was not relaxed.
- **AMCL covariance limits:** approval 0.25 m², stay-approved 1.0 m². The first limit of 0.10 m² stopped a fault-free mission 21 times, so the limits were set from measured fault-free runs (maximum about 0.73 m²). One run still exceeded 1.0 m² and paused for about 20 s before resuming by itself. Across 20 logged runs with the gate this was the only covariance revocation (1.017 m²), and the same run failed the goal-error check, consistent with the AMCL accuracy issue above. Not changed.
- **Forward-only clearance:** the Safe Resume Gate checks only the forward corridor (while approved it uses the current |speed| forward even when backing up). Nav2's BackUp / Spin behaviours do run (spin 69x, backup 20x in 33 of 110 logged runs) and pass the permit; they check only Nav2's own costmap (2 recorded "Collision Ahead" stops). Rear and rotation clearance are now shown on the monitor for reference but do not affect approval, because the gate was left unchanged.
- **After approval:** implausible odometry and 100-500 ms control latency keep the permit and use the existing 0.10 m/s limit.
- **No-motion AMCL updates:** requested every 2 s at rest because AMCL does not publish otherwise. Long stops were not evaluated separately.
- **Web monitor access:** no password; anyone on the same network can view it and subscribe a phone, but nothing on the robot can be controlled. Remote recovery commands are not implemented.
- **Phone push:** an auxiliary alert, not a safety function. It needs internet on both PC and phone (Google / Apple / Mozilla push services relay it; contents are end-to-end encrypted). A delivery that fails (e.g. network down) is logged but **not retried**, so that alert is lost (observed once). The phone must install a local CA once (remove it after the demo). iOS needs 16.4+ and a home-screen web app, and stacks notifications instead of replacing them. Do-not-disturb or battery saving can delay or suppress them.
- **Final demo test setup check:** once, a test notification accepted by the push service was not seen in the browser within ~3 s; cause not confirmed.
- **Shutdown:** once, at the end of the GUI demo, `planner_server` hung and was killed by ROS 2 launch's own escalation (cleanup still complete); see [Shutdown](#shutdown-with-one-ctrlc).
- **Unexplained once:** an orphaned `gzserver` was found once during shutdown testing and did not reproduce in later runs. If it appears, the start script refuses to run and reports it instead of killing it.

---

## Scope

This is an implementation-focused university capstone project for studying runtime fault handling in autonomous mobile robots.

The design uses concepts such as fault detection, degraded operation, safe stop, and recovery, but it **does not claim ISO 26262, SOTIF, or other functional-safety certification compliance**.
