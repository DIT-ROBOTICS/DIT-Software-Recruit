# DIT Software Admission Exam: Fleet Coordination (ROS 2, Agent-Allowed)

> Candidate-facing document. Read it fully before you start.

## 0. Story

The club's parcel robots share a cramped workshop: one-lane corridors, a narrow doorway and a
single charging dock. Each robot can drive itself from node to node, but nobody tells them who
goes first. Robots meet head-on in corridors, queue forever at the door, and run flat while
waiting for the charger.

Your job is to finish the **fleet coordinator**: the node that hands out jobs, decides who may
use which part of the map, and keeps the fleet working when things fail. We give you its starting
code and the big design decisions. You fill in the rest, find what is wrong in the code we gave
you, and explain how all of it works.

## 1. Rules

1. **Coding agents are allowed** (Claude Code, Copilot, Cursor, Codex, anything).
   We are not testing whether you can type ROS 2 code. We are testing whether you
   **understand** the ROS 2 code you hand in, can **verify** and **debug** it, and can
   **explain** it.
2. **You are responsible for every line you submit.** In the interview we will ask "why" about
   any part of it.
3. **Hand in your agent transcript for Part B** (§6). Part A needs no transcript: `REPORT.md`
   (§5.3) covers how you worked with your agent.
4. **Do not modify `fleet_sim` or `fleet_interfaces`.** We replace them with our own copies when
   grading. Your work goes in `fleet_coordinator` (§4.2); add packages of your own if you need them.
5. Environment: **ROS 2 Humble** with **Cyclone DDS** (`rmw_cyclonedds_cpp`), via
   `docker/local` (see `README.md`). We evaluate with the same setup. The starting code is
   Python. You may port your coordinator to C++ under the conditions in §4.2.

## 2. Exam structure

| Part | Format | Time | Weight |
|---|---|---|---|
| A | Take-home: complete and fix the provided coordinator, with a design document and evidence, handed in with your CV | 2026/12/07 to 2027/01/08 23:59 (Taiwan time) | 35% |
| B | Live debugging session, everyone at the same time (agent allowed) | 60 min | 30% |
| C | Design defense and interview | 25 min | 35% |

Parts B and C take place on 2027/01/16: Part B in the afternoon, Part C in the evening. You get
your interview time in advance.

## 3. The world (provided)

`ros2 launch fleet_sim world_launch.py` starts the simulator (`/fleet_sim`), the job board
(`/job_board`) and an RViz view. Arguments: `scenario:=<file>`, `rviz:=false` (headless) and
`real_time_factor:=<x>` (run x times faster than real time, useful for long tests).

All provided nodes use **simulated time** (`/clock`, 50 Hz). All your nodes must set
`use_sim_time: true`. We may evaluate with `real_time_factor` above 1, so nothing in your system
may depend on wall-clock time.

Everything about a run (map, robots, jobs, cargo timing, faults, map changes) comes from a
**scenario file**. The format is documented in `src/fleet_sim/scenarios/README.md`. Write your
own scenarios to test your system; `ros2 run fleet_sim check_scenario <file>` validates them.
Your coordinator must **not** read the scenario file: it holds the future (faults, kills). Learn
what you need from the topics, for example battery drain from `status`. Values in our scenarios
differ from the provided ones.

### 3.1 Map

The map is a graph, loaded from the scenario file and published on `/map_graph`
(`fleet_interfaces/msg/MapGraph`, reliable, transient local, depth 1).

- **Nodes** have an id, a position (meters, frame `map`) and a kind: `waypoint`, `pickup`,
  `dropoff`, `charger` or `home`.
- **Edges** connect two nodes and can be driven in both directions. An edge is either
  **single-lane** or **two-lane**, and may be **closed**.
- `robots` lists the robot names (for example `robot_1`, `robot_2`). Each robot starts at a
  `home` node. The number of robots and the map **change between scenarios**.
- The map may be **republished during a run** with a higher `version` (for example, an edge
  closes or reopens). A newer version replaces the old one. A robot already driving an edge
  when it closes finishes that edge.

### 3.2 Robots

Each robot lives in its own namespace (`/robot_1/...`). Radius 0.15 m, max speed 0.5 m/s,
acceleration 0.5 m/s² (exact values per scenario: `robot_model` in the scenario file).
Every robot provides:

| Interface | Type | Notes |
|---|---|---|
| `navigate` | action `fleet_interfaces/action/Navigate` | Drive along a path of node ids. See below. |
| `load` | service `fleet_interfaces/srv/CargoOp` | Pick up a job's parcel. See below. |
| `unload` | service `fleet_interfaces/srv/CargoOp` | Drop the parcel. See below. |
| `status` | topic `fleet_interfaces/msg/RobotStatus` | Current node, carried job, battery. Published at 5 Hz. |
| `odom` | topic `nav_msgs/msg/Odometry` | Pose and velocity. TF `map → robot_N/base_link` is also published. |

**`navigate` behavior:**
- `path[0]` must be the node the robot currently stands at. Consecutive nodes must be joined by an
  open edge. A path of one node succeeds immediately.
- **Invalid goals are rejected**: a bad path, a closed edge, or a robot that is busy (already
  navigating, or loading/unloading). **Send a new goal only after the previous one has finished;
  to change plans, cancel first.** Actions carry no rejection reason; the simulator logs it.
- The driver follows edges. It drives straight through a node when the path continues (almost)
  straight, and stops and turns in place when the path bends. It accelerates and brakes smoothly
  and always stops exactly on the final node.
- On two-lane edges the robot keeps right (0.2 m from the centerline), merging back to the
  centerline within 0.25 m of each node. On single-lane edges it drives the centerline.
- **The driver does not avoid other robots.** Robots pass through each other, and every contact
  closer than 0.30 m is counted as a collision. Avoiding them is your job.
- **On cancel, the robot finishes the edge it is on and stops at the next node** (result
  `canceled`, with `final_node`). A robot is only ever stationary at a node.
- If an edge on the path closes before the robot reaches it, the robot stops at the last node
  before that edge and the goal is aborted.
- Feedback is published about every 0.2 s (sim time) with `next_index` and the remaining distance.
  `next_index = k` means the robot is driving the edge `path[k-1] → path[k]`. It becomes `k` the
  moment the robot leaves `path[k-1]`, so at that moment the robot is still on top of that node.

**`load` / `unload` behavior:**
- If the request cannot be done (robot busy, not at the job's pickup/dropoff node, job unknown or
  not yet published, already loaded on another robot, not carrying that job), the call returns
  **at once** with `success: false` and a reason.
- Otherwise the call returns only when the operation ends, **several seconds later** (the duration
  varies). It may still fail (`success: false`, "try again"); nothing changes then. During that
  time the robot is busy.
- A robot carries one parcel at a time.
- The `message` of a failed call is one of these (text in `<>` varies). You may rely on them:

  | `message` | When |
  |---|---|
  | `robot not responding` | The robot has failed (see Faults). |
  | `robot is busy (<state>)` | The robot is navigating, loading or unloading. |
  | `unknown job "<job>"` | No such job, or not published yet. |
  | `already carrying job "<job>"` | `load` while carrying a parcel (possibly this one). |
  | `job "<job>" was already delivered` | `load` of a delivered job. |
  | `job "<job>" is already loaded on <robot>` | `load` of a job another robot carries. |
  | `not at the pickup node "<node>"` | `load` away from the job's pickup. |
  | `not carrying job "<job>"` | `unload` of a job this robot does not carry. |
  | `not at the dropoff node "<node>"` | `unload` away from the job's dropoff. |
  | `<op> failed, try again` | The operation ran and failed (`<op>` is `load` or `unload`). Nothing changed. |

**Battery:** drains with distance driven. A robot recharges while it is idle at the `charger`
node (not when it only drives through). A robot at 0% stops where it is, permanently, and counts
as lost.

**Faults:** a robot can fail at any time, even in the middle of an edge. It stops in place and
still physically occupies its position. Its `status`, `odom` and TF stop publishing. A `navigate`
goal or `load`/`unload` call that was in progress **never completes**. New goals are rejected and
new `load`/`unload` calls fail with "robot not responding". A parcel on a failed robot is lost;
that job is not counted against you. A failed robot stays failed for the rest of the run. A
working robot publishes `status` every 0.2 s (sim time), without gaps.

### 3.3 Jobs

- New jobs arrive on `/jobs` (`fleet_interfaces/msg/Job`, reliable, transient local, depth 100).
  A job has an id, a pickup node, a dropoff node, a priority (`NORMAL` or `URGENT`) and a deadline.
- A job is **delivered** when a robot completes `load` at its pickup and later `unload` at its
  dropoff. Delivered job ids are published on `/jobs/done` (`std_msgs/msg/String`, reliable,
  transient local, depth 100).
- Jobs keep arriving for the whole run. A job can still be delivered after its deadline, but late
  deliveries count less.
- A job is **unreachable** while no working robot can deliver it: no robot that has not failed
  can drive to its pickup and from there to its dropoff, or, once a robot carries it, that robot
  cannot drive to its dropoff. Paths use open edges only. A failed robot blocks the node it
  stopped on, or both end nodes of the edge it stopped on. A robot with an empty battery has not
  failed: jobs it blocks still count. An unreachable job is not counted against you while it
  stays unreachable: it does not count as open when we check for progress, and its urgent wait
  does not run.
- The job board can come up late. Jobs that arrived before it was up are published at once when
  it comes up.

### 3.4 Grading topic

The simulator publishes `/fleet/events` (`fleet_interfaces/msg/FleetEvent`): collisions,
deliveries, robot faults and empty batteries. Use it for your evidence. **Your system must not depend on it**; it
may be absent during evaluation.

## 4. Part A: Take-home

### 4.1 Contract (your submission must follow this)

- **One command starts everything:** `ros2 launch fleet_coordinator exam_launch.py`. It must
  include `fleet_sim/launch/world_launch.py` and **forward the `scenario` argument** to it
  (default: the provided nominal scenario). The provided launch file does this; keep it that way.
  We launch your system with our own hidden scenarios this way.
- The coordinator runs as a node named **`/coordinator`**, in its **own process**. During
  evaluation **we will kill that process (SIGKILL) at arbitrary times.** Your system must recover
  on its own.
- **Files survive a kill.** The restarted coordinator runs on the same machine, so files the
  killed one wrote (for example under `/tmp`) are still there. Every evaluation run starts in a
  fresh container, so nothing carries over from one run to the next. On your own machine, files
  from earlier runs do remain.
- **Nothing is hardcoded** about the map, the robot names or the robot count. Read them from
  `/map_graph`.
- All tunable parameters live in YAML files that are actually loaded. We check this by comparing
  your nodes' parameters (`ros2 param dump`) with your YAML files.

### 4.2 Your starting point: `fleet_coordinator`

`src/fleet_coordinator` is the start of the coordinator. It builds and launches, but it does not
deliver anything yet. It gives you:

| File | What it holds |
|---|---|
| `launch/exam_launch.py` | The one command: the world, plus the coordinator in its own process, restarted after a kill |
| `params/coordinator.yaml` | The coordinator's parameters, loaded by the launch file |
| `fleet_coordinator/robot.py` | `RobotHandle`: one robot's status and odom, and its `navigate`, `load` and `unload` calls |
| `fleet_coordinator/coordinator.py` | The node: map, jobs, reservation bookkeeping, the decision loop, a heartbeat and a command log for your evidence, the state file. The `TODO`s are yours |
| `fleet_coordinator/graph.py` | The map as a graph, with shortest paths that avoid blocked nodes |
| `fleet_coordinator/state.py` | Writes and reads the state file safely (a kill mid-write leaves the old file intact) |

**The provided code contains a few faults.** We left them on purpose: code often arrives like
this, from a teammate or an agent. Find them, fix them, and report each one in `REPORT.md`
(§5.3). You may change any provided line, not only the `TODO`s; you answer for all of it.

**C++ is allowed, as a port.** You may rewrite the coordinator in C++ (`rclcpp`) at any time.
A port covers the whole package: `RobotHandle`, `Graph`, the state file and the node (one C++
process cannot use the Python classes). It must keep the contract: package `fleet_coordinator`
with executable `coordinator`, the launch command of §4.1, the node `/coordinator`, the topics
`/coordinator/heartbeat` and `/coordinator/commands`, and the design brief below (or your argued
changes to it). The port replaces the Python package in place (same folder and name; two
packages with one name do not build). Keep `launch/exam_launch.py` and `params/`, and install
them, with the `coordinator` executable, from your `CMakeLists.txt`. The faults are in the
provided code, so a port must deal with them too: report
each one you found (§5.3), whether you found it in the Python code, while porting, or in your
C++. We grade what is on `main`: the Python coordinator or the C++ port, not both. Porting is
extra work and earns no extra points by itself.

**Design brief.** These decisions are your starting point. We chose them to be simple and safe,
not fast. Get a working system on them first; then **improve them**, especially for throughput.
Every change you make must stay safe (no collisions, no deadlock), and `DESIGN.md` must say what
you changed, why, and what your evidence shows it gained.

1. **One node that never blocks.** The coordinator is one node on a single-threaded executor. No
   callback ever waits: every robot call is sent asynchronously, and its answer arrives in a
   callback that only updates the plan.
2. **A decision loop.** A timer (`_tick`) looks at the plan and sends each idle robot at most one
   request (`step`). Answers update the plan; the next tick sends the next request.
3. **Traffic by node reservation.** A robot holds the node it stands on. Before it leaves, it
   reserves every node of its path at once; the nodes behind it are freed as `navigate` feedback
   shows it has passed them. No node is ever held by two robots. The map checker proves this
   safe (`scenarios/README.md`, "Map rules"). It is also slow: a robot holds its whole route, so
   others wait even for parts it will not reach for a long time. This is the obvious place to
   gain throughput.
4. **Jobs.** An open urgent job comes before any normal one, then the nearest pickup. A robot
   carrying a parcel delivers it first.
5. **Failed robots.** A robot whose status has been silent for longer than `status_timeout_s`
   (sim time) has failed. The nodes it blocks stay reserved for the rest of the run.
6. **Restarts.** Before every command, the coordinator saves its plan to the state file. A
   restarted coordinator reloads it, and checks it against fresh status before trusting it.

### 4.3 Task 1: One robot

With a single robot, deliver every job on the nominal single-robot scenario
(`scenarios/single.yaml`). This is the wiring task: map, jobs, `navigate`, `load` and `unload`
working end to end. Expect the provided code to get in your way here.

### 4.4 Task 2: The fleet

With several robots on the nominal fleet scenario (`scenarios/fleet.yaml`):

- **No collisions.** A collision is two robot centers closer than 0.30 m.
- **No deadlock.** The fleet must never stop making progress while jobs are open.
- **Throughput.** Deliver as many jobs as you can.
- **Urgent jobs first.** When a robot takes a new job, an open urgent job beats any normal one.
  A robot already carrying a parcel delivers it first. We measure how long urgent jobs wait to
  be picked up.
- **Battery.** No robot may run flat. There is one charger.

### 4.5 Task 3: Things go wrong

Your system must keep delivering when:

- the `/coordinator` process is killed and restarted mid-run,
- a robot fails mid-route, possibly inside a single-lane corridor,
- `load` / `unload` are slow or fail,
- the map changes mid-run (an edge closes),
- the system starts in a different order (for example, the job board comes up late).

### 4.6 Evaluation variations

We run your submission against scenarios you have not seen. Expect changes in: map layout, robot
count, job rate and mix, service latency and failure rate, robot faults, coordinator kills, map
changes and startup order. **Design for robustness, not for the sample scenarios.**

## 5. Required deliverables

### 5.1 `DESIGN.md` (max 2 pages + diagram)

This document explains **your code**. Refer to functions by name.

1. **Node graph.** Every node, its process, and every topic, service and action, with the QoS of
   each and why (a diagram, plus a table).
2. **Callbacks.** Every callback in your coordinator: what triggers it, what it changes, and what
   it may send. Show that nothing blocks the executor, and say what the other callbacks do while
   one runs.
3. **Traffic and deadlock.** How your reservations keep robots apart, and why robots never wait on
   each other in a cycle. Argue it from your code; don't just assert it.
4. **Failures.** A table: failure → how you detect it → what you do → how long recovery takes.
   Cover at least every case in §4.5.
5. **State.** What goes into the state file and when. What does a restarted coordinator trust, and
   what does it check again?
6. **Changes to the design brief.** Every decision of §4.2 you changed or improved: why, why it
   is still safe, and what it gained (numbers from your evidence, before and after).
7. **Limits.** Where does your system break? Under what load or which failure?

### 5.2 `evidence/`

1. **`rosbag/`**: a rosbag2 recording of one complete nominal fleet run that includes **at least
   one coordinator kill**. Record `/fleet/events`, `/jobs`, `/jobs/done`, every
   `/robot_*/status` and your own coordination topics. Nothing in the scenario kills the
   coordinator for you: kill it yourself during the run, for example
   `pkill -9 -f lib/fleet_coordinator/coordinator` in a second terminal, and note when you did.
2. **`verify.py`**: a script **you write** that reads your bag and **prints numerical
   pass/fail** for: collisions (count), longest interval without progress while jobs were open
   (deadlock), jobs delivered per minute, lowest battery seen, and recovery time after each
   coordinator kill. A plot alone is not evidence. How it works and where you set the pass/fail
   limits are your choice; say why the limits are reasonable. **Progress** is a `load` or `unload` that succeeds.

   **Recovery time** is how long the fleet goes without a working coordinator after a kill:
   roughly, from the old coordinator's last sign of life to the new one's first command to a
   robot. The simulator's topics do not show either moment, so your bag needs your own evidence
   of them. The provided code publishes `/coordinator/heartbeat` (a kill shows as a gap) and
   `/coordinator/commands` (one message per command, if you call `_record` as its docstring
   says). Use them, or your own. Say what you measure and why it is a fair measure of recovery.
3. **`plots/`**: at minimum, jobs delivered vs time (with coordinator kills marked) and each
   robot's battery vs time.

### 5.3 `REPORT.md` (max 1.5 pages)

1. **Faults in the provided code.** One entry per fault you found:
   - **Where:** file and line in the **provided** code (for example `graph.py:40`), even if you
     ported to C++.
   - **How found:** the symptom and the tool, log or test that showed the cause, or "by reading"
     and what gave it away.
   - **Cause:** why it is wrong.
   - **Fix:** where the fix is in the code you submit (Python or C++, file and line).
   - **Proof:** a run or check of the **submitted** version that shows it is fixed.
2. How did you split the work between yourself and the agent? What did you verify yourself?
3. Name **three** things the agent got wrong or that you rejected, and how you found out.
4. What would you change with two more weeks?

### 5.4 Submission checklist

- [ ] `fleet_coordinator`, completed, buildable with `colcon build`
- [ ] `exam_launch.py`, and every parameter in `params/coordinator.yaml`
- [ ] `DESIGN.md`, `REPORT.md`
- [ ] `evidence/` (rosbag, `verify.py`, plots)
- [ ] Your CV (PDF), including your achievements and your university study plan
- [ ] `fleet_sim` and `fleet_interfaces` untouched

### 5.5 How to submit

1. **Create your repository from ours:** on the exam repository's GitHub page, click **Use this
   template → Create a new repository**. Do not fork it: a fork is public from the start and
   listed on our page, so others can see your work. Your new repository may stay **private**
   while you work.
2. Work in it, and commit and push often.
3. **By 2027/01/08 23:59 (Taiwan time)**, make the repository **public** and submit its URL, with
   your CV, through this form: **<https://forms.gle/U3vB8s4gok1i6oKc9>**.

We clone your repository right after the deadline and grade **the last commit on the `main`
branch** at that moment. Other branches are ignored, so merge your work into `main`. Upload your
CV in the form only, not in the repository: the repository is public.

## 6. Part B: Live session (60 min, agent allowed)

Everyone takes Part B at the same time, on their own machine. At the start you get a repository
with a complete coordinator, built on the same starting code as Part A, and a short brief. You
have one hour for all of it, in any order:

- **Find and fix.** The coordinator is wrong in several ways. Some show in RViz, some do not.
  Find the faults, explain them, fix what you can, and show that each fix works.
- **One small change.** The brief asks for one new behavior. Implement it and verify it.

Keep notes as you go in `NOTES.md` (a template is in the repository): for each fault or change,
what you found, what you checked and why, and how you verified the fix. At the end, hand in the
workspace, `NOTES.md`, and your agent transcript for Part B (export, screenshots or logs) in
`transcripts/`. Messy is fine. If you used no agent, say so in `NOTES.md`.

**No agent account?** You do not need a paid one. If you have none, or only a free tier that may
run out during the hour, say so in the submission form (§5.5): a club member lends you their
agent account for Part B. Not using an agent costs you no points.

We judge **how** you used your agent from the transcript and your notes: whether you gave it
evidence, checked its answers, and noticed when it was wrong. In Part C we ask about your Part B
work.

## 7. Part C: Design defense and interview (25 min)

A conversation in three parts:

1. **Your Part A code:** walk us through it, with your `DESIGN.md` and `REPORT.md`: the faults
   you found, and how ROS 2 runs your code: callbacks and executors, QoS, actions and services,
   sim time, failure handling and recovery.
2. **Your Part B work:** from your notes and transcript.
3. **Your experience:** from your CV.

Expect "why" and "what if" questions.

**You open with a presentation of up to 3 minutes (required).** Show us whatever explains your
work best: a diagram of your node graph, a plot from your evidence, a short screen recording of a
run, or a live demo if it starts within a minute. Bring it on your own laptop; if you cannot,
tell us in the submission form. It counts as part of the conversation about your Part A work: use
it to point us at what you are proud of. We stop you at 3 minutes and may interrupt with
questions.

## 8. Scoring

| Dimension | Points |
|---|---|
| Hidden-scenario results (A) | 20 |
| Design document, verification evidence and report (A) | 15 |
| Live debugging, including agent use (B) | 30 |
| Design defense and interview (C) | 35 |
| **Total** | **100** |

Detailed marking criteria are internal.

---

# 中文版（繁體中文）

> 以下為上方英文內容的中文翻譯。介面名稱、指令與程式碼保留英文原文。兩者如有出入，以英文版為準。

# DIT 軟體組入社考試：車隊協調（ROS 2，可使用 Agent）

> 給考生的文件。開始前請完整讀過一遍。

## 0. 故事背景

社團的包裹機器人共用一間擁擠的工作室：單線道走廊、一扇窄門，還有唯一一座充電座。每台機器人都能自己從一個節點開到下一個節點，但沒有人告訴它們誰先走。結果機器人在走廊裡迎面卡住、在門口永遠排隊，等充電等到沒電。

你的任務是完成**車隊協調器**：負責派發工作、決定誰可以使用地圖的哪個部分，並在出狀況時讓車隊繼續運作的那個節點。我們會給你它的起始程式碼和主要的設計決策。剩下的由你完成，找出我們給的程式碼裡哪裡有問題，並說明整套程式怎麼運作。

## 1. 規則

1. **允許使用 coding agent**（Claude Code、Copilot、Cursor、Codex，什麼都可以）。我們不是在測你會不會打 ROS 2 程式碼，而是在測你是否**理解**你交出的 ROS 2 程式碼、能不能**驗證**與**除錯**它，並把它**解釋**清楚。
2. **你要為你交出的每一行程式碼負責。** 面試時，我們會針對任何部分問「為什麼」。
3. **繳交你在 B 部分的 agent 對話紀錄**（§6）。A 部分不需要對話紀錄：你和 agent 怎麼合作，寫在 `REPORT.md`（§5.3）。
4. **不要修改 `fleet_sim` 或 `fleet_interfaces`。** 評分時我們會換成自己的版本。你的成果放在 `fleet_coordinator`（§4.2）中；需要的話也可以加上你自己的 package。
5. 環境：**ROS 2 Humble** 搭配 **Cyclone DDS**（`rmw_cyclonedds_cpp`），透過 `docker/local` 執行（見 `README.md`）。我們評分時使用相同環境。起始程式碼是 Python。你可以依照 §4.2 的條件，把協調器移植到 C++。

## 2. 考試架構

| 部分 | 形式 | 時間 | 比重 |
|---|---|---|---|
| A | 帶回家作業：完成並修正提供的協調器，附上設計文件與佐證，與履歷一起繳交 | 2026/12/07 至 2027/01/08 23:59（台灣時間） | 35% |
| B | 現場除錯，所有人同時進行（可使用 agent） | 60 分鐘 | 30% |
| C | 設計答辯與面試 | 25 分鐘 | 35% |

B、C 部分在 2027/01/16 進行：下午 B 部分，晚上 C 部分。面試時間會事先通知。

## 3. 世界（已提供）

`ros2 launch fleet_sim world_launch.py` 會啟動模擬器（`/fleet_sim`）、工作看板（`/job_board`）以及 RViz 畫面。參數：`scenario:=<file>`、`rviz:=false`（無畫面模式）以及 `real_time_factor:=<x>`（以真實時間的 x 倍速執行，適合長時間測試）。

所有提供的節點都使用**模擬時間**（`/clock`，50 Hz）。你所有的節點都必須設定 `use_sim_time: true`。我們評分時可能會把 `real_time_factor` 設為大於 1，所以你的系統不能有任何部分依賴牆上時鐘時間（wall-clock time）。

一次執行的所有內容（地圖、機器人、工作、貨物作業時間、故障、地圖變更）都來自**情境檔（scenario file）**。格式說明在 `src/fleet_sim/scenarios/README.md`。請撰寫你自己的情境來測試系統；可用 `ros2 run fleet_sim check_scenario <file>` 驗證情境檔。你的協調器**不可以**讀取情境檔：裡面寫著未來會發生的事（故障、kill）。需要的資訊請從 topic 取得，例如從 `status` 推算電量消耗。我們的情境數值和提供的範例不同。

### 3.1 地圖

地圖是一張圖（graph），從情境檔載入，並發布在 `/map_graph`（`fleet_interfaces/msg/MapGraph`，reliable、transient local、depth 1）。

- **節點（node）** 有 id、位置（公尺，座標系 `map`）以及種類：`waypoint`、`pickup`、`dropoff`、`charger` 或 `home`。
- **邊（edge）** 連接兩個節點，兩個方向都可以行駛。邊分為**單線道**或**雙線道**，並且可能是**封閉**的。
- `robots` 列出機器人名稱（例如 `robot_1`、`robot_2`）。每台機器人從一個 `home` 節點出發。機器人數量與地圖**會隨情境改變**。
- 地圖可能會在**執行途中以更高的 `version` 重新發布**（例如某條邊被封閉或重新開放）。新版本會取代舊版本。邊被封閉時已經在該邊上行駛的機器人，會把那條邊開完。

### 3.2 機器人

每台機器人都在自己的 namespace 中（`/robot_1/...`）。半徑 0.15 m、最高速度 0.5 m/s、加速度 0.5 m/s²（各情境的確切數值見情境檔中的 `robot_model`）。每台機器人提供：

| 介面 | 型別 | 說明 |
|---|---|---|
| `navigate` | action `fleet_interfaces/action/Navigate` | 沿著一串節點 id 組成的路徑行駛。見下方。 |
| `load` | service `fleet_interfaces/srv/CargoOp` | 拿取某個工作的包裹。見下方。 |
| `unload` | service `fleet_interfaces/srv/CargoOp` | 放下包裹。見下方。 |
| `status` | topic `fleet_interfaces/msg/RobotStatus` | 目前所在節點、攜帶的工作、電量。以 5 Hz 發布。 |
| `odom` | topic `nav_msgs/msg/Odometry` | 位姿與速度。也會發布 TF `map → robot_N/base_link`。 |

**`navigate` 的行為：**
- `path[0]` 必須是機器人目前所在的節點。相鄰的節點之間必須有一條開放的邊相連。只有一個節點的路徑會立即成功。
- **無效的 goal 會被拒絕**：路徑錯誤、經過封閉的邊，或機器人忙碌中（已在導航，或正在 load/unload）。**只能在前一個 goal 結束後才送出新的 goal；要改變計畫，請先 cancel。** Action 不會附帶拒絕原因；原因會記錄在模擬器的 log 中。
- 驅動器會沿著邊行駛。當路徑（幾乎）直行時，它會直接開過節點；當路徑轉彎時，它會停下來原地轉向。它會平順地加速與煞車，並且一定精準停在最後一個節點上。
- 在雙線道上機器人靠右行駛（距中線 0.2 m），並在距離每個節點 0.25 m 內併回中線。在單線道上則沿中線行駛。
- **驅動器不會閃避其他機器人。** 機器人會互相穿過，任何距離小於 0.30 m 的接觸都算一次碰撞。閃避是你的工作。
- **收到 cancel 時，機器人會開完目前所在的邊，停在下一個節點**（結果為 `canceled`，並附上 `final_node`）。機器人只會停在節點上。
- 如果路徑上的某條邊在機器人抵達前被封閉，機器人會停在那條邊之前的最後一個節點，該 goal 會被 abort。
- Feedback 大約每 0.2 秒（模擬時間）發布一次，內容是 `next_index` 與剩餘距離。`next_index = k` 表示機器人正在行駛 `path[k-1] → path[k]` 這條邊。機器人離開 `path[k-1]` 的那一刻它就變成 `k`，所以那時機器人其實還壓在該節點上。

**`load` / `unload` 的行為：**
- 如果請求無法執行（機器人忙碌、不在該工作的 pickup/dropoff 節點、工作不存在或尚未發布、已被其他機器人載走、沒有攜帶該工作），呼叫會**立刻**回傳 `success: false` 並附上原因。
- 否則，呼叫要等到作業結束才會回傳，也就是**幾秒之後**（時間長短不一）。它仍可能失敗（`success: false`，「try again」）；此時不會有任何改變。這段期間機器人處於忙碌狀態。
- 一台機器人一次只能攜帶一個包裹。
- 失敗呼叫的 `message` 一定是下列其中之一（`<>` 中的文字會變動）。你可以依賴這些文字：

  | `message` | 何時出現 |
  |---|---|
  | `robot not responding` | 機器人已故障（見「故障」）。 |
  | `robot is busy (<state>)` | 機器人正在導航、load 或 unload。 |
  | `unknown job "<job>"` | 沒有這個工作，或尚未發布。 |
  | `already carrying job "<job>"` | 已攜帶包裹（可能就是這一個）時呼叫 `load`。 |
  | `job "<job>" was already delivered` | 對已送達的工作呼叫 `load`。 |
  | `job "<job>" is already loaded on <robot>` | 對其他機器人正在攜帶的工作呼叫 `load`。 |
  | `not at the pickup node "<node>"` | 不在該工作的 pickup 節點時呼叫 `load`。 |
  | `not carrying job "<job>"` | 對這台機器人沒有攜帶的工作呼叫 `unload`。 |
  | `not at the dropoff node "<node>"` | 不在該工作的 dropoff 節點時呼叫 `unload`。 |
  | `<op> failed, try again` | 作業有執行但失敗（`<op>` 為 `load` 或 `unload`）。沒有任何改變。 |

**電池：** 依行駛距離消耗。機器人在 `charger` 節點閒置時會充電（只是開過去不會充）。電量降到 0% 的機器人會在原地永久停止，並視為損失。

**故障：** 機器人隨時可能故障，即使在邊的中間也一樣。它會停在原地，並且仍然實體占據該位置。它的 `status`、`odom` 與 TF 會停止發布。正在進行中的 `navigate` goal 或 `load`/`unload` 呼叫**永遠不會完成**。新的 goal 會被拒絕，新的 `load`/`unload` 呼叫會以「robot not responding」失敗。故障機器人上的包裹會遺失；該工作不會算在你頭上。故障的機器人在該次執行中不會恢復。正常的機器人每 0.2 秒（模擬時間）發布一次 `status`，不會中斷。

### 3.3 工作

- 新工作會出現在 `/jobs`（`fleet_interfaces/msg/Job`，reliable、transient local、depth 100）。每個工作有 id、pickup 節點、dropoff 節點、優先度（`NORMAL` 或 `URGENT`）以及截止時間。
- 當某台機器人在 pickup 完成 `load`，之後又在 dropoff 完成 `unload`，該工作即算**送達**。已送達的工作 id 會發布在 `/jobs/done`（`std_msgs/msg/String`，reliable、transient local、depth 100）。
- 整個執行期間都會持續有新工作。超過截止時間的工作仍可送達，但逾期送達的分數較低。
- 工作**無法抵達**的意思是：沒有任何一台未故障的機器人能先開到它的 pickup、再開到它的 dropoff；如果工作已經被某台機器人載著，則是那台機器人開不到 dropoff。路徑只算開放的邊。故障的機器人會擋住它停下的節點，或它停下時所在的邊的兩個端點。電池耗盡的機器人不算故障：被它擋住的工作照樣計算。工作在無法抵達的期間不會算在你頭上：檢查是否持續前進時，它不算未完成的工作，緊急工作的等待時間也暫停計算。
- 工作看板可能較晚啟動。在它啟動之前就已出現的工作，會在它啟動時一次發布出來。

### 3.4 評分用 topic

模擬器會發布 `/fleet/events`（`fleet_interfaces/msg/FleetEvent`）：碰撞、送達、機器人故障以及電池耗盡。請用它來製作佐證。**你的系統不能依賴它**；評分時它可能不存在。

## 4. A 部分：帶回家作業

### 4.1 規範（你的繳交內容必須遵守）

- **一個指令啟動所有東西：** `ros2 launch fleet_coordinator exam_launch.py`。它必須 include `fleet_sim/launch/world_launch.py`，並**把 `scenario` 參數轉傳**給它（預設值：提供的 nominal 情境）。提供的 launch 檔已經這樣做，請保持如此。我們會用這種方式，以我們自己的隱藏情境啟動你的系統。
- 協調器以名為 **`/coordinator`** 的節點執行，並且在**獨立的 process** 中。評分期間**我們會在任意時間點 kill 這個 process（SIGKILL）。** 你的系統必須自行恢復。
- **檔案在 kill 之後仍然存在。** 重新啟動的協調器跑在同一台機器上，所以被 kill 的那個 process 寫下的檔案（例如在 `/tmp` 底下）都還在。每一次評分執行都從全新的 container 開始，所以不會有任何東西從上一次執行留到下一次。在你自己的機器上，之前執行留下的檔案則會一直存在。
- 地圖、機器人名稱或機器人數量**一律不得寫死**。請從 `/map_graph` 讀取。
- 所有可調參數都放在實際會被載入的 YAML 檔中。我們會比對你節點的參數（`ros2 param dump`）和你的 YAML 檔來檢查。

### 4.2 你的起點：`fleet_coordinator`

`src/fleet_coordinator` 是協調器的起始程式碼。它能建置、能啟動，但還不會送任何貨。它提供：

| 檔案 | 內容 |
|---|---|
| `launch/exam_launch.py` | 那一個指令：啟動世界，以及在獨立 process 中執行、被 kill 後會重新啟動的協調器 |
| `params/coordinator.yaml` | 協調器的參數，由 launch 檔載入 |
| `fleet_coordinator/robot.py` | `RobotHandle`：一台機器人的 status 與 odom，以及它的 `navigate`、`load`、`unload` 呼叫 |
| `fleet_coordinator/coordinator.py` | 節點本體：地圖、工作、預約紀錄、決策迴圈、給佐證用的 heartbeat 與指令紀錄、狀態檔。`TODO` 是你的部分 |
| `fleet_coordinator/graph.py` | 把地圖表示成圖，提供避開被封鎖節點的最短路徑 |
| `fleet_coordinator/state.py` | 安全地寫入與讀取狀態檔（寫到一半被 kill，舊檔案仍然完整） |

**提供的程式碼裡有幾個錯誤。** 這是我們故意留的：程式碼常常就是這樣來到你手上，不管是來自隊友還是 agent。找出它們、修好它們，並在 `REPORT.md`（§5.3）中逐一說明。你可以修改任何一行提供的程式碼，不只是 `TODO`；每一行都由你負責。

**可以使用 C++，但要以移植的方式。** 你可以在任何時候把協調器改寫成 C++（`rclcpp`）。移植要涵蓋整個 package：`RobotHandle`、`Graph`、狀態檔與節點本體（一個 C++ process 無法使用 Python 的 class）。移植版必須維持規範：package 名稱 `fleet_coordinator`、執行檔 `coordinator`、§4.1 的啟動指令、節點 `/coordinator`、`/coordinator/heartbeat` 與 `/coordinator/commands` 這兩個 topic，以及下方的設計說明（或你論證過的更動）。移植版要直接取代原本的 Python package（同一個資料夾、同一個名稱；兩個同名的 package 無法建置）。保留 `launch/exam_launch.py` 與 `params/`，並在你的 `CMakeLists.txt` 中把它們和 `coordinator` 執行檔一起安裝。錯誤藏在提供的程式碼裡，所以移植時也必須處理它們：你找到的每一個都要寫進報告（§5.3），不論是在 Python 程式碼中、移植過程中，還是在你的 C++ 裡找到的。我們評分 `main` 上的版本：Python 協調器或 C++ 移植版擇一，不會兩個都評。移植是額外的工作，本身不會加分。

**設計說明。** 以下決策是你的起點。我們選它們是因為簡單、安全，而不是因為快。先在它們上面做出能動的系統；接著**改進它們**，特別是吞吐量。你做的每個改動都必須維持安全（不碰撞、不死結），並在 `DESIGN.md` 說明你改了什麼、為什麼，以及你的佐證顯示它帶來了多少改善。

1. **一個永不阻塞的節點。** 協調器是一個跑在 single-threaded executor 上的節點。任何 callback 都不會等待：每個對機器人的呼叫都以非同步方式送出，回應會在一個只負責更新計畫的 callback 中抵達。
2. **決策迴圈。** 一個 timer（`_tick`）檢視計畫，並對每台閒置的機器人最多送出一個請求（`step`）。回應會更新計畫；下一次 tick 再送出下一個請求。
3. **以節點預約管理交通。** 機器人占有它所站的節點。出發前，它一次預約路徑上的所有節點；`navigate` 的 feedback 顯示它已經通過的節點會被釋放。任何節點都不會同時被兩台機器人占有。地圖檢查器證明了這套方式是安全的（`scenarios/README.md` 的「Map rules」）。但它也很慢：機器人占著整條路線，其他機器人連它很久之後才會走到的路段都得等。這是提升吞吐量最明顯的地方。
4. **工作。** 尚未處理的緊急工作優先於任何一般工作，其次選最近的取件點。已經載著包裹的機器人先把它送完。
5. **故障的機器人。** status 沉默超過 `status_timeout_s`（模擬時間）的機器人視為故障。它擋住的節點在這次執行剩下的時間裡都保持預約。
6. **重新啟動。** 每送出一個指令之前，協調器都會把計畫存進狀態檔。重新啟動的協調器會重新載入它，並在信任它之前先用最新的 status 核對。

### 4.3 任務 1：一台機器人

在單機器人的 nominal 情境（`scenarios/single.yaml`）中，只用一台機器人送達所有工作。這是串接任務：讓地圖、工作、`navigate`、`load` 與 `unload` 從頭到尾跑通。在這一步，提供的程式碼可能就會出問題。

### 4.4 任務 2：車隊

在多台機器人的 nominal 車隊情境（`scenarios/fleet.yaml`）中：

- **不能碰撞。** 碰撞的定義是兩台機器人中心距離小於 0.30 m。
- **不能死結。** 只要還有未完成的工作，車隊就不能停止前進。
- **吞吐量。** 盡可能送達越多工作越好。
- **緊急工作優先。** 機器人接新工作時，只要有尚未處理的緊急工作，就要優先於任何一般工作。已經載著包裹的機器人先把它送完。我們會量測緊急工作等待被取件的時間。
- **電池。** 任何機器人都不能沒電。充電座只有一座。

### 4.5 任務 3：出狀況時

在以下情況下，你的系統必須持續送貨：

- `/coordinator` process 在執行途中被 kill 並重新啟動，
- 某台機器人在行駛途中故障，可能就停在單線道走廊裡，
- `load` / `unload` 很慢或失敗，
- 地圖在執行途中改變（某條邊被封閉），
- 系統以不同順序啟動（例如工作看板較晚啟動）。

### 4.6 評分時的變化

我們會用你沒看過的情境執行你的作品。預期會有以下變化：地圖配置、機器人數量、工作產生頻率與組成、服務延遲與失敗率、機器人故障、協調器被 kill、地圖變更以及啟動順序。**請針對穩健性設計，而不是針對範例情境。**

## 5. 必須繳交的內容

### 5.1 `DESIGN.md`（最多 2 頁 + 圖）

這份文件說明**你的程式碼**。提到程式時請寫出函式名稱。

1. **節點圖。** 每個節點、它所在的 process，以及每個 topic、service 與 action，加上各自的 QoS 與理由（一張圖加一張表）。
2. **Callback。** 你協調器中的每個 callback：什麼會觸發它、它改變什麼、它可能送出什麼。證明沒有任何東西會阻塞 executor，並說明一個 callback 執行時其他 callback 的情況。
3. **交通與死結。** 你的預約如何讓機器人彼此保持距離，以及為什麼機器人永遠不會彼此循環等待。請從你的程式碼論證，不要只是斷言。
4. **故障。** 一張表：故障 → 如何偵測 → 如何處理 → 恢復需要多久。至少涵蓋 §4.5 中的每一種情況。
5. **狀態。** 狀態檔裡存了什麼、什麼時候寫入。重新啟動的協調器信任哪些資訊，又會重新檢查哪些？
6. **對設計說明的更動。** 你改動或改進了 §4.2 的哪些決策：為什麼、為什麼仍然安全，以及帶來了多少改善（用你佐證中改動前後的數字）。
7. **極限。** 你的系統在哪裡會失效？在什麼負載或哪種故障下？

### 5.2 `evidence/`

1. **`rosbag/`**：一次完整 nominal 車隊執行的 rosbag2 錄製檔，其中**至少包含一次協調器被 kill**。錄製 `/fleet/events`、`/jobs`、`/jobs/done`、每個 `/robot_*/status` 以及你自己的協調用 topic。情境檔不會幫你 kill 協調器：請在執行期間自己 kill 它，例如在另一個 terminal 執行 `pkill -9 -f lib/fleet_coordinator/coordinator`，並記下 kill 的時間。
2. **`verify.py`**：**由你自己撰寫**的程式，讀取你的 bag，並針對以下項目**印出數值化的 pass/fail**：碰撞（次數）、有未完成工作時最長的無進展時間（死結）、每分鐘送達的工作數、觀察到的最低電量，以及每次協調器被 kill 後的恢復時間。只有圖不算佐證。它怎麼寫、pass/fail 的門檻設在哪裡，都由你決定；請說明門檻為什麼合理。**進展**指一次成功的 `load` 或 `unload`。

   **恢復時間**是協調器被 kill 後，車隊沒有可用協調器的時間：大致是從舊協調器最後一次有反應，到新協調器第一次對機器人下指令。模擬器的 topic 看不到這兩個時間點，所以你的 bag 裡需要有你自己的佐證。提供的程式碼會發布 `/coordinator/heartbeat`（kill 會顯示成一段空白）與 `/coordinator/commands`（只要你照 `_record` 的 docstring 呼叫它，每個指令就有一則訊息）。可以使用它們，也可以用你自己的。請說明你量的是什麼，以及為什麼它能公平地代表恢復時間。
3. **`plots/`**：至少要有送達工作數對時間的圖（標出協調器被 kill 的時間點），以及每台機器人電量對時間的圖。

### 5.3 `REPORT.md`（最多 1.5 頁）

1. **提供的程式碼中的錯誤。** 你找到的每一個錯誤各寫一項：
   - **位置：** 在**提供的**程式碼中的檔案與行號（例如 `graph.py:40`），即使你已經移植到 C++ 也一樣。
   - **怎麼找到：** 症狀，以及讓你找到原因的工具、log 或測試；或寫「讀程式碼發現」並說明是什麼露出了破綻。
   - **原因：** 為什麼它是錯的。
   - **修正：** 修正在你繳交的程式碼中的位置（Python 或 C++，檔案與行號）。
   - **證明：** 一次對**繳交版本**的執行或檢查，顯示它已經修好。
2. 你和 agent 之間如何分工？哪些部分是你自己驗證的？
3. 列出 agent 做錯或被你否決的**三件**事，以及你是怎麼發現的。
4. 如果再多兩週，你會改什麼？

### 5.4 繳交檢查清單

- [ ] 完成的 `fleet_coordinator`，可用 `colcon build` 建置
- [ ] `exam_launch.py`，以及寫在 `params/coordinator.yaml` 中的所有參數
- [ ] `DESIGN.md`、`REPORT.md`
- [ ] `evidence/`（rosbag、`verify.py`、圖表）
- [ ] 你的履歷（PDF），包含優秀表現與大學讀書計畫
- [ ] `fleet_sim` 與 `fleet_interfaces` 未經修改

### 5.5 繳交方式

1. **從我們的 repository 建立你自己的 repository：** 在考題 repository 的 GitHub 頁面點 **Use this template → Create a new repository**。不要用 fork：fork 一開始就是公開的，而且會列在我們的頁面上，別人看得到你的作業。作業期間你的新 repository 可以設為**私人**。
2. 在裡面作答，經常 commit 並 push。
3. **在 2027/01/08 23:59（台灣時間）前**，把 repository 改為**公開**，並透過這份表單繳交它的網址與你的履歷：**<https://forms.gle/U3vB8s4gok1i6oKc9>**。

截止後我們會立刻 clone 你的 repository，並以當下 **`main` 分支的最後一個 commit** 評分。其他分支不會看，請把作業合併進 `main`。履歷只上傳到表單，不要放進 repository：repository 是公開的。

## 6. B 部分：現場考試（60 分鐘，可使用 agent）

所有人同時進行，在自己的電腦上作答。開始時你會拿到一個 repository，裡面有一個完整的協調器（建立在和 A 部分相同的起始程式碼上）以及一份簡短說明。整整一小時，順序自己安排：

- **找出並修正。** 這個協調器有好幾處是錯的。有些在 RViz 裡看得到，有些看不到。找出問題、解釋它們、盡量修好，並證明每個修正有效。
- **一個小改動。** 說明中會要求一項新功能。實作它並驗證它。

過程中請在 `NOTES.md` 做筆記（repository 裡有範本）：每個問題或改動，你發現了什麼、檢查了什麼、為什麼檢查，以及你怎麼驗證修正。結束時繳交 workspace、`NOTES.md`，以及你在 B 部分的 agent 對話紀錄（匯出檔、截圖或 log），放在 `transcripts/`。亂一點沒關係。如果你沒有使用 agent，請在 `NOTES.md` 中說明。

**沒有 agent 帳號？** 你不需要付費帳號。如果你沒有帳號，或只有免費方案、可能在這一小時內用完額度，請在繳交表單（§5.5）中說明：B 部分會由社團成員借你他們的 agent 帳號。不使用 agent 不會扣分。

我們會從對話紀錄和你的筆記判斷你**如何**使用 agent：你是否提供它佐證、是否檢查它的答案，以及能否察覺它出錯。C 部分會針對你在 B 部分的過程提問。

## 7. C 部分：設計答辯與面試（25 分鐘）

對談分三部分：

1. **你在 A 部分的程式碼：** 帶我們看過一遍，搭配你的 `DESIGN.md` 與 `REPORT.md`：你找到的錯誤，以及 ROS 2 如何執行你的程式碼：callback 與 executor、QoS、action 與 service、模擬時間、故障處理與恢復。
2. **你在 B 部分的過程：** 根據你的筆記與對話紀錄。
3. **你的經歷：** 根據你的履歷。

預期會有「為什麼」和「如果……會怎樣」的問題。

**開場請你先用最多 3 分鐘展示（必要）。** 用最能說明你成果的方式：節點架構圖、佐證裡的圖表、一段執行的螢幕錄影，或一分鐘內能啟動的現場 demo。請用自己的筆電；如果沒辦法，請在繳交表單中說明。這段展示算在 A 部分的對談裡：用它帶我們看你最得意的部分。滿 3 分鐘我們會請你停下，過程中也可能打斷提問。

## 8. 評分

| 面向 | 分數 |
|---|---|
| 隱藏情境結果（A） | 20 |
| 設計文件、驗證佐證與報告（A） | 15 |
| 現場除錯，含 agent 使用（B） | 30 |
| 設計答辯與面試（C） | 35 |
| **總分** | **100** |

詳細評分標準不公開。
