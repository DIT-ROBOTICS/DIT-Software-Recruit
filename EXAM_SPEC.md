# DIT Software Admission Exam: Fleet Coordination (ROS 2, Agent-Allowed)

> Candidate-facing document. Read it fully before you start.

## 0. Story

The club's parcel robots share a cramped workshop: one-lane corridors, a narrow doorway and a
single charging dock. Each robot can drive itself from node to node, but nobody tells them who
goes first. Robots meet head-on in corridors, queue forever at the door, and run flat while
waiting for the charger.

Your job is to build the **fleet coordination system**: the nodes that hand out jobs, decide who
may use which part of the map, and keep the fleet working when things fail.

## 1. Rules

1. **Coding agents are allowed** (Claude Code, Copilot, Cursor, Codex, anything).
   We are not testing whether you can type ROS 2 code. We are testing whether you can
   **design, verify, debug and defend** a robotics system.
2. **You are responsible for every line you submit.** In the interview we will ask "why" about
   any part of it.
3. **Hand in your agent transcript for Part B** (§6). Part A needs no transcript: `REPORT.md`
   (§5.3) covers how you worked with your agent.
4. **Do not modify `fleet_sim` or `fleet_interfaces`.** We replace them with our own copies when
   grading. Put your work in your own package(s).
5. Environment: **ROS 2 Humble** with **Cyclone DDS** (`rmw_cyclonedds_cpp`), via
   `docker/local` (see `README.md`). We evaluate with the same setup. Python or C++, your choice.

## 2. Exam structure

| Part | Format | Time | Weight |
|---|---|---|---|
| A | Take-home: system + design document + evidence, handed in with your CV | 2026/11/30 to 2027/01/08 23:59 (Taiwan time) | 35% |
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

- **One command starts everything:** `ros2 launch <your_package> exam_launch.py`. It must include
  `fleet_sim/launch/world_launch.py` and **forward the `scenario` argument** to it (default: the
  provided nominal scenario). We launch your system with our own hidden scenarios this way.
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

### 4.2 Task 1: One robot

With a single robot, deliver every job on the nominal single-robot scenario
(`scenarios/single.yaml`). This is the wiring task: map, jobs, `navigate`, `load` and `unload`
working end to end.

### 4.3 Task 2: The fleet

With several robots on the nominal fleet scenario (`scenarios/fleet.yaml`):

- **No collisions.** A collision is two robot centers closer than 0.30 m.
- **No deadlock.** The fleet must never stop making progress while jobs are open.
- **Throughput.** Deliver as many jobs as you can.
- **Urgent jobs first.** When a robot takes a new job, an open urgent job beats any normal one.
  A robot already carrying a parcel delivers it first. We measure how long urgent jobs wait to
  be picked up.
- **Battery.** No robot may run flat. There is one charger.

### 4.4 Task 3: Things go wrong

Your system must keep delivering when:

- the `/coordinator` process is killed and restarted mid-run,
- a robot fails mid-route, possibly inside a single-lane corridor,
- `load` / `unload` are slow or fail,
- the map changes mid-run (an edge closes),
- the system starts in a different order (for example, the job board comes up late).

### 4.5 Evaluation variations

We run your submission against scenarios you have not seen. Expect changes in: map layout, robot
count, job rate and mix, service latency and failure rate, robot faults, coordinator kills, map
changes and startup order. **Design for robustness, not for the sample scenarios.**

## 5. Required deliverables

### 5.1 `DESIGN.md` (max 2 pages + diagram)

1. **Node graph.** Every node you run, which process it lives in, and every topic, service and
   action between them (a diagram, plus a table).
2. **Interfaces.** For each interface you defined: why a topic, service or action? Which QoS, and
   why?
3. **Concurrency.** What can block in each node (waiting on a robot, a service, a lock), for
   how long, and how the node stays responsive meanwhile. Show that no node can freeze itself.
4. **Map deadlock.** How do you guarantee robots never wait on each other in a cycle? Argue it,
   don't just assert it.
5. **Failures.** A table: failure → how you detect it → what you do → how long recovery takes.
   Cover at least every case in §4.4.
6. **State.** What state does the coordinator keep? What is lost when it dies, and how is it
   rebuilt?
7. **Limits.** Where does your design break? Under what load or which failure?

### 5.2 `evidence/`

1. **`rosbag/`**: a rosbag2 recording of one complete nominal fleet run that includes **at least
   one coordinator kill**. Record `/fleet/events`, `/jobs`, `/jobs/done`, every
   `/robot_*/status` and your own coordination topics. Nothing in the scenario kills the
   coordinator for you: kill it yourself during the run, for example
   `pkill -9 -f <your coordinator executable>` in a second terminal, and note when you did.
2. **`verify.py`**: a script **you write** that reads your bag and **prints numerical
   pass/fail** for: collisions (count), longest interval without progress while jobs were open
   (deadlock), jobs delivered per minute, lowest battery seen, and recovery time after each
   coordinator kill. A plot alone is not evidence. How it works and where you set the pass/fail
   limits are your choice; say why the limits are reasonable. **Progress** is a `load` or `unload` that succeeds.

   **Recovery time** is how long the fleet goes without a working coordinator after a kill:
   roughly, from the old coordinator's last sign of life to the new one's first command to a
   robot. The simulator's topics do not show either moment, so your bag needs your own evidence
   of them. How you get it is up to you. One simple way: a heartbeat topic (the kill shows as a
   gap) and a message for each command your coordinator sends. Say what you measure and why it is
   a fair measure of recovery.
3. **`plots/`**: at minimum, jobs delivered vs time (with coordinator kills marked) and each
   robot's battery vs time.

### 5.3 `REPORT.md` (max 1 page)

1. How did you split the work between yourself and the agent? What did you verify yourself?
2. Name **three** things the agent got wrong or that you rejected, and how you found out.
3. What would you change with two more weeks?

### 5.4 Submission checklist

- [ ] Your package(s), buildable with `colcon build`
- [ ] `exam_launch.py` and YAML parameters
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

Everyone takes Part B at the same time, on their own machine, in a fresh workspace. Three
segments, with a clock running. Each segment starts when we announce it:

1. **Review (20 min).** You get a coordinator written the way an agent would write it. It builds
   and mostly runs, but it is wrong in several ways. Find the faults, explain them, and fix what
   you can.
2. **Diagnosis (25 min).** A workspace that does not work end to end. Find out why using ROS 2
   tooling.
3. **Change request (15 min).** A new requirement is announced. Implement and verify it.

Keep notes as you go in `NOTES.md` (a template is in the workspace): for each segment, what you
found, what you checked and why, and how you verified the fix. At the end, hand in the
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

1. **Your Part A design:** your `DESIGN.md`, `REPORT.md` and your system's behavior, and system
   design in general: interface choice, executors and callback groups, QoS, failure handling,
   state and recovery.
2. **Your Part B work:** from your notes and transcript.
3. **Your experience:** from your CV.

Expect "why" and "what if" questions.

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

你的任務是打造**車隊協調系統**：負責派發工作、決定誰可以使用地圖的哪個部分，並在出狀況時讓車隊繼續運作的那些節點。

## 1. 規則

1. **允許使用 coding agent**（Claude Code、Copilot、Cursor、Codex，什麼都可以）。我們不是在測你會不會打 ROS 2 程式碼，而是在測你能不能**設計、驗證、除錯並說明理由**來完成一個機器人系統。
2. **你要為你交出的每一行程式碼負責。** 面試時，我們會針對任何部分問「為什麼」。
3. **繳交你在 B 部分的 agent 對話紀錄**（§6）。A 部分不需要對話紀錄：你和 agent 怎麼合作，寫在 `REPORT.md`（§5.3）。
4. **不要修改 `fleet_sim` 或 `fleet_interfaces`。** 評分時我們會換成自己的版本。請把你的成果放在你自己的 package 裡。
5. 環境：**ROS 2 Humble** 搭配 **Cyclone DDS**（`rmw_cyclonedds_cpp`），透過 `docker/local` 執行（見 `README.md`）。我們評分時使用相同環境。Python 或 C++ 任選。

## 2. 考試架構

| 部分 | 形式 | 時間 | 比重 |
|---|---|---|---|
| A | 帶回家作業：系統 + 設計文件 + 佐證，與履歷一起繳交 | 2026/11/30 至 2027/01/08 23:59（台灣時間） | 35% |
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

- **一個指令啟動所有東西：** `ros2 launch <your_package> exam_launch.py`。它必須 include `fleet_sim/launch/world_launch.py`，並**把 `scenario` 參數轉傳**給它（預設值：提供的 nominal 情境）。我們會用這種方式，以我們自己的隱藏情境啟動你的系統。
- 協調器以名為 **`/coordinator`** 的節點執行，並且在**獨立的 process** 中。評分期間**我們會在任意時間點 kill 這個 process（SIGKILL）。** 你的系統必須自行恢復。
- **檔案在 kill 之後仍然存在。** 重新啟動的協調器跑在同一台機器上，所以被 kill 的那個 process 寫下的檔案（例如在 `/tmp` 底下）都還在。每一次評分執行都從全新的 container 開始，所以不會有任何東西從上一次執行留到下一次。在你自己的機器上，之前執行留下的檔案則會一直存在。
- 地圖、機器人名稱或機器人數量**一律不得寫死**。請從 `/map_graph` 讀取。
- 所有可調參數都放在實際會被載入的 YAML 檔中。

### 4.2 任務 1：一台機器人

在單機器人的 nominal 情境（`scenarios/single.yaml`）中，只用一台機器人送達所有工作。這是串接任務：讓地圖、工作、`navigate`、`load` 與 `unload` 從頭到尾跑通。

### 4.3 任務 2：車隊

在多台機器人的 nominal 車隊情境（`scenarios/fleet.yaml`）中：

- **不能碰撞。** 碰撞的定義是兩台機器人中心距離小於 0.30 m。
- **不能死結。** 只要還有未完成的工作，車隊就不能停止前進。
- **吞吐量。** 盡可能送達越多工作越好。
- **緊急工作優先。** 機器人接新工作時，只要有尚未處理的緊急工作，就要優先於任何一般工作。已經載著包裹的機器人先把它送完。我們會量測緊急工作等待被取件的時間。
- **電池。** 任何機器人都不能沒電。充電座只有一座。

### 4.4 任務 3：出狀況時

在以下情況下，你的系統必須持續送貨：

- `/coordinator` process 在執行途中被 kill 並重新啟動，
- 某台機器人在行駛途中故障，可能就停在單線道走廊裡，
- `load` / `unload` 很慢或失敗，
- 地圖在執行途中改變（某條邊被封閉），
- 系統以不同順序啟動（例如工作看板較晚啟動）。

### 4.5 評分時的變化

我們會用你沒看過的情境執行你的作品。預期會有以下變化：地圖配置、機器人數量、工作產生頻率與組成、服務延遲與失敗率、機器人故障、協調器被 kill、地圖變更以及啟動順序。**請針對穩健性設計，而不是針對範例情境。**

## 5. 必須繳交的內容

### 5.1 `DESIGN.md`（最多 2 頁 + 圖）

1. **節點圖。** 你執行的每個節點、它位於哪個 process，以及節點之間的每個 topic、service 與 action（一張圖加一張表）。
2. **介面。** 你定義的每個介面：為什麼用 topic、service 還是 action？用哪種 QoS，為什麼？
3. **並行。** 每個節點中有哪些地方可能阻塞（等待機器人、service、lock）、會阻塞多久，以及這段期間節點如何保持回應。證明沒有任何節點會把自己卡死。
4. **地圖死結。** 你如何保證機器人永遠不會彼此循環等待？請論證，不要只是斷言。
5. **故障。** 一張表：故障 → 如何偵測 → 如何處理 → 恢復需要多久。至少涵蓋 §4.4 中的每一種情況。
6. **狀態。** 協調器保存了哪些狀態？它掛掉時會遺失什麼，又如何重建？
7. **極限。** 你的設計在哪裡會失效？在什麼負載或哪種故障下？

### 5.2 `evidence/`

1. **`rosbag/`**：一次完整 nominal 車隊執行的 rosbag2 錄製檔，其中**至少包含一次協調器被 kill**。錄製 `/fleet/events`、`/jobs`、`/jobs/done`、每個 `/robot_*/status` 以及你自己的協調用 topic。情境檔不會幫你 kill 協調器：請在執行期間自己 kill 它，例如在另一個 terminal 執行 `pkill -9 -f <你的協調器執行檔名稱>`，並記下 kill 的時間。
2. **`verify.py`**：**由你自己撰寫**的程式，讀取你的 bag，並針對以下項目**印出數值化的 pass/fail**：碰撞（次數）、有未完成工作時最長的無進展時間（死結）、每分鐘送達的工作數、觀察到的最低電量，以及每次協調器被 kill 後的恢復時間。只有圖不算佐證。它怎麼寫、pass/fail 的門檻設在哪裡，都由你決定；請說明門檻為什麼合理。**進展**指一次成功的 `load` 或 `unload`。

   **恢復時間**是協調器被 kill 後，車隊沒有可用協調器的時間：大致是從舊協調器最後一次有反應，到新協調器第一次對機器人下指令。模擬器的 topic 看不到這兩個時間點，所以你的 bag 裡需要有你自己的佐證。怎麼做由你決定。一個簡單的做法：一個 heartbeat topic（kill 會顯示成一段空白），加上協調器每下一個指令就發一則訊息。請說明你量的是什麼，以及為什麼它能公平地代表恢復時間。
3. **`plots/`**：至少要有送達工作數對時間的圖（標出協調器被 kill 的時間點），以及每台機器人電量對時間的圖。

### 5.3 `REPORT.md`（最多 1 頁）

1. 你和 agent 之間如何分工？哪些部分是你自己驗證的？
2. 列出 agent 做錯或被你否決的**三件**事，以及你是怎麼發現的。
3. 如果再多兩週，你會改什麼？

### 5.4 繳交檢查清單

- [ ] 你的 package，可用 `colcon build` 建置
- [ ] `exam_launch.py` 與 YAML 參數檔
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

所有人同時進行，在自己的電腦上使用一個全新的 workspace。共三段，全程計時，每一段在我們宣布時開始：

1. **審查（20 分鐘）。** 你會拿到一個以 agent 風格寫成的協調器。它能建置、大致能跑，但有好幾處是錯的。找出問題、解釋它們，並盡量修好。
2. **診斷（25 分鐘）。** 一個無法從頭到尾跑通的 workspace。使用 ROS 2 工具找出原因。
3. **需求變更（15 分鐘）。** 會公布一項新需求。實作並驗證它。

過程中請在 `NOTES.md` 做筆記（workspace 裡有範本）：每一段你發現了什麼、檢查了什麼、為什麼檢查，以及你怎麼驗證修正。結束時繳交 workspace、`NOTES.md`，以及你在 B 部分的 agent 對話紀錄（匯出檔、截圖或 log），放在 `transcripts/`。亂一點沒關係。如果你沒有使用 agent，請在 `NOTES.md` 中說明。

**沒有 agent 帳號？** 你不需要付費帳號。如果你沒有帳號，或只有免費方案、可能在這一小時內用完額度，請在繳交表單（§5.5）中說明：B 部分會由社團成員借你他們的 agent 帳號。不使用 agent 不會扣分。

我們會從對話紀錄和你的筆記判斷你**如何**使用 agent：你是否提供它佐證、是否檢查它的答案，以及能否察覺它出錯。C 部分會針對你在 B 部分的過程提問。

## 7. C 部分：設計答辯與面試（25 分鐘）

對談分三部分：

1. **你在 A 部分的設計：** 你的 `DESIGN.md`、`REPORT.md` 與系統的實際表現，以及一般系統設計：介面選擇、executor 與 callback group、QoS、故障處理、狀態與恢復。
2. **你在 B 部分的過程：** 根據你的筆記與對話紀錄。
3. **你的經歷：** 根據你的履歷。

預期會有「為什麼」和「如果……會怎樣」的問題。

## 8. 評分

| 面向 | 分數 |
|---|---|
| 隱藏情境結果（A） | 20 |
| 設計文件、驗證佐證與報告（A） | 15 |
| 現場除錯，含 agent 使用（B） | 30 |
| 設計答辯與面試（C） | 35 |
| **總分** | **100** |

詳細評分標準不公開。
