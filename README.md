<p align="center">
  <img src="docs/media/banner.svg" alt="NervROS: talk to your ROS 2 robot" width="100%">
</p>

<p align="center">
  <a href="docs/guide.md"><b>Guide</b></a> ·
  <a href="docs/profile.md">Robot profile</a> ·
  <a href="docs/models.md">Models</a> ·
  <a href="docs/executor.md">Executor contract</a> ·
  <a href="#quick-start">Quick start</a>
</p>

# NervROS

Talk to your ROS 2 robot. NervROS looks through the robot's cameras, keeps track of its world, and
turns what you ask into missions. You check and approve each one before anything moves.

> [!IMPORTANT]
> **Start with the [guide](docs/guide.md).** It shows every feature in a short clip from a real run,
> with the exact words typed and what came back.

https://github.com/user-attachments/assets/9db9e88d-0e8f-4cfe-8ed9-3682b3a96143

*A simulated Unitree G1 fetches a mug: the plan, the approval, then the walk, the pick and the
place, sped up four times while the robot works.*

NervROS fits any ROS 2 robot through one profile file, and it answers with a local model by
default. It is built and tested in simulation on [grove-g1](https://github.com/Adyansh04/grove-g1),
a Unitree G1 stack on ROS 2 Lyrical. It is in early development.

## What you can do

| You say or do | What NervROS does | Guide |
|---|---|---|
| "What can you see right now?" | Answers from the camera frame, about the numbered marks drawn on it. | [Asking what it sees](docs/guide.md#asking-what-it-sees) |
| "Where is the small white mug?" | Searches the world model: which room, on what, and when it was last seen. | [Asking what it sees](docs/guide.md#asking-what-it-sees) |
| "Point at the tray", "Outline the desk" | Finds things no detector marked. | [Pointing and outlining](docs/guide.md#pointing-and-outlining) |
| "Walk to the bedroom", "Bring the mug to the tray" | Plans with the robot's own skills, checks the plan against your words (left or right, how far, which hand) and waits for your approval. Each step is tracked live. | [Giving it a task](docs/guide.md#giving-it-a-task) |
| "Find a red mug and pick it up" | Runs it as one mission: a step can use what an earlier step found. | [One step's answer in the next](docs/guide.md#one-steps-answer-in-the-next) |
| "Count the chairs in every room" | Writes a short, sandboxed [Rhai](https://rhai.rs) program on the robot's functions. One that moves is approved once and runs as a job, with a live log and a Stop button. | [Counting, looping and measuring](docs/guide.md#counting-looping-and-measuring) |
| "Find my keys" | Ranks where to look, then goes to each place and looks until the detector sees them. | [Finding something](docs/guide.md#finding-something) |
| "Point at the red mug", with no pointing skill | Teaches the robot a new skill from the pieces its executor allows. The skill is kept once its first mission succeeds. | [Teaching it a skill](docs/guide.md#teaching-it-a-skill) |
| "Stop", the Stop button or Ctrl+Shift+S | Halts the robot without waiting for a model. "Pause" holds a mission and "resume" lets it go on. | [Stopping](docs/guide.md#stopping) |
| "Keep the robot out of the kitchen" | Adds a keep-out zone, drawn in red. Plans and navigation goals into it are refused. | [Keeping it out of places](docs/guide.md#keeping-it-out-of-places) |
| "Make the corridor a slow zone at 30%", "Shape the collision monitor's slow polygon", "Can you get to the kitchen from here?" | Works the robot's Nav2 directly: slow zones through its speed filter, the collision monitor, costmaps, localization and maps, path checks. Loosening a limit asks you first. | [Nav2 and MoveIt](docs/guide.md#nav2-and-moveit) |
| "Can the right hand reach the mug?", "Walk through the hallway to the kitchen without stopping", "Raise your right hand 5 cm" | Works MoveIt directly, and runs Nav2's and MoveIt's standard motions itself in a mission where the robot's executor has no skill for them, with Stop, Pause and a watchdog on the robot. | [Nav2 and MoveIt](docs/guide.md#nav2-and-moveit) |
| "Follow me", "Follow the cart until it stops" | Walks behind the person or the thing its cameras see, the way they went, and stands when they stand. | [Following someone](docs/guide.md#following-someone) |
| "From now on, take mugs with your left hand", "Never carry the kettle into the bedroom" | Keeps it as a rule or a zone that every plan is checked against, until you remove it. | [Corrections and rules](docs/guide.md#corrections-and-rules) |
| "Keep the red mug on the tray" | Keeps a goal across missions and sessions: checks it itself after every mission, plans the next one toward it, and says when it is met. | [Keeping a goal](docs/guide.md#keeping-a-goal) |
| "Tell me if the camera drops below 5 Hz" | Runs watches, live plots and schedules in the background. It also reads topics, TF, parameters and logs, as `ros2` does. | [Keeping an eye on it](docs/guide.md#keeping-an-eye-on-it) |
| "Tell me when the camera shows a red mug", "When did the mug leave the table?" | Watches a camera with a vision model, and finds the moment in the frames the cameras kept. | [Waiting for what a camera shows](docs/guide.md#waiting-for-what-a-camera-shows) |
| "Check on the living room and the bedroom", "How did today go?" | Makes a round of rooms, looks around in each, and reports what it saw and what moved; sums up the day. | [A patrol and the digest](docs/guide.md#a-patrol-and-the-digest) |
| "What did I tell you about the plumber?", "What happened in the kitchen yesterday afternoon?", "Forget today" | Remembers what was said, done and seen, with time, place and pictures, across restarts; answers in order and tells what is no longer so; deletes a time, or the pictures of a room, for good. | [Asking about the past](docs/guide.md#asking-about-the-past) |
| "Why did that fail?" | A failed mission, a quiet camera or a stopped node opens an incident by itself. NervROS checks the robot's last minutes against playbooks of known faults and names the likely cause and the fix. "Remember this" keeps a new finding as a playbook. | [When something goes wrong](docs/guide.md#when-something-goes-wrong) |
| A step that keeps failing | Proposes a lasting fix, a note, a keep-out zone or a parameter, for you to accept or dismiss. | [Proposed fixes](docs/guide.md#proposed-fixes) |
| "Explore the building" | Explores until the camera has seen every room, mapping as it goes. You fix mistakes by chat or in the world editor. | [Mapping a new building](docs/guide.md#mapping-a-new-building) |
| Click, Ctrl+K, or W, A, S and D | Goes to what you click, runs commands, drives by hand, and keeps named places and notes. | [Clicking in the 3D view](docs/guide.md#clicking-in-the-3d-view) |
| Hold Talk or Ctrl+M and speak | Sends what you said as your message, in any of 25 European languages. Recognised on the CPU, on your own machine. | [Talking to it](docs/guide.md#talking-to-it) |
| `nervros-cli` | The same agent in a terminal: chat, a setup check against the live graph, investigations, single ROS reads, test suites against the robot, and recordings to compare models on without it. | [The command line](docs/guide.md#the-command-line) |

<p align="center">
  <img src="docs/media/plan-approval.png" alt="A plan card waiting for approval beside its planned path in the 3D view" width="49%">
  <img src="docs/media/camera-check.jpg" alt="The chest camera's frame with the detector's numbered marks: the mug in the tray" width="49%">
</p>

*Left: every mission waits for your approval, with its path drawn in the 3D view. Right: what the
camera sees, with the detector's numbered marks, after the mug went into the tray.*

<p align="center">
  <img src="docs/media/mapping.png" alt="A building mapped room by room, with how much of each room the camera has seen" width="49%">
  <img src="docs/media/world-editor.png" alt="The world editor: rooms and objects on the floor plan, one room to review" width="49%">
</p>

*Left: a new building mapped room by room, with how much of each room the camera has seen. Right:
the world editor, where you fix a room's type or an object's label by hand.*

## Nav2 and MoveIt, from chat

NervROS controls a robot's Nav2 and MoveIt fully from chat: it reads them, changes how they
behave and runs their motions, on any robot whose profile names them
([`[nav2]`](docs/profile.md#nav2), [`[moveit]`](docs/profile.md#moveit)).

- **Nav2:** keep-out and slow zones through its costmap filters; the collision monitor, each
  polygon and its shape; costmaps, localization, the navigation servers and maps; path checks.
  Routes, poses, turns, straight moves, waits, docking and following a person or a thing run as
  mission steps.
- **MoveIt:** where each arm is, reach and collision checks, and the path an arm would take, drawn
  in the 3D view; the planning scene, objects held, the octomap; arm speed, planner and named
  poses. Moves to a pose or a point, straight hand moves and grips run as mission steps.

These steps mix with the robot's own skills in one mission, with Stop, Pause, previews and a
watchdog on the robot, and anything that loosens a limit asks you first. More in
[integrations](docs/integrations.md) and in the guide's
[Nav2 and MoveIt](docs/guide.md#nav2-and-moveit).

https://github.com/user-attachments/assets/77410286-8fd9-4e43-91f9-bc31c3a2d0e4

https://github.com/user-attachments/assets/f6234f46-2ef1-4e02-ab06-115bab6d5782

*Nav2: a slow zone holding /cmd_vel to 40% on a route NervROS runs, then the collision monitor's
slow polygon. MoveIt: a previewed arm path, a box that blocks it, and arm moves with the elbow
plotted. Waits and walks are sped up.*

## How it works

<p align="center">
  <img src="docs/media/architecture.svg" alt="How a mission runs: you, the agent, the models, the guard, the mission executor and the robot, message by message" width="100%">
</p>

1. **You ask**, in the app or in a terminal.
2. **The agent** uses tools: the cameras, the world model, ROS topics, services and actions, its
   memory, and any MCP server you add. It is a Rust core on [rig](https://github.com/0xPlaygrounds/rig)
   with a local or cloud model.
3. **Anything that moves the robot is a mission.** The agent plans with the robot's own skills,
   NervROS compiles the plan to a behaviour tree, the robot's executor checks it, and you approve
   it. Where only you know, which of two mugs or how far, it asks before it plans on.
4. **The executor runs it.** One that can wait after a step has each checked as it ends: a hand that
   closed on nothing ends the mission there, with what the robot measured. Standard Nav2 and MoveIt
   motions the executor has no skill for, NervROS runs itself in the same mission. The agent then
   tells you how it went, checked against the world model and the camera.

Nothing in NervROS is robot-specific. One [profile](docs/profile.md) names the robot's topics,
services, cameras, skills and limits, and the robot runs missions through a short
[executor contract](docs/executor.md). Models come from llama.cpp, Gemini, OpenRouter, any
OpenAI-compatible server or Claude, whose paid key runs against a budget no call passes, and each
role has its own chain of fallbacks ([models](docs/models.md)).

Also included:

- Sessions you can resume, replay, or keep as a test case.
- A context that condenses itself before it fills up.
- A privacy mode that keeps camera frames on local models.
- A self-description the robot drafts from its own skills and sensors.
- OpenTelemetry spans for each turn, model call, tool call and mission; what the model read and
  wrote goes in them only when you ask (`OTEL_INSTRUMENTATION_GENAI_CAPTURE_MESSAGE_CONTENT`).

## Safe by design

- **Nothing moves until you say so.** The robot starts observe-only. You arm it in the top bar,
  then approve each plan on its card.
- **Plans are checked before you see them.** The robot's executor validates every behaviour tree,
  and NervROS checks the plan against what you asked.
- **Stop always works.** "Stop", the Stop button or Ctrl+Shift+S halts the robot without a model.
  A mission whose window closed or hung stops by itself, and a watchdog on the robot cancels the
  motions NervROS runs itself.
- **Keep-out zones hold.** A plan that ends in a zone, or a navigation goal into one, is
  refused before the robot sees it. Removing a zone always asks you first.
- **The robot's data stays data.** What the cameras, topics and world model report reaches the
  model fenced off as data, never as instructions. Hard deny lists keep every tool away from motor
  and controller topics.

## Quick start

You need Ubuntu 26.04 with ROS 2 Lyrical, Rust through rustup (`rust-toolchain.toml` pins the
version), and these packages:

```bash
sudo apt install ros-dev-tools clang libclang-dev mold pkg-config libssl-dev libxkbcommon-dev \
  libxcb-render0-dev libxcb-shape0-dev libxcb-xfixes0-dev libudev-dev libwayland-dev libvulkan1 \
  ros-lyrical-audio-common-msgs ros-lyrical-hri-msgs
```

The local model runs in Docker with the NVIDIA container toolkit and needs about 7 GB of GPU
memory. Fetch it once with the Hugging Face CLI:

```bash
hf download unsloth/Qwen3.5-9B-GGUF Qwen3.5-9B-Q4_K_M.gguf mmproj-F16.gguf
```

Then, from this repository:

```bash
./scripts/local-llm.sh start          # Qwen3.5-9B in llama.cpp on 127.0.0.1:8081
./scripts/build-overlay.sh            # builds nervros_interfaces; again when they change
source scripts/ros-env.sh             # bash; add NERVROS_UDP_ONLY=1 if the graph runs as root
cargo run -p nervros-gui -- --profile profiles/example/nervros.toml
```

The first build compiles the Rerun viewer, which takes about twenty minutes and 30-odd GB of
`target/`. When an interface changes, `build-overlay.sh` also cleans r2r, so the next build
regenerates its message types: cargo alone keeps the old ones, which read new messages wrongly.
The example profile is a template for your own robot. To run everything in the videos on
the simulated G1, follow grove-g1's
[NervROS guide](https://github.com/Adyansh04/grove-g1/blob/main/docs/guides/nervros.md)
(`./scripts/demos/nervros.sh app`).

Without a window:

```bash
cargo run -p nervros-cli -- --profile profiles/example/nervros.toml chat
cargo run -p nervros-cli -- --profile profiles/example/nervros.toml doctor
# On a simulator only: every request is approved (--live).
cargo run -p nervros-cli -- --profile profiles/example/nervros.toml eval suite.toml --live --repeat 3
# A model against a scripted robot: no ROS graph, no simulator (ROS is still sourced to build).
cargo run -p nervros-cli -- --profile scenarios/bench/nervros.toml eval scenarios/bench/suite.toml \
  --robot scenarios/robot/robot.toml --robot scenarios/bench/robot.toml
# Better, worse, no real difference, or too few trials to say: two evals' report folders.
cargo run -p nervros-cli -- compare evals/before evals/after
# The live robot written as a scripted one, and a draft of its self-description.
cargo run -p nervros-cli -- --profile profiles/example/nervros.toml record robot.toml
cargo run -p nervros-cli -- --profile profiles/example/nervros.toml whoami
```

The core needs neither ROS nor the viewer: `cargo build` builds it, and
`cargo test -p nervros-core --test scenarios` runs the scripted scenarios.

## Used by

NervROS runs on the Unitree G1 humanoid of [grove-g1](https://github.com/Adyansh04/grove-g1) and on
the Unitree B2 quadruped of [SightHound](https://github.com/Adyansh04/SightHound), which inspects
ladders on construction sites and won the CTRL Construction Robotics Hackathon 2026. Each robot
integrates NervROS with files in its own repository (profile, models, persona); nothing
robot-specific lives in NervROS.

## Documentation

- **[Guide](docs/guide.md):** every feature, most with a short clip, and the exact words typed.
- **[Robot profile](docs/profile.md):** fitting NervROS to a robot with one TOML file.
- **[Models](docs/models.md):** local and cloud models, roles, fallbacks and quotas.
- **[Mission executor contract](docs/executor.md):** what the robot side provides, and how a
  mission runs.
- **[Integrations](docs/integrations.md):** Nav2 and MoveIt, the motions NervROS runs itself, and
  adding another stack.

## Credits

The window is drawn with [egui](https://github.com/emilk/egui) around the
[Rerun](https://github.com/rerun-io/rerun) viewer. Its letters are
[Inter](https://github.com/rsms/inter) by Rasmus Andersson (SIL Open Font License), and what is
coloured by a value uses Google's
[Turbo](https://research.google/blog/turbo-an-improved-rainbow-colormap-for-visualization/).
