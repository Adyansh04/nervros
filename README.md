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

https://github.com/user-attachments/assets/fe4872c0-13f7-4e54-b7cd-ce4491fd95c1

*"Pick up the orange toy robot from the east end of the office desk with your right hand and put it
on the dining table." A simulated Unitree G1 does it, and each step is checked as it ends. Walks are
sped up.*

NervROS fits any ROS 2 robot through one profile file, and it answers with a local model by
default. It is built and tested in simulation on [grove-g1](https://github.com/Adyansh04/grove-g1),
a Unitree G1 stack on ROS 2 Lyrical. It is in early development.

[See it work](#see-it-work) · [What you can say](#what-you-can-say) ·
[How it works](#how-it-works) · [Safe by design](#safe-by-design) · [Quick start](#quick-start) ·
[Documentation](#documentation)

## See it work

Each clip is a real run in the app, with the exact words typed. The [guide](docs/guide.md) shows
every feature this way.

### It asks what only you know

"Walk forward" does not say how far, and there are several mugs. NervROS asks, with choices to
press, and plans with your answer.

https://github.com/user-attachments/assets/02b5ec68-90cb-451c-bf4f-11f0bcda2377

*"Walk forward." "Pick up the mug."*

### It follows you

The robot walks behind the person or the thing its cameras see, the way they went, and stands when
they stand. It stays out of the rooms you closed.

https://github.com/user-attachments/assets/da516a05-9c61-43f1-afcf-b785c3a6b6ee

*"Stay out of the storage room." "Follow me." Then a pause, and "Stop following me."*

### It notices what moved

Ask it to go round, and it reports [what changed](docs/guide.md#what-moved-while-you-were-away)
since you last looked, with pictures from before and after, and what it could not check.

https://github.com/user-attachments/assets/aa252b30-d3e7-41fe-b88f-e01279b78b00

*"Somebody was here overnight. Go round and see whether anything was moved."*

### It remembers

What you said, what it did and what its cameras saw stay across restarts, with the time and the
place. That includes things no detector was ever asked to look for.

https://github.com/user-attachments/assets/7a377b1e-5202-4ccf-9ee5-4fb060e8d6b5

*"Have you ever seen a checkered tablecloth?" "Go there and see whether it still is."*

### It keeps to your rules

Say "always", "never" or "from now on", and it becomes a rule or a zone that every later plan is
checked against.

https://github.com/user-attachments/assets/107d2af8-9d4e-41ae-8a02-1cf863a68063

*"From now on, always pick up mugs with your left hand." "Never carry the red mug into the
bedroom."*

### One window for the whole robot

The chat, the map and the cameras stand side by side, and every tab says what it knows in boxes that
unfold. A ghost of the robot walks a plan on the map before you approve it.

https://github.com/user-attachments/assets/0f1c04b8-31d5-472a-ac85-c43f9fb30975

Any ROS topic is one press from the map: NervROS draws about sixty message types as RViz would, and
a type of your own project by the poses and points in it. Name a thing with `@`, click it, or draw
around it on a camera's picture. [The window](docs/guide.md#the-window) has the rest: looking back,
all cameras at once, arrangements on the F keys, and a presenter mode for an audience.

https://github.com/user-attachments/assets/69c56d0c-9c0d-459a-8a64-cac356f36ee5

### Nav2 and MoveIt, from chat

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

https://github.com/user-attachments/assets/5252e7a8-56b8-4533-b786-3f035b28e505

https://github.com/user-attachments/assets/bec29313-47a9-4f2c-8f2d-c1cdf77c1814

*Nav2: a slow zone holding /cmd_vel to 40% on a route NervROS runs, then the collision monitor's
slow polygon. MoveIt: a previewed arm path, a box that blocks it, and arm moves with the elbow
plotted. Waits and walks are sped up.*

## What you can say

| You say or do | What NervROS does |
|---|---|
| **Ask** | |
| "What can you see right now?" | [Answers from the camera frame](docs/guide.md#asking-what-it-sees), about the numbered marks drawn on it. |
| "Where is the small white mug?" | [Searches the world model](docs/guide.md#asking-what-it-sees): which room, on what, and when it was last seen. |
| "Point to the tray in the picture", "Outline the desk" | [Finds things no detector marked.](docs/guide.md#pointing-and-outlining) |
| `@` and a name, or a line drawn around something | [Settles which one you mean](docs/guide.md#pointing-at-something), on the map or in a camera's picture. |
| "What happened in the kitchen yesterday afternoon?" | [Tells it in order](docs/guide.md#asking-about-the-past), with time, place and pictures, and says what is no longer so. |
| **Give it a task** | |
| "Bring the mug to the tray" | [Plans with the robot's own skills](docs/guide.md#giving-it-a-task), checks the plan against your words (left or right, how far, which hand) and waits for your approval. |
| "Yes, but with the left hand" | [Changes the plan](docs/guide.md#when-it-asks-you) and shows you the new one. |
| "Find a red mug and pick it up" | Runs it as one mission: [a step uses what an earlier one found](docs/guide.md#one-steps-answer-in-the-next). |
| "Find my keys" | [Ranks where to look](docs/guide.md#finding-something), then goes to each place until the detector sees them. |
| "Follow the cart until it stops" | [Walks behind it](docs/guide.md#following-someone) and stands when it stands. |
| "Count the chairs in every room" | [Writes a short, sandboxed program](docs/guide.md#counting-looping-and-measuring) in [Rhai](https://rhai.rs) on the robot's functions. One that moves is approved once and runs as a job. |
| "Point at the red mug", with no pointing skill | [Teaches the robot the skill](docs/guide.md#teaching-it-a-skill) from the pieces its executor allows, and keeps it once its first mission succeeds. |
| "Stop", "Pause", "Resume" | [Halts](docs/guide.md#stopping) or [holds](docs/guide.md#pausing) the robot without waiting for a model. |
| **Set limits** | |
| "Keep the robot out of the kitchen" | [Adds a keep-out zone](docs/guide.md#keeping-it-out-of-places), drawn in red. Plans and navigation goals into it are refused. |
| "Go at half speed in every hallway, always" | [Lays a slow zone](docs/guide.md#keeping-it-out-of-places) on every hallway, also on those found later. |
| "Never pick anything up between 22:00 and 7:00" | [Keeps a rule](docs/guide.md#corrections-and-rules) that every plan is checked against, until you remove it. |
| "Forget what you saw in the office yesterday" | [Deletes a time, or the pictures of a room](docs/guide.md#forgetting), for good. |
| **Leave it to watch** | |
| "Tell me when the camera shows a red mug" | [Watches a camera](docs/guide.md#waiting-for-what-a-camera-shows) with a vision model, and finds the moment in the frames the cameras kept. |
| "Tell me if the camera drops below 5 Hz" | [Runs watches, live plots and schedules](docs/guide.md#keeping-an-eye-on-it) in the background. |
| "Keep the red mug on the tray" | [Keeps a goal](docs/guide.md#keeping-a-goal) across missions and sessions, and plans the next one toward it. |
| "Check on the living room and the bedroom" | [Makes a round of rooms](docs/guide.md#a-patrol-and-the-digest) and reports what it saw and what moved. |
| "Why did that fail?" | [Checks the robot's last minutes](docs/guide.md#when-something-goes-wrong) against playbooks of known faults, and names the likely cause and the fix. |
| **By hand** | |
| "Explore the building" | [Maps it](docs/guide.md#mapping-a-new-building) until the camera has seen every room. You fix mistakes by chat or in the world editor. |
| Click, Ctrl+K, or W, A, S and D | [Goes to what you click](docs/guide.md#clicking-in-the-3d-view), runs commands, or drives by hand. |
| Press a topic in the list | [Draws it on the map](docs/guide.md#any-topic) as RViz would. |
| Drag the time bar | [Shows that moment](docs/guide.md#looking-back): the map, the cameras, the plots and the chat. |
| Hold Talk or Ctrl+M and speak | [Sends what you said](docs/guide.md#talking-to-it), in any of 25 European languages, recognised on your own machine. |
| `nervros-cli` | [The same agent in a terminal](docs/guide.md#the-command-line): chat, a setup check, investigations, and test suites against the robot. |

<p align="center">
  <img src="docs/media/plan-approval.png" alt="A plan card waiting for approval beside its planned path in the 3D view" width="49%">
  <img src="docs/media/mapping.png" alt="A building mapped room by room, with how much of each room the camera has seen" width="49%">
</p>

*Left: every mission waits for your approval, with its path drawn in the 3D view. Right: a new
building mapped room by room, with how much of each room the camera has seen.*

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
