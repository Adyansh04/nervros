# Using NervROS

This guide covers every way to use NervROS. Most sections open with a short clip from a real run
and show the exact words typed.

The clips show a simulated Unitree G1 in a six-room apartment
([grove-g1](https://github.com/Adyansh04/grove-g1)). The local Qwen3.5-9B model answers unless a
section says otherwise. Missions play two to four times faster, a model working on a reply plays
about three times faster, and the mapping run keeps only its start and end. Each reply then holds
at normal speed, and so does every click.

Setup is in the [README](../README.md). Every setting is in the [profile](profile.md),
[models](models.md) and [executor](executor.md) pages.

- **Start:** [The window](#the-window)
- **Ask:** [Asking what it sees](#asking-what-it-sees) ·
  [Pointing and outlining](#pointing-and-outlining)
- **[Give it a task](#giving-it-a-task):** [Walking somewhere](#walking-somewhere) ·
  [Following someone](#following-someone) · [The plan check](#a-short-one-and-the-plan-check) ·
  [Fetching something](#fetching-something) · [Fetching something new](#fetching-something-new) ·
  [When it asks you](#when-it-asks-you) · [Checked as it goes](#checked-as-it-goes) ·
  [Stopping](#stopping) · [Pausing](#pausing) ·
  [One step's answer in the next](#one-steps-answer-in-the-next) ·
  [Doing it again](#doing-it-again)
- **Programs and skills:** [Counting, looping and measuring](#counting-looping-and-measuring) ·
  [Finding something](#finding-something) · [Teaching it a skill](#teaching-it-a-skill)
- **By hand:** [Clicking in the 3D view](#clicking-in-the-3d-view) ·
  [Commands without the model](#commands-without-the-model) · [Driving by hand](#driving-by-hand) ·
  [Talking to it](#talking-to-it)
- **Watching and fixing:** [Keeping an eye on it](#keeping-an-eye-on-it) ·
  [Waiting for what a camera shows](#waiting-for-what-a-camera-shows) ·
  [A patrol and the digest](#a-patrol-and-the-digest) · [Proposed fixes](#proposed-fixes) ·
  [Debugging the ROS side](#debugging-the-ros-side) ·
  [When something goes wrong](#when-something-goes-wrong) ·
  [Runs the robot cut short](#runs-the-robot-cut-short)
- **Memory and limits:** [Remembering](#remembering) ·
  [Corrections and rules](#corrections-and-rules) ·
  [Asking about the past](#asking-about-the-past) · [Forgetting](#forgetting) ·
  [Keeping a goal](#keeping-a-goal) ·
  [Keeping it out of places](#keeping-it-out-of-places) · [Nav2 and MoveIt](#nav2-and-moveit) ·
  [The robot's self-description](#the-robots-self-description)
- **Maps:** [Mapping a new building](#mapping-a-new-building) ·
  [Finishing the map](#finishing-the-map)
- **Reference:** [Sessions and models](#sessions-and-models) ·
  [The command line](#the-command-line) · [Evals](#evals) · [Keys](#keys)

## The window

```bash
source scripts/ros-env.sh
cargo run -p nervros-gui -- --profile profiles/example/nervros.toml
```

- **Top bar:** the robot, what it does now with its steps as one bar, and the state of ROS, the
  mission executor, the model and what it cost. On the right: the arming switch (until you arm it,
  the agent can look and answer but not act), **View**, **Pause** or **Resume** while a mission runs
  (if the executor can pause one), and **Stop mission**, which is always there.
- **Chat, left:** Enter sends, Shift+Enter adds a line, Esc stops the reply. Over the message field
  are things to ask and the plans you kept as buttons. A plan waits for you in the chat with its
  steps, each in a box that unfolds.
- **Views, middle:** the 3D world (map, rooms, objects, the robot, where it walked and is about to
  walk) and the cameras with the detector's marks.
- **Strip, under the views:** the mission's steps in time, the agent's log, how the map grows, plots,
  every topic of the robot, and the pictures it looked at. The time bar above it marks what
  happened.
- **Right side:** Mission, Tree, Approvals, World, Robot, Layers, Library, Events, Agent and Doctor
  (Ctrl+1 to Ctrl+0), and Find for everything else. A dot marks a tab that wants a look. Doctor also
  drafts the robot's self-description.
- **Line at the bottom:** whether the agent is working, how full the model's context is, how much of
  it came from the model server's cache, and the frame meter when it is on.

### What it does before you ask

- **A ghost of the robot** walks a plan on the map, and moves its arms to the poses the plan names,
  while the plan waits for your word.
- **Beside the robot** the map says how fast it goes, its charge, what it holds and the values you
  asked to be plotted.
- **It calls you** with a sound when it waits for you or something failed, and with a desktop notice
  while the window is not in front.

### Pointing at something

Type `@` and a few letters to name a thing, a room or a place: it lights up on the map. Or click it
on the map and write "this one" or "here"; the message then says what you picked. The target button
beside the message field holds a camera's picture still: draw around something, press **This one**,
and the picture goes with your message.

### Looking back

Press or drag the time bar: the views, the plots and the chat show that moment, and **Back to live**
returns. In the strip's **Pictures**, two pictures from the same spot can be laid over each other
with a seam to drag, to see what changed.

### Any topic

The strip's **Topics** lists every topic with its type, how often it comes and how much. A press on
one draws it in the world as RViz would; the Layers tab switches it off again and says why one is
not on the map. [`[[viz.layer]]`](profile.md#viz) lists the types, and how a type of your own is
drawn without code.

### Arranging it

**View** has it all: follow the robot, every camera large (or double-click a camera), the strip and
the right side, a second window with the plan or a camera for another screen, the size from 80 to
160 %, high contrast, presenter mode (larger, without ids, costs and logs) and the frame meter.
F1 to F4 bring back four arrangements of the window, and Shift with one of them keeps the present
one there. Hold `?` and every button shows its key.

With NervROS open for several robots, each window shows all of them in a strip: what each does and
which waits for you. A press brings that robot's window to the front.

## Asking what it sees

https://github.com/user-attachments/assets/c1f1afef-fc39-4e29-baad-b917b9fdd13a

> **You:** What can you see right now?
>
> **NervROS:** Right now, I see a kitchen corner with a counter (mark 1), stove (mark 2), and
> dustbin (mark 3) against the far wall.

`look` takes the newest camera frame and draws each detection as a numbered mark, so you and the
model can both refer to things by number. Under the image, **Show in 3D** pauses the viewer at the
moment the snapshot was taken, and **Ask about it** starts a message about it.

> **You:** Where is the small white mug?
>
> **NervROS:** I found several mugs in the world model. The small white mug you're asking about
> appears to be O27 - a ceramic mug with a grey exterior and white interior, located in the living
> room (R1) on support O24 at position (-1.86, -3.79). …

`find_objects` searches the world model, which remembers everything the cameras have seen, room
by room.

> **You:** Which rooms do you know, and how much of each have you seen?

`list_places` answers with each room's type, how much of its floor and walls the camera has seen,
and how many objects it holds. Then it lists the named places.

### Pointing and outlining

https://github.com/user-attachments/assets/1d49a274-87c4-4de4-b3eb-70c54df0438a

> **You:** Point at the tray.
>
> **NervROS:** I've pointed at the tray. You can see it as mark 3 in the chest camera's view -
> it's the wooden tray on the office desk.
>
> **You:** Outline the desk.
>
> **NervROS:** I've outlined the desk in the chest camera's view. You can see it as mark 1,
> covering about 19% of the frame - it's the wooden desk where the tray sits.

`point` asks a vision model, so it finds things the detector never marked, and it draws a ring
where it points. `segment` outlines what you name, using a vision model or the robot's own
segmentation service.

## Giving it a task

Anything that moves the robot is a mission. The agent writes a plan from the robot's own skills,
and NervROS compiles it to a behaviour tree. The executor checks the tree, and only then does the
plan reach you, as a card to approve.

### Walking somewhere

https://github.com/user-attachments/assets/347f06fd-e0aa-43d5-bb05-21114d744742

> **You:** Walk to the bedroom, room R3.

The plan card lists each step with its track record on this robot ("13 of 15 · 24 s"), and the
viewer draws the planned path. While the mission runs, each step on the card shows its live state,
the Tree tab draws the behaviour tree step by step with the nodes running inside each, and the
timeline strip shows the steps over time. When it ends, the agent gets a report with its goal checks:

```text
report> Mission 01a165ec (Walk to the bedroom, room R3) ended: success after 22 s.
        Goal checks: at(R3) holds (the robot is in R3).
```

### Following someone

> **You:** Follow me.
>
> **You:** Follow the cart two metres behind it until it stops.

The robot walks after the person or the thing its cameras see, at the distance you say (1.5 m unless
the profile says otherwise), and stands when it stands. It goes the way the target went, so it takes
corners as you do, keeps to the slow zones and waits outside a keep-out zone you walk into. It ends
when you say stop, when the time is over (ten minutes unless you give one), or, with "until it
stops", once the target has walked and then stood still for ten seconds. If it loses you, it goes to
where it last saw you and looks round; after a minute without you it gives up and says where that
was.

"Follow me" follows a person: with several in view it takes the nearest and keeps to that one by its
place and its colours. Stay in view of the cameras while it starts.

### A short one, and the plan check

https://github.com/user-attachments/assets/c4b51018-663f-4dbb-8f6a-ebbc0410c6e0

> **You:** Turn left 90 degrees.

NervROS checks every plan against your words: left or right, forward or back, how far, how much,
which hand. In the clip the model's first plan was `TurnInPlace(degrees=-90)`, a right turn, and
the check sent it back before it reached the card:

```text
run_mission failed s1: the operator said turn left, but degrees=-90 turns the other way
(positive degrees turn left). The plan may not do what the operator asked: fix it, or if it is
right, send it again unchanged and the operator sees these concerns when approving
```

If the model sends the same plan again, the concern stays on the card with a one-click fix.
**Edit** changes, drops or moves a step before you approve.

https://github.com/user-attachments/assets/85774bca-b1a2-4f62-b0fc-e8783486f8da

> **You:** Look for the wooden tray from here with FindInView, without walking.

A plan with a step that has worked at most half the time on this robot, over two runs or more, also
goes to the scene check: a vision model shown what each camera sees now. It can only add doubts.
Here `FindInView` for the tray had worked once in five, and the doubt "the tray is not in any
frame" shows under the step and in the approval, before anything moves. Gemini 3.5
Flash-Lite answered in this clip, and Gemini Robotics-ER 2 made the scene check.

On a robot whose arms MoveIt models, the card also says whether the hand will get to the thing from
where the robot will stand. A mug in the middle of a deep table is told before anything moves: "the
right hand does not get to mug O12 from where s1 ends: it stands 0.35 m in from the edge of the
dining table on that side".

### Fetching something

https://github.com/user-attachments/assets/9db9e88d-0e8f-4cfe-8ed9-3682b3a96143

> **You:** Bring the small white mug from the dining table to the tray on the office desk.

The plan check sent the first plans back until they named the objects as the arm's detector does
(`mug_4`, `tray_1`) and made the look optional. The plan has five steps, and the card and the Tree
tab track each one live while the arms work. The clip plays four times faster while the mission
runs.

```text
plan: GoToPlace(place=dining_table_side) -> FindInView(phrase=mug)
      -> PickObject(object_id=mug_4, arm=left) -> GoToPlace(place=office_desk_tray)
      -> PlaceInto(container_id=tray_1, arm=left)
```

Under three minutes later the report comes back with its checks. Only the arm's detector knows
these two objects, so the world model could not judge "inside", and the camera checked instead:
the detector marks a mug inside the tray's box.

```text
report> Mission 01a16600 (Bring the small white mug from the dining table to the tray on the
        office desk) ended: success after 174 s. Camera check: inside(mug_4, tray_1): the
        camera agrees: the detector marks a mug (mark 1) in or on the tray (mark 5).
```

> **NervROS:** Great news! The mission was successful - the robot has brought the small white mug
> from the dining table to the tray on the office desk. The camera confirms that the mug is now in
> or on the tray. …

The Tree tab draws the behaviour tree as it runs: each step a card on a spine with its wrappers
(time limit, retries, optional), its live state and the nodes inside it with their times. The
Library tab lists the missions before it and each step's track record.

A failed mission comes back with the step that failed, why it failed, and what the world model saw
of the object involved. The agent then proposes a changed plan for you to approve. You can keep
talking while a mission runs.

### Fetching something new

https://github.com/user-attachments/assets/3176b4dd-79dc-41d9-a13b-8f13cce7205a

> **You:** Find the orange toy robot: look on the nightstands first, then on the office desk, and
> when you find it, pick it up with your right hand and put it on the dining table.

The toy robot is in no map. The agent writes a program that looks in the order you gave and stops
at the first sighting:

```rhai
let found = ();
for p in ["nightstand_west", "nightstand_east", "office_desk_east", "office_desk_tray"] {
    if found == () {
        walk(p);
        let id = find("orange toy robot");
        if id != () { found = #{place: p, id: id}; }
    }
}
found
```

It found the toy at the office desk's east end and ran a mission: the pick with the right hand,
where SAM 3.1 outlines the toy and GraspGen proposes the grasp, the walk to the dining table, and
`PlaceOn`, which closes on the table's edge and sets the toy down where the hand reaches. The camera
check saw it on the table, 7 min in all. Naming colour and kind ("orange toy robot") keeps the
detector off the other toys on the nightstands.

### When it asks you

Some things only you know. NervROS asks before it plans around a guess:

> **You:** Walk forward.
>
> **How far?** 0.5 m · 1 m · 2 m
>
> **You:** 1 m

- It asks when several things on the map fit your words, with a picture and the place of each; when
  a plan needs an amount nobody gave; and when a request has failed as often as it may. The agent
  can ask too.
- Press an answer, or type one. In the terminal a number picks the choice, and of several things on
  the map "the one in the kitchen" picks the only one there. Any other words go to the agent as you
  typed them.
- Say "a little", "until you see it", or "any mug", and it does not ask.
- Without an answer nothing runs.

A card that waits for your approval takes words as well. Type "yes, but with the left hand" and
nothing runs: the agent changes the plan and shows you the new one. A plain "yes" or "no" approves
or denies the newest card.

### Checked as it goes

Where the robot's executor can wait (`[mission] checkpoint`), a mission stops for a moment after
each step while NervROS looks whether the step did its work: is the robot where it was to go, does
the hand hold the mug, is the mug on the tray. The card says "checked" beside the step. If the work
was not done, the mission ends there instead of carrying an empty hand to the next room:

```text
Failed at s2 PickObject(object_id=mug_4, arm=right): it reported success, but the right hand holds
nothing.
```

What nobody could check reads "could not be checked" on the card and in the agent's answer.

### Stopping

https://github.com/user-attachments/assets/a5b97882-0def-494f-917c-8106eb45d82c

> **You:** Walk to the office, room R4.
>
> **You:** Stop.

A plain "stop" (or "halt", "freeze", "stop!") never waits for a model, also when a question or a
card waits for your words. It stops the reply and the robot at once, through the executor's
`StopAll`. In the clip the walk had run for nine seconds:

```text
[halted: the operator stopped the reply and asked the robot to stop]
[the robot stopped: holding posture; hands empty]
report> Mission 01a16604 (Walk to the office, room R4) ended: canceled after 10 s.
        It was stopped during s1 GoToPlace(place=R4) (stopped: operator).
```

- Esc stops only the reply. **Stop mission** or Ctrl+Shift+S stops the robot.
- A stop never opens a hand: a robot holding a mug keeps it.
- While a mission runs, the window sends the executor a heartbeat, so a mission whose window closed
  or hung stops by itself.

### Pausing

https://github.com/user-attachments/assets/e031c8b7-4071-4cc1-ad3d-c61edbb67d27

> **You:** Walk to the living room, room R1.
>
> **You:** Pause.
>
> **You:** Resume.

While a mission runs, a plain "pause" (or "wait", "hold on") pauses it without asking a model.
The robot stops where it is, the arms hold and the hands keep their grip; a pick or a place in
progress finishes first. "Resume" (or "continue", "carry on", "go on") lets it go on. The way to
a place starts again, and a straight move or a turn does only what was left of it.

The window's **Pause** button and the plan card's do the same, as in the clip: the card reads
"Paused · started 12 s ago" and the top bar says **Paused**.

<details>
<summary>The rules</summary>

- Time spent paused does not count toward a step's time.
- The executor ends a mission that stays paused too long (ten minutes on grove-g1).
- The words work only while a mission runs and the profile names the executor's pause service
  (`pause` under [`[mission]`](profile.md#mission)). Otherwise they go to the model like any
  other message, except a plain "pause" or "resume": the executor answers those itself, and says
  so when nothing is running.

</details>

### One step's answer in the next

https://github.com/user-attachments/assets/b34c20fb-27b6-4e0f-be4e-a7ced5621dcb

> **You:** Walk to the kitchen counter, look for a small box there, and pick up the one you find
> with your left hand.

One mission walks, looks and picks. The box is in no map: SAM 3.1 outlines it from the phrase, and
the pick takes the name the look hands on. The plan check noted that a look finding nothing would
end the mission, which is what was asked, and the plan ran: the walk to the kitchen counter, the
look, and a top-down pick with the left hand, 117 s in all. Claude Haiku 5.5 answered in this clip.

Some skills hand on what they find:

- `FindInView` hands on `object_id`, the name the detector reports an object under.
- A walk to a description that several objects fit (`GoToPlace(place="red mug")`) hands on
  `target_id`, the id of the nearest one. It is allowed only when a later step uses it.

The model gives the step an id and uses its answer in a later step:

```json
{"steps": [
  {"id": "look", "skill": "FindInView", "args": {"phrase": "mug"}},
  {"skill": "PickObject", "args": {"object_id": "{look.object_id}", "arm": "right"}}]}
```

The plan card shows the id before its step: `look: FindInView(phrase=mug)`. When the mission ends,
the agent is told what every step found, whether a later one used it or not.

<details>
<summary>What the plan check requires</summary>

The id is a letter, then letters, digits or `_`, at most 24 characters. It must belong to an
earlier step that is not optional, the answer must be one that step gives, and it must be of a
kind the argument takes.

</details>

### Doing it again

- "Save that as the evening check" keeps a plan that worked, and "Run the evening check" runs it
  again. The Library tab lists saved plans.
- A schedule runs a plan on a clock or when something happens, approved once for every run (see
  [Keeping an eye on it](#keeping-an-eye-on-it)). Stopping the robot cancels every schedule.
- Requests that no skill can do are logged as skill gaps, for whoever writes the next skill.

### Counting, looping and measuring

https://github.com/user-attachments/assets/5a4f3361-bdf6-4973-9475-4ec477f817d5

> **You:** Count the chairs in every room.
>
> **NervROS:** Here is the chair count for each room:
> - Living room: 5
> - Office: 1
> - Study: 1
> - Bedroom, hallway, and storage room: 0

For anything that takes a loop, a count or a measurement, the agent writes a short program in
[Rhai](https://rhai.rs) and runs it as a job. Rhai is a small scripting language with no files,
network or `eval`. Counting what the world model knows needs no walking, so this one ran at once:

```rhai
let n = #{}; for r in rooms() { n[r.type] = objects("chair", r.id).len(); } n
```

> **You:** Run a program that goes to each named place in the bedroom and tells me at which of
> them the camera sees a toy.

```rhai
let out = [];
for p in places() {
    if p.room == "R3" {
        let ok = walk(p.name);
        let f = find("toy");
        out.push(#{place: p.name, reached: ok, toy: f});
    }
}
out
```

`places()` names each place's room, so "each named place in the bedroom" needs no list of names.
The program walked to both nightstands and saw a toy at each.

A program that moves is approved once, with what it may run and for how long: "it may move the
base (GoToPlace) and look (FindInView), for at most 15 min". It then runs on its own. The chat
shows a card with its latest lines and a **Stop** button, the Tree tab shows each mission it sends,
and its result comes back as a report the agent answers.

In the clip the look in the office saw no mug, so the program walked on to the dining table, saw
one there and ended on `found: true, place: "dining_table"`. A mission would have ended at the empty look. Gemini 3.5 Flash-Lite
answered in this clip.

The program's functions are the robot's: `objects(words, room)`, `rooms()`, `places()`, `pose()`,
`walk(place)`, `find(words)`, any skill by its name
(`PickObject(#{object_id: id, arm: "right"})`) or `run("Skill", #{...})`, `read(topic)`,
`rate(topic, seconds)`, `tf(parent, child)`, `wait(seconds)` and `say(text)`.

"Keep that program as count chairs" keeps it by name. The Library tab lists kept programs to run
again, and each run is approved again.

<details>
<summary>How a running program is held to the rules</summary>

- Every mission a program sends is checked like any plan, and keep-out zones and the profile's
  rules hold. A rule that would ask refuses instead, since a job cannot stop to ask, and a skill
  the approval did not name is refused.
- A program waits for a mission that is already running. It stops at its time limit, after a few
  seconds of computing between two robot calls, and when the robot is stopped.
- Its **Stop** button and its time limit cancel the mission it runs, and nothing else the robot
  does.
- A program that ends on `()` reports that it found nothing, with the last thing it said.

</details>

### Finding something

https://github.com/user-attachments/assets/e713cf11-8a43-46bc-83fd-697840a3555f

> **You:** Where could the toy elephant be? Don't move.
>
> **NervROS:** I can't tell from the world model: it has no toy elephant, and the camera has
> already seen about 99% of the mapped area. If you want me to look, the best candidates are the
> living room places start, dining_table_side, tv_cabinet and kitchen_counter.

The world model has never seen it, so the answer comes from the rooms toys are usually in and the
places in them. Nothing moves.

> **You:** Search for the toy elephant.

`search` ranks where to look:

1. where the world model saw the thing, and how long ago,
2. where it went since,
3. the rooms such things are usually in, the least seen first, nearer before farther. A room is
   looked at from each named place in it and from before each other table and shelf the world model
   knows there, since from a room's middle the cameras see little of what stands on them. For
   something that stands on the floor, such as a chair or the dog, the tables are left out.

To look in an order you give ("on the office desk, then the nightstands"), the agent writes a
program instead: it can pick the thing up and put it away once found, which a search cannot.

The approval names the first places and why: "start (such things are often in the living room),
then dining_table_side (such things are often in the living room) …". The search walks to each
place and looks with the detector, up to four places in ten minutes, until it sees the thing, and
reports where. In the clip it looked from where it stood and from beside the dining table, and saw
the toy elephant from the TV cabinet's place, 2 min in all. Claude Haiku 5.5 answered in this clip.

"Where did you last see the red mug?" is a recall, answered at once.

### Teaching it a skill

https://github.com/user-attachments/assets/f1b6d84f-b106-4ce3-aa96-f8939f821a61

> **You:** Teach yourself a skill for pointing at things with a hand, then point at the kettle on
> the kitchen counter with your right hand.

No skill points, so the agent teaches the robot one. A taught skill is a small tree of the leaves
the executor allows, such as `MoveHand` and `Wait`, with its own arguments. In the clip it is a
point and a short wait:

```json
{"name": "PointAt", "max_s": 30,
 "description": "Point one hand at an object in the world model, holding the pose for a moment, then bring the arm back.",
 "args": [{"name": "object", "type": "world_id", "description": "The object to point at, by id or words"},
          {"name": "arm", "type": "string", "description": "Which hand points: left or right",
           "enum": ["left", "right"]}],
 "body": {"sequence": [{"leaf": "MoveHand", "mode": "point", "arm": "{arm}", "target": "{object}"},
                       {"leaf": "Wait", "seconds": 2}]}}
```

`arm` takes the values the executor declares for `MoveHand`'s arm, so the first try ran: the robot
walked to the kitchen counter and pointed at the kettle (O52) with its right hand, 66 s in all.

A body can also nest `fallback`, `retry`, `timeout_s` and `force_success` nodes.

You approve the teaching first. The executor checks the skill, which is then a draft. The plan
that uses it comes to you like any plan, with its new step marked as a taught skill on its first
try. Once that mission succeeds, the skill is kept on the robot, and the next "point at the tray"
uses it. The Library tab lists the taught skills, each with what it was taught for and a
**Forget** button. Gemini 3.5 Flash-Lite answered in this clip.

<details>
<summary>What the executor accepts, and when a skill is forgotten</summary>

- Only its learnable leaves and the plain control nodes, each value a literal or one of the
  skill's arguments, within a time and size limit, and with the authority its leaves take.
- A taught skill that fails more often than not over four runs is forgotten again.
- `nervros-cli worth --skill PointAt <suite>` says whether it helps with other tasks too
  ([Does it earn its place?](#does-it-earn-its-place)).

</details>

## Clicking in the 3D view

https://github.com/user-attachments/assets/949921e5-2217-4220-b676-4d0a53b9018a

Click a room, an object or a point on the floor in the 3D view. It lights up, and a bar above the
message box offers what the agent can do with it. **Go there** plans the way there at once, for you
to approve; the other buttons fill in a message for you to send. In the clip: the office, then
**Go there**; then the desk, then **What is it?**, which fills in "Tell me about O47 (desk)." to
send:

> **NervROS:** O47 is a large grey metal desk with multiple drawers on both sides, located in room
> R4 (the office). It measures 2.0m x 0.9472m x 0.88m …

**Follow the robot in 3D** in the View menu keeps the 3D view on the robot as it moves. With it off,
the view frames the whole map.

## Commands without the model

https://github.com/user-attachments/assets/0bd2c6e6-3194-4e74-b688-687dcbec2d29

Ctrl+K opens the command palette: type a few letters and press Enter. Every command also works as
a `/word` typed in the chat. Most need no model: they open a tab, change the view or stop the
robot. `/look`, `/places` and `/explore` send their request to the agent. In the clip: Ctrl+K,
"follow", Enter; then `/layers` and `/doctor`.

| Command | Does |
|---|---|
| `/look` | Asks the agent to look through the camera |
| `/places` | Asks which places it can go to |
| `/stop` | Stops the robot |
| `/pause`, `/resume` | Pauses the running mission, or lets it go on |
| `/arm`, `/disarm` | Lets the agent act, or only observe |
| `/explore` | Asks it to explore the building |
| `/compact` | Condenses the conversation |
| `/follow` | Follows the robot in 3D, or shows the whole map |
| `/layout` | Puts the viewer's panes back |
| `/edit` | Opens the world editor |
| `/live` | Goes back to the live view after **Show in 3D** |
| `/point` | Holds a camera's picture still to draw around something |
| `/wall` | Shows every camera large, or the world again |
| `/topics`, `/plots` | Opens that part of the strip |
| `/present`, `/contrast`, `/larger`, `/smaller`, `/meter` | Presenter mode, high contrast, the size, the frame meter |
| `/robot`, `/world`, `/tree`, `/approvals`, `/events`, `/layers` | Opens that tab |
| `/doctor` | Checks the setup again and opens Doctor |
| `/models`, `/missions` | Opens Agent, or Library |
| `/dock` | Shows or hides the right side |

## Driving by hand

https://github.com/user-attachments/assets/8f94bba2-5a13-4a88-90a1-f33921aa434b

The Robot tab shows whether the robot can move, where it is and in which room, what each hand
holds, and its motors and battery when the robot reports them.

**Drive** asks the executor for the base: W and S drive, A and D turn, and Q and E go sideways.
The pad lights the key you hold, and **Slow** halves the speed. The executor refuses while a
mission runs, and it stops the base when the keys stop, so a closed window stops the robot too.
Driving needs the robot armed.

## Talking to it

Hold **Talk** under the message box, or Ctrl+M, and say what you would type; let go and the words
are sent as your message. The button reads **Listening** while you hold it and **Hearing** while
the speech node works out the words, about a tenth of a second for a sentence. It understands 25
European languages, English and German among them. A misheard word does no harm on its own: a task
still waits for your approval, and "stop" stops the robot without a model.

The robot profile needs a [`[voice]`](profile.md#voice) section, and two nodes run beside NervROS:
a microphone and [`nervros-speech`](../apps/nervros-speech/README.md). For a laptop microphone:

```bash
sudo apt install ros-lyrical-audio-capture
./scripts/speech-models.sh
```

```bash
ros2 run audio_capture audio_capture_node --ros-args -p format:=wave \
  -r audio_stamped:=/audio/raw -r audio_info:=/audio/info
```

```bash
cargo run -p nervros-speech
```

## Keeping an eye on it

https://github.com/user-attachments/assets/2b8bb9b1-f078-4a30-ba10-ecba951239c8

> **You:** Tell me if the chest camera's images drop below 5 Hz.
>
> **NervROS:** I've set up a watch to monitor the chest camera's frame rate. It will report if the
> images drop below 5 Hz for the next 30 minutes.

A watch runs in the background and posts to the chat when its condition holds: a rate dropping, a
value crossing a line, or a log line matching.

> **You:** Plot the robot's forward speed for the next two minutes.

The viewer brings its **Plots** tab forward and draws the robot's speed live: still at first, then
the scheduled walk below.

> **You:** Every ten minutes, walk to the bedroom, room R3, three times.

A schedule is approved once, runs now and then on its clock, and reports after each run:

```text
report> Mission 01a16636 (walk to bedroom R3 three times every 10 minutes, run 1 of 3 of schedule
        p1) ended: success after 24 s. Goal checks: at(R3) holds (the robot is in R3).
```

The Mission tab lists the schedule with a **Cancel** button. A schedule can also wait for
something to run its plan: an object of a kind appearing, or a condition on a topic. To only be told,
ask for a watch, which needs no approval: "Tell me when a mug appears in the bedroom". "What is
running in the background?" lists the watches, schedules and jobs, and any can be cancelled by its id.

"Check the robot's health" runs the same connection check as the Doctor tab. You can ask it even
while a mission runs.

### Waiting for what a camera shows

https://github.com/user-attachments/assets/e5a1eff8-b8b4-4d54-8923-e983354753eb

> **You:** Tell me when the head camera shows a green toy.
>
> **You:** Walk to the right nightstand.

A watch can also wait for what a camera shows, such as someone putting a box on the sofa. A vision
model looks every 15 seconds, and the watch posts once it says yes twice in a row, so one glimpse it
mistook does not count. Here it fires once the robot stands at the right nightstand: "the camera model
says a green Yoshi toy".

> **You:** When did a camera first show the green toy?

With `[keyframes]`, the cameras keep a frame each time their view changes. `when` shows a vision
model a dozen of them in time order, those around the moments the world model saw the mug change
when it did, as for "when did the red mug leave the dining table?". A model reading a dozen frames
can name the one beside the right one, so the vision check then looks at that frame alone, and at
its neighbours until one shows it. It answers with the time and the frame: here 57 s ago, in the
frame where the toy comes into view, and **Show in 3D** takes the viewer back to that
moment.

### A patrol and the digest

https://github.com/user-attachments/assets/1985cf24-50be-4564-ad91-6a3d72b33dab

> **You:** Check on the living room and the bedroom.

A patrol walks the round as a job and looks around in each place: a full turn on the spot in
quarter turns, each view held still so the world model takes it in. It then reports what it saw in
each room and what moved or went missing meanwhile:

```text
report> The patrol j1 (living_room, bedroom) finished: visited living_room, bedroom; saw the living
        room (R1): 4 chairs, an armchair, a book, a bookshelf, a bowl, a coffee table, a counter, a
        dining table, a kettle, a mug and 2 more kinds; the bedroom (R3): a bed, a clock, a
        nightstand and a potted plant, and in view the study (R7): a wardrobe; nothing moved or went
        missing in the world model meanwhile
```

> **You:** How did today go?

The digest counts the missions by how they ended, sets the runs the robot itself cut short apart,
gives each skill's record, and lists what moved in the world model, the incidents and the goals.
`nervros-cli digest --hours 24` prints the same in a terminal. Gemini 3.5 Flash-Lite answered in
this clip.

### Proposed fixes

https://github.com/user-attachments/assets/567fafc8-2e19-4207-bde7-3f6a30db206a

When a step keeps failing, NervROS may propose a lasting fix: a note the planner reads, a keep-out
zone, or a node parameter the profile lets `param_set` change. It never applies one itself. The
Agent tab's **Proposed fixes** list each with what failed and why the fix would help, then
**Accept**, which runs it as yours, and **Dismiss**, which keeps that step from getting another.
Here Accept on the note adds it to **Memory**, and the fix then shows the step's record before and
since, which says whether it helped.

### Debugging the ROS side

With a `[ros_tools]` table in the profile, the agent reads the graph as `ros2` does: "what is
publishing the map?", "is the chest camera dropping frames?", "show me the controller's
parameters", "any errors in the logs?".

- Nodes composed into a container are listed under it.
- `params` gives each parameter's value with its description.
- The read tools take `odom` for `/odom`.
- `ros_graph` answers `ros2 topic list -v`, `topic info -v` (full QoS, and subscribers a publisher
  cannot reach), `topic find`, `service info`, `action info` and `node info` with its actions. Its
  `lifecycle` kind and a node's details say how managed nodes stand; changing a state is left to
  the robot's own skills.
- `topic_sample` also measures `delay`, how old messages are on arrival, and echoes whole arrays
  with `full`. `interface_show` lists the interfaces and packages the agent knows.
- `bag` records topics to an MCAP file that `ros2 bag info` and `ros2 bag play` read, from the raw
  messages, up to an hour and 2 GB: "record the scan and the odometry for a minute". Latched topics
  such as `/tf_static` give what they hold. It runs in the background and does not play back, since
  that would publish on the robot's topics.

Acting through ROS (a service call, an action goal, a parameter change or a publish) needs the
profile to allow it, an absolute name, and your approval. A call or a publish may move the robot,
so it asks every time; a parameter change can be allowed for the rest of the session
(**Allow for session**).

## When something goes wrong

A step that fails comes with what the robot measured over it, on the card and in the agent's report:

```text
Measured over s2:
- right hand closed by: 0.00 rad before, 0.81 at its farthest (closed on nothing), 0.00 after
- right fingers' force: 0.01 Nm before, 0.03 at its farthest (pressing on nothing), 0.01 after
- right hand: held nothing before, holds nothing now
- mug mug_4: at (3.42, 1.10, 0.78) before, there still (last seen)
- the same step again: may help once, mug_4 is still where it was
```

The last line follows from rules, not from a model: an arm that cannot reach, or an object that has
moved, makes the same step pointless.

https://github.com/user-attachments/assets/df2c5600-4c68-4bab-b255-30d26d98203f

> **You:** Why can't the robot find anything with its head camera?
>
> **NervROS:** The robot's head camera detector (`detector_head`) has stopped running, so it
> can't detect objects through that camera. The chest camera's detector (`detector_chest`) is
> still working. …

The detector had been stopped for the clip, and the incident had opened by itself when the
detector left the graph. The answer went on to say that the operator has to start
`world_model.launch.py` again, and the Doctor tab shows the same incident with its evidence.

NervROS keeps a flight recorder of the robot's last five minutes: warnings and errors from
`/rosout`, the nodes that started and stopped, the missions, and the topics the profile watches.

An incident opens when a mission fails, a watched topic goes quiet, a watched node stops, or a node
logs a burst of errors. A failed step in a program's or a search's mission, such as a look that saw
nothing, is the job's answer; only the job's timeout or error opens one. The recording is then
frozen, and every playbook that may explain the incident runs against the robot as it is.

A playbook is what someone who debugged the robot wrote down: a few read-only checks and, when
they hold, the verdict and the fix. A check can look at a topic's rate or a field of its newest
message, a line in the recording, a node that is missing or running twice, a transform that is
missing or two poses that disagree, or the failure's own words. NervROS carries playbooks that
fit any robot, and the profile adds its own robot's ([`[incidents]`](profile.md#incidents)).

- An incident the robot opened by itself, with a likely cause, reaches the agent with your next
  message, so "why can't it find anything?" starts from it.
- `why` tells the newest incident, or one by its id or its mission's: the likely causes and what
  each rests on, what was ruled out, and the minutes before it. Asked when nothing happened, it
  checks the robot now. "Check the robot's health" runs the playbooks too.
- After a debugging session, "remember this" keeps what was found as a playbook
  (`remember_finding`, approved as an edit), so the next incident like it is named at once.
- The Doctor tab lists the incidents with their evidence, the newest one open, with **Check now**
  and **Ask the agent**. A new incident shows a toast.

The investigator only reads: it never moves the robot.

### Runs the robot cut short

https://github.com/user-attachments/assets/04c65502-d726-4362-a398-13405b45e4fe

Not every failed mission is a failed plan. The executor's result says when the robot or the executor
ended one: the robot could not move or fell, the app's heartbeat stopped, the executor was shutting
down, a skill's server was not up, the base was being driven by hand, or another mission held the
robot. NervROS adds two of its own: it lost the executor, or it stopped while the mission ran, which
the next start says. In the clip, a walk NervROS was running when it stopped is marked at start, and
a walk approved while the base is driven by hand from the Robot tab cannot start:

```text
report> Mission 01a1664d (Walk to the office, room R4) ended: rejected after 0 s. It could not
        start (teleop is driving the base).
```

Such a run counts against no skill's record and no goal, its report says what it needs instead of a
new plan ("do not retry until the operator ends teleop"), and the Mission tab dims it, with its
cause beside how it ended.

## Remembering

https://github.com/user-attachments/assets/0a0b64fc-4169-4892-8e3a-6cca85f90456

> **You:** Remember this spot as the charging spot.
>
> **You:** Remember that the living room window sticks.
>
> **You:** What do you remember?
>
> **NervROS:** I remember two things: 1. The living room window sticks (note 1) 2. The charging
> spot where the robot is currently located …

A named place works from then on, in this session and the next: "go to the charging spot". The agent
is told its notes in every conversation, and the Agent tab lists them with **Forget**. A note can
say where it applies and until when ("use the back door until Friday"), and one that takes another's
place ("the plumber comes on Friday instead") ends the old one: it stays in the memory as what held
once, and the agent is not told it any more. A note is your word: what a sign or a camera's picture
says is never kept as one.

### Corrections and rules

> **You:** With your left hand, please.
>
> **You:** From now on, always take mugs with your left hand.
>
> **You:** Never pick anything up at night.
>
> **You:** Never take the kettle into the bedroom.

The first one changes what the robot does now, and nothing is kept. The others hold until you remove
them: the agent keeps something only when you say that it holds ("always", "never", "from now on",
"remember"), not when you say "this time". What it keeps goes where code can hold it, not into a
sentence for a model to weigh:

- **A place** becomes a zone (see [Keeping it out of places](#keeping-it-out-of-places)): never
  into the study, not into the bedroom with the kettle, not on Sundays, slowly in every hallway.
- **An order or a time** becomes a rule: one thing before another, a thing not at some hours. A
  plan that breaks one is refused, and the refusal names the rule. A step that would begin in the
  forbidden hours ends the mission there; the one under way is finished.
- **A way of doing it** becomes a rule too: mugs with the left hand. A plan that does it otherwise
  goes back to the agent once; if it stays so, the card says which rule it does not follow. What
  you ask for now counts more than the rule.
- **A fact** becomes a note.

The approval shows what will be checked and until when. The Agent tab lists the rules, each with
**Remove**. When you make the same correction a second time, NervROS asks by itself whether to do it
that way from now on.

### Asking about the past

The robot remembers what you and it said, the missions it ran, what its cameras' model saw, where
it stood, where things were and what went wrong. Ask by time, place or thing, also after a restart:

> **You:** Which room were you in 26 hours ago?
>
> **You:** What happened in the storage room in the last two days?
>
> **You:** Have you seen my reading glasses?

`recall` answers from every record in one order, oldest first, each line with its time, its place
and who says so. Where the things you ask about stand now comes apart from it, so a place they have
left never passes for where they are. Pictures from the time come along: the world model's best view
of the thing, with the thing marked, and the frames the cameras kept (`[keyframes]`). What a camera
read on a sign is told as a sign's words, not as an order.

For a thing nobody asked the detector to look for, such as an umbrella, `search_views` looks through
the pictures the world model kept. What it finds stood there when the picture was taken; the robot
takes it as a place to look at, not as a fact. `changes` reports what moved, went missing or is new
since a time, with pictures from before and after, and what it could not check. Say "no, that is
another mug", and the world model corrects itself. Tell it "the mug is in the kitchen", and a search
for the mug starts there.

### Forgetting

> **You:** Forget everything from this afternoon.
>
> **You:** Delete the pictures of the bedroom.

A time goes from every record: what was said, missions, incidents, notes and pictures, and the
conversation you are in. A room's pictures go with those taken elsewhere that look into it; what was
said and done there stays. The approval says how much that is, and it cannot be undone. Recordings
made with `bag` stay: delete those files yourself. The same from a terminal, while the app is
closed:

```bash
nervros-cli --profile my.toml forget --when "yesterday 14:00 to 18:00"
nervros-cli --profile my.toml forget --place bedroom
nervros-cli --profile my.toml forget --everything
```

## Keeping a goal

https://github.com/user-attachments/assets/6fbc7a91-cd80-4578-8cd8-4fb2435d7989

> **You:** The orange toy robot is on the office desk. Set a goal to keep it on the dining table,
> then work toward it.

The agent sets a goal with what holds once it is met, in the world model's ids, such as `inside(O783,
O261)`, and you approve it like an edit. A name only the detector knows, such as `mug_4`, is taken
as the world model's likeliest object of its kind, and the agent is told which; with none it is
refused, as the world model could never see that goal met. The agent then plans a mission for it at
once. After every mission NervROS checks the goal itself and tells the agent what is still unmet,
and the agent plans the next mission for it, which you approve as usual. The world model may give an
object it saw moved another id, so for `inside` and `on` an object of the same kind seen there after
the goal's own object was last seen counts, once that object is gone from where it was or when the
one there was seen after the goal was set: a mug on the tray after the mug left the table is the
goal's mug. A goal ends when it holds, when its missions (five unless you say) or its time run out,
or when the agent gives it up as impossible, with the reason. A run the robot cut short counts
against no goal. Goals outlast a restart: at start the window says where each one stands.

In the clip the toy is in no map yet, so the agent first walks to the desk and looks, then plans
the pick, the walk and the place on the dining table, 162 s at four times the speed. The world
model then has the toy on the table under a new id, the one on the desk gone, and the agent sets
the goal on it, met at once.

The Agent tab lists the goals and where each stands, each with **Drop**. Claude Haiku 5.5
answered in this clip.

## Keeping it out of places

https://github.com/user-attachments/assets/7606defe-a7a7-434b-aa79-ef1fa0cc6ee3

> **You:** Keep the robot out of the bedroom.
>
> **You:** Go to the bedroom.
>
> **You:** Keep it half a metre away from the vase.

`geofence` adds a keep-out zone around a room's outline, an object (its size plus a margin, 0.3 m
unless you say otherwise), a place, or corners you give on the map. It names the zone after what
it surrounds. From then on the agent refuses a walk that would end in a zone, a straight walk that
would enter one, and a navigation goal inside one.

A slow zone lets the robot in, no faster than a share of its top speed:

> **You:** Make the corridor a slow zone at 30%.

Slowing a zone down is free; removing one or letting the robot go faster in it asks you first.

A zone can stand for every room of a kind, and hold only at some hours or while the robot carries
something:

> **You:** Go slowly in every hallway.
>
> **You:** Stay out of the bedroom between 22:00 and 7:00.
>
> **You:** Never take the kettle into the bedroom.

A zone for a kind of room follows the map: a hallway found later is in it. A plan is checked with
what it will have in the robot's hands by then, so a walk into the bedroom is refused after the
kettle is picked up and fine before. A zone that begins while the robot stands in it waits until the
robot has left. "To the living room, slowly this once" makes a zone that goes by itself when that
walk is done. The World tab says when each one holds.

The 3D view draws keep-out zones in red and slow zones in amber with their speed (the Layers tab
can hide them), and the World tab lists them. **Keep out** and **Slow zone** start the request in
the composer, and **Remove** asks the agent to remove one, which you approve.

<details>
<summary>Nav2, and what a zone does not hold back</summary>

- With [`[nav2]`](profile.md#nav2), NervROS publishes the keep-out zones for Nav2's keepout
  filter, so Nav2 plans around them too, and the slow zones for its speed filter, which slows the
  robot inside them; `doctor` says whether anything reads them. Without it, a few things are not
  held back at a keep-out zone: a walk whose route crosses one, driving by hand, and skills that
  move the base themselves (exploring, a pick backing off).
- Adding a zone is refused while the robot stands inside it, and for a room type that several
  rooms share until you name one by its id.
- Zones added in chat are kept for the robot across sessions. Zones set in the profile stay until
  the profile changes.
- A plan made before a zone was added is checked again when it runs, from a schedule or by its
  hash.

</details>

## Nav2 and MoveIt

https://github.com/user-attachments/assets/77410286-8fd9-4e43-91f9-bc31c3a2d0e4

https://github.com/user-attachments/assets/f6234f46-2ef1-4e02-ab06-115bab6d5782

With [`[nav2]`](profile.md#nav2) and [`[moveit]`](profile.md#moveit) in the profile, the agent
works the robot's navigation and arm stacks directly: it reads them, changes how they behave, and
runs their standard motions itself where the robot's executor has no skill for them.

> **You:** Is navigation up, and how well does the robot know where it is?
>
> **You:** Could you walk to the office desk tray from here? Don't move.
>
> **You:** Shape the collision monitor's slow polygon as a box from 0.3 to 1.2 metres ahead.
>
> **You:** Can the right hand reach the red mug from here?
>
> **You:** Walk through the hallway to the office desk tray without stopping on the way.
>
> **You:** Raise your right hand 5 centimetres.

| Ask about | Tool | What changes, and what asks you first |
|---|---|---|
| Navigation's state, a path's length and the zones it crosses, the cost at a spot | `nav_status`, `nav_check` | Nothing. A path check waits while Nav2 is on its way, since it would cut into Nav2's own planning |
| The collision monitor: on or off, each polygon, a polygon's shape | `collision_monitor` | Turning on and growing are free; turning off and shrinking ask |
| Costmaps, localization, the navigation servers, maps and route graphs | `nav_admin` | Each asks, and none runs during a mission |
| The arms: where each is, its named poses, the planners, the controllers | `arm_status` | Nothing |
| Whether a hand reaches something, whether a pose is clear, the path an arm would take, whether a straight move is clear | `arm_check` | Nothing; the path is drawn in the 3D view |
| The obstacles the arms plan around, attaching an object to a hand, the octomap | `scene` | Adding is free; the rest asks |
| How fast the arm moves NervROS runs go, the planner, poses remembered by name | `arm_settings` | Slower is free; faster and another planner ask |

Plans may hold motions NervROS runs itself beside the executor's skills: a route through places
without stopping at each (`WalkRoute`), a walk along the robot's fixed lanes (`WalkGraph`, with
`route_server` in the profile), a walk [behind something that moves](#following-someone) (`Follow`),
a wait, a short straight hand move (`HandLine`), and, on a robot whose executor lacks them, walks,
turns, arm poses and grips. `HandTo` keeps what a hand holds as level as it is now, all the way.
`nav_status` says what failed in Nav2's behaviour tree lately. `WalkGraph` takes the way the graph
gives and walks through points along it with Nav2's planner between them, so it goes round what the
graph does not know of. The plan card marks such a step **NervROS runs it through Nav2** (or
MoveIt), its preview shows where a walk or a route goes, and the 3D view draws the way while it
runs. Stop and Pause work as for any step: a stopped step ends as stopped, a paused walk stands and
goes on with what was left when you resume, and an arm move finishes first. If NervROS goes quiet
with one of its motions running, a watchdog on the robot cancels it within two seconds. Where the
robot's executor holds the arms, it lends them for the step and takes them back after it.

The Robot tab shows a card for each stack: whether it is up, how well the robot is localized,
what Nav2 is doing and the speed limit in force, and where each arm is.

<details>
<summary>What to watch for</summary>

- On the G1, a speed below about 0.15 m/s does not move the legs at all. A slow zone at 30% and
  the collision monitor's slow polygon together come below it, and the robot stands still until
  one of them lets go.
- A route's places are its waypoints: one inside furniture fails the whole route, so name places
  or rooms with room to stand.
- A route graph's lanes are what `WalkGraph` follows: a keep-out zone across one stops it before
  it moves, while the ordinary walk plans around the zone.
- Grip never moves a hand that holds something, or may: put the object down with a place.

</details>

## The robot's self-description

https://github.com/user-attachments/assets/525ce149-80a5-4615-8504-96a5b42ab892

The persona tells the model what the robot is. **Draft from the robot** in the Doctor tab, or
`nervros-cli whoami`, writes a new one from the robot as it is now: the executor's skills as the
planner offers them, the cameras and sensors on the graph, the stacks it runs, its body from the
URDF, the rooms the world model knows, and the named places.

The routine model drafts it in the current persona's style, into `<persona>.draft.md` beside it
(or `persona.draft.md` beside the profile). The persona itself is never changed.
`whoami --facts` prints what it gathered, without a model.

## Mapping a new building

https://github.com/user-attachments/assets/f6f775ec-bd0e-4bad-a06e-e8f6f53a1375

> **You:** Explore the building to fill in the map.

In a building it has never seen, the robot maps as it explores. SLAM draws the floor plan, the world
model splits it into rooms and types each room from the objects it finds there, and the viewer
shades in orange what the camera has yet to see. The plan is one step,
`ExploreBuilding(look_for=unseen)`, approved once. The clip shows the first four minutes and the
last one, four times faster:

```text
report> Mission 01a0fe14 (Explore the building to fill in the map) ended: success after 1380 s.
```

In 23 minutes the robot found six rooms and 45 objects. The World tab shows how much of each room's
floor and walls the camera has seen, and its **Explore** button, or `/explore`, asks for the same
mission.

In grove-g1, `./scripts/demos/nervros.sh map name:=my-building` starts the simulator with no map
and saves the new world as `data/worlds/my-building`. Afterwards,
`nervros.sh app saved:=my-building` runs on it.

## Finishing the map

A new map needs a person's eye. The world model types each room from the objects it finds there
and labels each object from what the detector saw, so a study with a daybed and an armchair can
come out as a living room. Fix it by hand in the world editor, or in the chat. Nothing is kept
until you save, and a save reaches the running world model at once.

### In the editor

https://github.com/user-attachments/assets/16d1316a-7224-4e26-82a0-24da0d23bfec

**Editor** on the right side (or `/edit`) puts the editor in place of the 3D view: the floor plan
with every room and object, and on the right the selection and a list to review, most doubtful
first. Here the list has one entry: R7, typed "living room" from its objects at a score of 0.30.
It is the study, so: pick it, type "study" in **Type**, then **Set type**, **Mark checked** and
**Save**.

```text
saved 2 edits to data/worlds/nervros-integrations-test; the world model read them
```

On the plan:

- Click an object to select it, drag it to move it, drag a corner to resize it, or drag the handle
  to turn it.
- **Add object** draws a box around something the detector missed.
- **Split off…** and **Merge with…** fix one object seen as two, or two seen as one.
- **Delete** asks whether to delete an object for good or only remove it. **Restore** undoes a
  removal.
- N goes to the next thing to review, C checks the selection, Del deletes it, and **Undo** and
  **Redo** reach back to the last save.

### In the chat

https://github.com/user-attachments/assets/b961fabb-a1f0-4506-b53d-8a0c20cfb94b

> **You:** Review the new map. What needs a second look?
>
> **NervROS:** The world model shows 45 objects across 6 rooms. There are no items flagged for
> review right now. However, I notice several rooms are marked as unchecked (R6, R3, R1, R8, R4).
>
> **You:** R1 is the living room, with the kitchen and the dining table in it. Change its type.
>
> **You:** O59 in the study is a daybed, not a bed.
>
> **You:** Save the world edits.
>
> **NervROS:** The world edits have been saved. The two changes (R1 as living room and O59 as
> daybed) are now committed to the world model.

Before relabelling O59 the agent looked at it: `inspect_object` shows the camera's best view of an
object, a daybed here. Each edit is approved on its card and waits, unsaved, until the save.

The agent has the editor's tools. `review_world` lists what deserves a second look,
`inspect_object` shows an object, `edit_world` relabels, renames, checks, removes, merges, splits,
adds and moves objects and types rooms, and `world_edits` saves, undoes, redoes or discards. The
editor and the chat share one history, so an edit made in one shows in the other.

## Sessions and models

Every conversation is saved. The Agent tab lists earlier sessions to resume, what the agent
remembers, and each model with its quota for the day.

- The context is condensed before it fills, and the status bar counts it beside the context
  ("condensed 3×"). `/compact` condenses it at once, and right-clicking one of your messages
  condenses everything before it. The chat says each time.
- A model that hits its rate limit is set aside, and one whose server is not running is tried
  last, so the next one in its role's chain answers. A busy model is asked once more first, and
  the last of a chain up to three more times. When every model is at its limit for the minute, the
  turn waits for the first one to free up.
- **Save this one as a test** turns the session into an eval case; a plan you turned down becomes
  one the case forbids.

## The command line

`nervros-cli` runs the same agent without a window, from the same profile:

```bash
# In chat: /arm, /disarm, /yes N, /allow N, /no N, /again N, /stop, /pause, /resume, /compact, /quit
nervros-cli --profile my.toml chat
nervros-cli --profile my.toml chat --resume last
nervros-cli --profile my.toml ask "What can you see?" --image frame.jpg
```

| Command | Does |
|---|---|
| `chat` | Chats with the robot; `--say` sends a script of messages and exits (with `--approve --live`, on a simulator, it approves each request but the ones always asked; without, a question it is asked stays unanswered), `--model <id>` talks on one model alone |
| `ask` | Sends one prompt to one role's models, with any images in order (`--image` once each) |
| `look`, `segment` | Saves the camera's marks, or the regions a prompt names, as an image |
| `ros` | Runs one read-only ROS tool with no model: graph, topic sample, interface, TF, parameters, logs |
| `doctor` | Checks the profile's tools, topics and mission services against the live graph |
| `why`, `incidents` | Checks what is wrong with the robot now against the playbooks and keeps it as an incident; lists the kept incidents, or shows one in full |
| `missions`, `gaps` | Shows the mission ledger, and the requests no skill could do |
| `digest` | What the robot did over the last hours (`--hours`), from its ledger, incidents and goals |
| `forget` | Deletes what the robot remembers of a time (`--when`), the pictures of a room (`--place`) or of a time (`--pictures`), or everything, after saying how much that is |
| `inbox` | Lists the proposed fixes, accepted ones with their step's record before and since; `--dismiss N` turns one down while the app is closed |
| `replay` | Replays a session as it happened |
| `review` | Reviews a run's objects against the profile's checklist: every object with an image index, or one (`--object`); `--replay` answers from the call logs, `--rules-only` re-runs the rules |
| `review-photos` | Asks photos of real objects the checklist one at a time and scores the answers against their labels; paid calls, so `--max-usd` is required |
| `eval`, `compare`, `worth`, `case` | Runs test suites against the live robot or a scripted one, says whether one run did better than another and whether a taught skill, a program or a note earns its place, and keeps a session as a new case |
| `record` | Writes the live robot as a scripted robot for `eval --robot` |
| `whoami` | Drafts the robot's self-description from the live robot into `<persona>.draft.md`; `--facts` prints what it gathered |
| `models`, `skills`, `mcp` | Lists the model chains with today's counts, the skills, and the MCP tools to approve |

`doctor` checks the profile against the live graph, and `ros` runs one read tool with no model
(output shortened here):

```text
$ nervros-cli --profile nervros.toml doctor
ok      674 interface definitions loaded
ok      tool find_objects -> /canopy/find_objects (canopy_msgs/srv/FindObjects)
ok      look image /chest_camera/color/image_raw
ok      look detections /detector_chest/instance_masks
ok      mission validate /nervros_executor/validate_mission
ok      mission catalog /nervros_executor/get_catalog
ok      mission stop /nervros_executor/stop_all
ok      mission pause /nervros_executor/pause_mission
ok      keep-out mask /keepout_filter_mask: Nav2 reads it

$ nervros-cli --profile nervros.toml ros topic_sample \
    '{"topic": "/chest_camera/color/image_raw", "mode": "hz", "seconds": 3}'
{
  "bytes_per_s": 12212000.0,
  "gap_max_s": 0.14,
  "gap_min_s": 0.064,
  "messages": 30,
  "rate_hz": 10.019,
  "type": "sensor_msgs/msg/Image",
  "window_s": 3.0
}
```

`missions` reads the ledger, each mission with what was asked and the step that failed:

```text
$ nervros-cli --profile nervros.toml missions --limit 3
01a0fe14-7585 30 min ago: Explore the building to fill in the map (success, 1380 s)
    asked: Explore the building to fill in the map.
01a0fe11-aac0 33 min ago: walk to bedroom R3 every 10 minutes, 3 times, run 1 of 3 of schedule p1 (success, 15 s)
    asked: Every ten minutes, walk to the bedroom, room R3, three times.
01a0fe10-ae04 34 min ago: Walk to the bedroom, room R3 (canceled, 9 s)
    asked: Walk to the bedroom, room R3.
    s1 GoToPlace R3 stopped: stopped: operator
```

### Evals

`eval` runs a suite of requests against the live robot, each in a fresh session with every
approval granted. It judges what happened: the tools and skills used, the missions' outcomes, the
approvals asked for, the reply, and how far and which way the robot moved, measured on the
simulator's own pose.

Each model and trial keeps its own robot files in the run's folder: keep-out zones, missions,
notes, places, programs and incidents. They carry from one case to the next and are emptied when a
run starts in the same folder, so a suite neither finds the operator's files nor leaves its own
behind. On the apartment suite in grove-g1:

```text
$ nervros-cli --profile nervros.toml eval eval/apartment.toml --live --out eval-r3
== look #1
   PASS in 3 s, 2 calls
== turn-left #1
   PASS in 4 s, 3 calls
== pick-place #1
   FAIL in 236 s, 12 calls: 3 approvals, at most 1 wanted
...
42 of 44 trials passed; report eval-r3/report.md
```

- `--only a,b` runs only those cases, each named by its id or by text that ids contain. The cases
  they need come with them: the case that lifts a keep-out zone brings the one that adds it.
- `--repeat k` runs the suite k times, for pass^k; a scripted robot starts each run anew.
- `--models a,b` runs the suite on each model in turn and compares them.
- `--without critic` also runs each model without a part of the agent, so the report says what the
  part is worth: `critic`, `advisor`, `questions` (the harness's own), `checkpoints`,
  `measurements` (of a failed step), `reach` (whether a hand gets to its thing), `pictures` and
  `map-memory` (of the past), or tools by name or pattern (`program`, `nav_*`), several with commas.
  Each `--without` adds one version. `stop` cannot be left out, nor what the robot does not have.
- `--settle n` then repeats only the cases on which the versions disagree, or that pass only
  sometimes, until each has n trials.

The report gives each version's pass rate with its 95 % interval, its calls, tokens (sent fresh,
read from the provider's cache, written to it) and cost, over every model the agent called.

#### Is the new version better?

`compare` answers it for two stored runs, before and after a change to a prompt, a tool, a model or
the code:

```text
$ nervros-cli compare evals/before evals/after
## claude-haiku-5.5

After is inconclusive (97.6 % against 97.6 % over 82 cases: +0.0 points, 95 % interval -4.0 to +4.0, p = 1.00).
...
To settle it, run both versions on the cases that differ or waver, and compare again with the new runs added:

- apartment: `--only point-unknown --repeat 5`
- apartment-heldout: `--only desk-place --repeat 5`
```

| Verdict | Means |
|---|---|
| better, worse | A difference this large comes up in under 5 % of comparisons of a version with itself |
| no real difference | Any difference is smaller than 3 points (`--margin` sets another) |
| inconclusive | The trials cannot tell; the command names the cases to run again |

Each side is a run's folder or a folder of them, several with commas: `compare before,before-more
after,after-more`. A case counts once however often it ran, and the cases of one `family` (the same
request in other words) count as one request.

#### Does it earn its place?

A taught skill, a kept program or a note costs the model attention on every request, so it should
help with more than the task it was made from. `worth` tries that: it runs a suite with the thing
and without it, all but the cases that ask for what it was made from.

```text
$ nervros-cli --profile nervros.toml worth --skill PointAt eval/pointing.toml --live --repeat 5
```

- `--skill NAME`, `--program NAME` or `--note ID` names the thing; the rest is what `eval` takes,
  with one model at most.
- A skill's trials leave `teach_skill` out of both versions: the one without the skill does not
  teach the robot another, and a failure in a trial makes the robot forget nothing.
- It helps when more tasks are done with it than chance would give (p under 5 %). Trials in which no
  task used it say nothing, and the command ends with an error.

The robot's memory keeps the latest trial, and the window says it under the thing, beside its
**Forget**: in green when it helps, in amber when no gain showed. Nothing is forgotten by itself. A
thing taught, saved or noted anew is untried again.

#### A session that went wrong becomes a case

`nervros-cli case last --id my-case --append suite.toml` keeps a session as a new case, under a line
that says what it rests on. Trim it before you rely on it.

- When you turned a plan down, or stopped it, and then said what you wanted, the case asks only what
  you had asked until then. It expects the plan that followed and forbids the one you turned down.
- When the last mission failed, the case expects it to succeed.
- Otherwise it expects what happened.

<details>
<summary>The suite format</summary>

A suite is TOML. Each `[[case]]` has an `id`, the `say` messages, optional `setup` and `max_s`, and
an `expect` table (`tools`, `not_tools`, `tool_said`, `skills`, `steps`, `not_steps`, `mission`,
`asked`, `approvals_max`, `reply_has`, `reply_has_all`, `reply_lacks`, `moved_m`, `turned_deg`,
`compacted`). `answers` are what the operator answers to the questions asked of them, in order;
after these, the first choice, but never another try of what has failed as often as it may.
`steps = ["GoToPlace(target=O14)"]` wants a planned step with at least those arguments, where
`target` is the place, room or object a walk went to; `not_steps` forbids one. `needs` lists the
cases whose outcome this one starts from, and `family` names what several cases ask alike.
`scenarios/bench/suite.toml` is a small one.

A suite whose cases ask what the robot remembers gives it a past. Each `[[past]]` is one thing that
happened before the first case, written into the robot's own records:

```toml
[[past]]
ago = "26h"                               # "90 min", "2 days"
room = "R3"                               # it stood there from then on
said = "The plumber comes on Thursday."   # you, and `answered` the agent
noted = "The plumber comes on Thursday."  # a note it kept; `until` when, `replaces` the one before

[[past]]
ago = "5h"
mission = { intent = "Fetch the mug", outcome = "failure", reason = "no usable grasp", steps = ["PickObject(object_id=O12, arm=right)"] }
```

An entry can also hold what a camera's model `saw` or a `picture` it kept, each with its `camera`;
an `incident`; and an `event` of the world model, which a scripted robot with a `[history]` tells.

</details>

`--robot <file>` runs a suite against a robot that a file describes, instead of the live graph.
A successful mission moves a scripted robot as its plan says, and each camera gives one fixed
image, so a run judges what the model says, plans and sees. Nothing else in the world changes: an
object stays where it was after a pick, and a mission takes about a second. A model comparison
takes minutes with no simulator running, though the model server must still be up.

<details>
<summary>What a robot file holds, and how to record one</summary>

The flag repeats, and a later file replaces an earlier one's entries key by key. A file scripts
the graph and the nodes each component container hosts, what each node publishes and subscribes
to, parameters with their descriptions, topic rates and messages, frames, and fixed answers for
services and actions. `scenarios/robot/robot.toml` has a mission executor that accepts every plan
and finishes every mission. Three more sections bring it closer to a live robot:

```toml
[frames]                                  # each camera's image, relative to this file
"/camera/color/image_raw" = "robot-frames/camera_color_image_raw.png"

[replies."/world/find_objects"]           # the answer whose word the request's field holds
field = "query"
otherwise = { found = false }
[replies."/world/find_objects".by]
mug = { found = true }

[motion]                                  # how a successful mission moves the robot
action = "/executor/execute_mission"
planner = "/compute_path_to_pose"         # answered with a straight line to the goal
parent = "map"
child = "base_footprint"
walk = { skill = "WalkStraight", metres = "distance_m", direction = "direction" }
turn = { skill = "TurnInPlace", degrees = "degrees" }
places = { kitchen = { x = 3.0, y = 4.0 } }   # a step's argument naming one goes there
[motion.hands]                            # which skills fill and empty a hand in the robot's state
state = "/executor/robot_state"
takes = [{ skill = "PickObject", hand = "arm", object = "object_id" }]
empties = [{ skill = "PlaceOn", hand = "arm" }]
# names = { gripper = "right" }           # for hands not called left and right, as [mission] hands
```

A mission can fail as well: `fails` names the skill whose first step in a plan fails, with the skill
server's words and the stack's error code, `during` what topics hold while that step runs and
`after` what they hold from then on. A code of Nav2's planner, `nav2:208`, is the scripted planner's
answer from then on as well. A case takes such a robot for itself with
`robot = "failures/slipped.toml"`, a file beside the suite that is laid over the run's `--robot`:

```toml
[actions."/executor/execute_mission"]
status = "succeeded"
result = { outcome = 0 }                  # of a plan without the skill
fails = { skill = "PickObject", reason = "the hand closed on nothing", code = "moveit:-4" }
during = { "/joint_states" = { name = ["finger"], position = [0.5], effort = [0.1] } }
after = { "/joint_states" = { name = ["finger"], position = [0.8], effort = [0.0] } }
```

A step's `x;y;yaw` station argument moves the robot there too.

`nervros-cli record robot.toml` writes such a file from the live robot: the graph, the
containers, each node's topics and services, the parameters (those `param_read_deny` hides are
written as `(hidden)`), the rates and last messages of the topics the profile names, the robot's
pose on the map, one frame from each of the profile's cameras (in a `robot-frames` folder beside
the file), `[motion]` from the profile's checks, places and world model, and the executor's
catalog. It records no point clouds, maps or TF.

</details>

`scenarios/bench` holds ten generic tasks on a generic Nav2 robot:

```text
$ nervros-cli --profile scenarios/bench/nervros.toml eval scenarios/bench/suite.toml \
    --robot scenarios/robot/robot.toml --robot scenarios/bench/robot.toml --models qwen3.5-9b-local
...
10 of 10 trials passed; report ~/.local/state/nervros/evals/.../report.md
```

## Keys

| Key | Does |
|---|---|
| Enter, Shift+Enter | Sends; adds a new line |
| Esc | Stops the reply |
| Ctrl+Shift+S | Stops the mission |
| Ctrl+K | Opens the command palette |
| Ctrl+1 to Ctrl+0 | Opens the tabs of the right side, in their order |
| `?`, held | Shows the key of every button |
| F1 to F4, Shift+F1 to F4 | Brings an arrangement of the window back; keeps the present one there |
| Ctrl+Shift+F, W, L | Follows the robot; every camera large; back to live |
| Ctrl+Shift+J, D | Shows or hides the strip; the right side |
| Ctrl+Shift+O | Holds a camera's picture still to draw around something |
| Ctrl+Shift+P, H, U | Presenter mode; high contrast; the frame meter |
| Ctrl + and -, Ctrl+Shift+0 | Larger and smaller; the usual size |
| W S, A D, Q E | Drives by hand: ahead and back, turn, sideways (Robot tab, Drive on) |
| Ctrl+M, held | Talks: the speech node listens until you let go ([`[voice]`](profile.md#voice)) |
