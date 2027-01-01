# Using NervROS

This guide covers every way to use NervROS. Most sections open with a short clip from a real run
and show the exact words typed.

The clips show a simulated Unitree G1 in an apartment, a home and a studio flat
([grove-g1](https://github.com/Adyansh04/grove-g1)). NervROS answers with a local model unless you
choose another; in most clips it is Claude Haiku 5.5, and the name under each answer says which
model it was. Missions play three to eight times faster and a model at work three times faster.
Each reply then holds at normal speed, and so does every click. The window is in presenter mode:
larger, and without the world model's ids.

Setup is in the [README](../README.md). Every setting is in the [profile](profile.md),
[models](models.md) and [executor](executor.md) pages.

- **Start:** [The window](#the-window)
- **Ask:** [Asking what it sees](#asking-what-it-sees) ·
  [Asking about people](#asking-about-people) ·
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
  [A patrol and the digest](#a-patrol-and-the-digest) ·
  [What moved while you were away](#what-moved-while-you-were-away) ·
  [Proposed fixes](#proposed-fixes) ·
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

https://github.com/user-attachments/assets/0f1c04b8-31d5-472a-ac85-c43f9fb30975

- **Top bar:** the robot, what it does now with its steps as one bar, and the state of ROS, the
  mission executor, the model and what it cost. On the right: the arming switch (until you arm it,
  the agent can look and answer but not act), **View**, **Pause** or **Resume** while a mission runs
  (if the executor can pause one), and **Stop mission**, which is always there.
- **Chat, left:** Enter sends, Shift+Enter adds a line, Esc stops the reply. Over the message field
  are things to ask and the plans you kept as buttons. A plan waits for you in the chat with its
  steps, each in a box that unfolds.
- **Views, middle:** the 3D world (map, rooms, objects, the robot, where it walked and is about to
  walk) and the cameras with the detector's marks.
- **Strip, under the views:** the mission's steps in time, the agent's log, how the map grows,
  plots, every topic of the robot, and the pictures it looked at. The time bar above it marks what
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

https://github.com/user-attachments/assets/bc25e646-1c25-458d-9932-6abf7f8d9aca

### Pointing at something

Type `@` and a few letters to name a thing, a room or a place: it lights up on the map. Or click it
on the map and write "this one" or "here"; the message then says what you picked. The target button
beside the message field holds a camera's picture still: draw around something, press **This one**,
and the picture goes with your message.

https://github.com/user-attachments/assets/3e3046f1-0a95-4dc3-847d-89b56d82c93a

### Looking back

Press or drag the time bar: the views, the plots and the chat show that moment, and **Back to live**
returns. In the strip's **Pictures**, two pictures from the same spot can be laid over each other
with a seam to drag, to see what changed.

### Any topic

The strip's **Topics** lists every topic with its type, how often it comes and how much. A press on
one draws it in the world as RViz would; the Layers tab switches it off again and says why one is
not on the map. [`[[viz.layer]]`](profile.md#viz) lists the types, and how a type of your own is
drawn without code.

https://github.com/user-attachments/assets/582b0dcd-2e9d-46a7-b5f8-df5838d06003

### Arranging it

**View** has it all: follow the robot, every camera large (or double-click a camera), the strip and
the right side, a second window with the plan or a camera for another screen, the size from 80 to
160 %, high contrast, presenter mode (larger, without ids, costs and logs) and the frame meter.
F1 to F4 bring back four arrangements of the window, and Shift with one of them keeps the present
one there. Hold `?` and every button shows its key.

With NervROS open for several robots, each window shows all of them in a strip: what each does and
which waits for you. A press brings that robot's window to the front.

https://github.com/user-attachments/assets/41868d6a-c592-4996-8add-ad78559d516b

## Asking what it sees

https://github.com/user-attachments/assets/cc814a79-cc64-41a6-a58b-b5c083311e52

> **You:** What can you see right now?
>
> **NervROS:** From the kitchen counter, the camera sees the counter top with a microwave (mark 2)
> at the left end, a kettle (mark 3) in the middle-right, and a small box (mark 4) between them.

`look` takes the newest camera frame and draws each detection as a numbered mark, so you and the
model can both refer to things by number. Under the image, **Show in 3D** pauses the viewer at the
moment the snapshot was taken, and **Ask about it** starts a message about it.

> **You:** Where is the laptop?
>
> **NervROS:** The world model has a laptop (O45) in the office (room R3), resting on O43 at about
> x 6.3, y -5.4. …

`find_objects` searches the world model, which remembers everything the cameras have seen, room
by room.

> **You:** Which rooms do you know, and what is each one for?

`list_places` answers with each room's type, how much of its floor and walls the camera has seen,
and how many objects it holds. Then it lists the named places.

### Asking about people

https://github.com/user-attachments/assets/b3af5612-649d-4a7e-bbc1-6f6c8a3e2479

> **You:** Is anybody here now?
>
> **You:** What do you remember of them?
>
> **NervROS:** I don't have anything about who they are. My memory of this person is only sightings:
> …

A person is no object on the map: the world model shows them while a camera sees them and forgets
the place soon after. They are blurred in every picture it keeps, so the agent can say when and
where somebody passed, and not who it was.

### Pointing and outlining

https://github.com/user-attachments/assets/965cd9f1-08b8-402f-82dd-9a81cc03c33b

> **You:** Point to the tray in the camera's picture.
>
> **NervROS:** I've marked the tray in the head camera's picture (mark 4, at the top of the frame,
> on the desk). Nothing moved.
>
> **You:** Outline the desk in it.
>
> **NervROS:** I've outlined the desk in the head camera's picture (mark 1). …

`point` asks a vision model, so it finds things the detector never marked, and it draws a ring
where it points. `segment` outlines what you name, using a vision model or the robot's own
segmentation service, here SAM 3.1.

## Giving it a task

Anything that moves the robot is a mission. The agent writes a plan from the robot's own skills,
and NervROS compiles it to a behaviour tree. The executor checks the tree, and only then does the
plan reach you, as a card to approve.

### Walking somewhere

https://github.com/user-attachments/assets/0ef547e9-bc87-4269-a8f8-f014a66ed036

> **You:** Walk to the bedroom.

The plan card has a box for each step. It unfolds to how long the step may take and how often it
worked on this robot before ("13 of 15 worked"). The 3D view draws the planned path, and a ghost of
the robot walks it. While the mission runs, the step's box says what runs inside it, the Tree tab
draws the behaviour tree, and the strip under the views shows the steps in time. When it ends, the
agent gets a report with its goal checks:

```text
report> Mission 01a2c95e (Walk to the bedroom) ended: success after 43 s.
        Goal checks: at(R6) holds (the robot is in R6).
```

### Following someone

https://github.com/user-attachments/assets/da516a05-9c61-43f1-afcf-b785c3a6b6ee

> **You:** Follow me.
>
> **You:** Follow the cart two metres behind it until it stops.

The robot walks after the person or the thing its cameras see, at the distance you say (1.5 m unless
the profile says otherwise), and stands when it stands. It goes the way the target went, so it takes
corners as you do, keeps to the slow zones and waits outside a keep-out zone you walk into. It ends
when you say stop, when the time is over (ten minutes unless you give one), or, with "until it
stops", once the target has walked and then stood still for ten seconds. If it loses you, it looks
along the way you went from the distance it keeps, then goes to where it last saw you and looks
round; after a minute without you it gives up and says where that was.

"Follow me" follows a person: with several in view it takes the nearest and keeps to that one by its
place and its colours. Stay in view of the cameras while it starts.

### A short one, and the plan check

https://github.com/user-attachments/assets/8bf1d990-4477-4f1b-aefa-0664db1411ce

> **You:** Turn left 90 degrees.

NervROS checks every plan against your words: left or right, forward or back, how far, how much,
which hand. A plan that does not fit goes back to the model before you see it. If the model sends
the same plan again, the concern stands under the step on the card.

**Edit steps** changes, drops or moves a step before you approve, and the check reads your change
as well. In the clip the plan is right and the operator turns it round, to -90 degrees. The card
then says so, with **Apply fixes** to put it right:

```text
the operator said turn left, but degrees=-90 turns the other way (positive degrees turn left)
```

https://github.com/user-attachments/assets/a57a8412-4095-4980-9fc8-acd41589376e

> **You:** Look for the wooden tray from here with FindInView, without walking.

A plan with a step that has worked at most half the time on this robot, over two runs or more, also
goes to the scene check: a vision model shown what each camera sees now. It can only add doubts.
Here `FindInView` for the tray had failed twice, and the doubt "the wooden tray is not visible in
either camera frame" stands under the step before anything moves. Gemini Robotics-ER 2 made this
check.

On a robot whose arms MoveIt models, the card also says whether the hand will get to the thing from
where the robot will stand. A mug in the middle of a deep table is told before anything moves: "the
right hand does not get to mug O12 from where s1 ends: it stands 0.35 m in from the edge of the
dining table on that side".

### Fetching something

https://github.com/user-attachments/assets/deddf53b-cb7a-489e-9a5a-8215d7ef4fc3

> **You:** Bring the small red mug from the dining table to the wooden tray on the office desk.

The plan has five steps, named as the arm's detector names the things (`mug_4`, `tray_1`). The card
and the Tree tab track each one live while the arms work. The clip plays faster while the mission
runs.

```text
plan: TuckForTravel -> GoToPlace(place=dining_table_side)
      -> PickObject(object_id=mug_4, arm=left) -> GoToPlace(place=office_desk_tray)
      -> PlaceInto(container_id=tray_1, arm=left)
```

Three minutes later the report comes back with its checks. Only the arm's detector knows these two
objects, so the world model could not judge "inside", and a vision model looked instead:

```text
report> Mission 01a2c978 (Move the small red mug from the dining table to the wooden tray on the
        office desk) ended: success after 170 s. Camera check: inside(mug_4, tray_1): the camera
        agrees: there is a red mug on the tray on the desk.
```

> **NervROS:** The mission finished successfully in 170 seconds. The camera sees a red mug on the
> wooden tray on the office desk. …

The Tree tab draws the behaviour tree as it runs: each step a card on a spine with its wrappers
(time limit, retries, optional), its live state and the nodes inside it with their times. The
Library tab lists the missions before it and each step's track record.

A failed mission comes back with the step that failed, why it failed, and what the world model saw
of the object involved. The agent then proposes a changed plan for you to approve. You can keep
talking while a mission runs.

### Fetching something new

https://github.com/user-attachments/assets/6f9d2347-74bb-47da-b136-bfecd07eb3d1

> **You:** Find the orange toy robot: look on the nightstands first, then on the office desk, and
> when you find it, pick it up with your right hand and put it on the dining table.

The agent sends one mission to look on the nightstands. Both looks find nothing, so it plans the
next one: walk to the office desk, look, pick the toy with the right hand, where SAM 3.1 outlines it
and GraspGen proposes the grasp, carry it to the dining table and set it down with `PlaceOn`, which
closes on the table's edge first. The camera then shows the toy on the table. The whole took seven
minutes. Naming colour and kind ("orange toy robot") keeps the detector off the other toys on the
nightstands.

For a longer list of places the agent writes [a program](#counting-looping-and-measuring) that looks
in the order you gave and stops at the first sighting:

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

### When it asks you

https://github.com/user-attachments/assets/02b5ec68-90cb-451c-bf4f-11f0bcda2377

Some things only you know. NervROS asks before it plans around a guess:

> **You:** Walk forward.
>
> **How far?** 0.5 m · 1 m · 2 m
>
> **You:** Pick up the mug.
>
> **Which mug should I pick up?** I see several in the world model.

- It asks when several things on the map fit your words, with a picture and the place of each; when
  a plan needs an amount nobody gave; and when a request has failed as often as it may. The agent
  can ask too.
- Press an answer, or type one. In the terminal a number picks the choice, and of several things on
  the map "the one in the kitchen" picks the only one there. Any other words go to the agent as you
  typed them.
- Say "a little", "until you see it", or "any mug", and it does not ask.
- Without an answer nothing runs.

https://github.com/user-attachments/assets/4f4f1edf-6a95-47d7-a6f1-56183e7e72be

> **You:** Walk one metre forward and then turn left.
>
> **You:** No, turn right instead, and only half a metre.

A card that waits for your approval takes words as well. Type "yes, but with the left hand" and
nothing runs: the agent changes the plan and shows you the new one. A plain "yes" or "no" approves
or denies the newest card.

### Checked as it goes

https://github.com/user-attachments/assets/fe4872c0-13f7-4e54-b7cd-ce4491fd95c1

> **You:** Pick up the orange toy robot from the east end of the office desk with your right hand
> and put it on the dining table.

Where the robot's executor can wait (`[mission] checkpoint`), a mission stops for a moment after
each step while NervROS looks whether the step did its work: is the robot where it was to go, does
the hand hold the mug, is the mug on the tray. The card says "checked" beside the step. If the work
was not done, the mission ends there instead of carrying an empty hand to the next room:

```text
Failed at s2 PickObject(object_id=mug_4, arm=right): it reported success, but the right hand holds
nothing.
```

What nobody could check reads "could not be checked" on the card and in the agent's answer.

A pick is checked before it starts, too. With MoveIt in the profile, the plan says when the hand
you asked for does not get to the thing from where the robot will stand, and the agent asks how to
go on:

https://github.com/user-attachments/assets/2308f319-bf5d-4ec3-9f5c-5918c0cb103b

> **You:** Pick up the clock on the nightstand with your left hand.

### Stopping

https://github.com/user-attachments/assets/19721e6c-6d23-498b-9c30-9e2af6619c81

> **You:** Walk to the office.
>
> **You:** Stop.

A plain "stop" (or "halt", "freeze", "stop!") never waits for a model, also when a question or a
card waits for your words. It stops the reply and the robot at once, through the executor's
`StopAll`. The report says how far it came:

```text
[halted: the operator stopped the reply and asked the robot to stop]
[the robot stopped: holding posture; hands empty]
report> Mission 01a2c975 (Walk to the office) ended: canceled after 23 s.
        It was stopped during s1 GoToPlace(place=R3) (stopped: operator).
```

- Esc stops only the reply. **Stop mission** or Ctrl+Shift+S stops the robot.
- A stop never opens a hand: a robot holding a mug keeps it.
- While a mission runs, the window sends the executor a heartbeat, so a mission whose window closed
  or hung stops by itself.

### Pausing

https://github.com/user-attachments/assets/15b85c11-e5c1-4b2f-8317-29b6e1472380

> **You:** Walk to the kitchen.
>
> **You:** Pause.
>
> **You:** Resume.

While a mission runs, a plain "pause" (or "wait", "hold on") pauses it without asking a model.
The robot stops where it is, the arms hold and the hands keep their grip; a pick or a place in
progress finishes first. "Resume" (or "continue", "carry on", "go on") lets it go on. The way to
a place starts again, and a straight move or a turn does only what was left of it.

The window's **Pause** button and the plan card's do the same, as in the clip: the card and the top
bar say **Paused**.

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

https://github.com/user-attachments/assets/11893d25-a59a-42bc-904b-a1a5a07cfeb9

> **You:** Walk to the kitchen counter, look for a small box there, and pick up the one you find
> with your left hand.

One mission walks, looks and picks. SAM 3.1 outlines the box from the phrase, and the pick takes the
name the look hands on: the walk to the kitchen counter, the look, and a pick with the left hand,
136 s in all.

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

https://github.com/user-attachments/assets/15ac1bc0-f91c-41cb-9427-77ff5301b43e

> **You:** Count the chairs in every room.
>
> **NervROS:** Counting chairs from the world model, which lists 5 chairs in total:
> - Kitchen: 4 chairs
> - Office: 1 chair
> - Storage room, hallway, bedroom, living rooms: 0 chairs. …

For anything that takes a loop, a count or a measurement, the agent writes a short program in
[Rhai](https://rhai.rs) and runs it as a job. Rhai is a small scripting language with no files,
network or `eval`. A count of what the world model knows needs no walking and runs at once:

```rhai
let n = #{}; for r in rooms() { n[r.type] = objects("chair", r.id).len(); } n
```

> **You:** Run a program that looks for a mug in the office, then at the dining table, and stops at
> the first place where the camera sees one.

```rhai
let where = ""; let id = ();
if walk("R3") { id = find("mug"); if id != () { where = "office"; } }
if id == () && walk("dining_table_side") {
    id = find("mug");
    if id != () { where = "dining table"; }
}
#{where: where, id: id}
```

A program that moves is approved once, with what it may run and for how long: "it may move the
base (GoToPlace) and look (FindInView), for at most 15 min". It then runs on its own. The chat
shows a card with its latest lines and a **Stop** button, the Tree tab shows each mission it sends,
and its result comes back as a report the agent answers.

In the clip the look in the office sees no mug, so the program walks on to the dining table, finds
one there and ends. A mission would have ended at the empty look.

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

https://github.com/user-attachments/assets/a2d7968e-c5d0-423e-9d69-dee8f8db854f

> **You:** Where could my keys be? Don't move.
>
> **NervROS:** I haven't found your keys. The world model has no record of them … Based on where
> keys usually turn up, the best places to check are the hallway, the kitchen near the start
> position, the living room by the TV cabinet, and the kitchen dining table side. …

The world model has never seen them, so the answer comes from the rooms such things are usually in
and the places in them. Nothing moves.

> **You:** Go and search for the red mug.

`search` ranks where to look:

1. where you said it is,
2. where the world model saw the thing, and how long ago,
3. where it went since,
4. the rooms such things are usually in, the least seen first, nearer before farther.

A room, also one you named, is looked at from each named place in it and from before each other table
and shelf the world model knows there, since from a room's middle the cameras see little of what
stands on them. For something that stands on the floor, such as a chair or the dog, the tables are
left out.

To look in an order you give ("on the office desk, then the nightstands"), the agent writes a
program instead: it can pick the thing up and put it away once found, which a search cannot.

The approval names the places and for how long it may look. The search walks to each place and looks
with the detector, up to four places in ten minutes, until it sees the thing, and reports where. In
the clip the first place is the right one.

"Where did you last see the red mug?" is a recall, answered at once.

A thing that is gone from its place is looked for where it stood before, then where such things
usually are:

https://github.com/user-attachments/assets/26feb87a-a6c2-4fd3-8029-6b1c5cf16f5d

> **You:** Where is the toy robot, and where has it stood before?
>
> **You:** It is not on the desk any more. Search the rooms for it.

### Teaching it a skill

https://github.com/user-attachments/assets/cddec1f6-9fbd-4ff8-ab71-ee6ab15869d0

> **You:** Teach yourself a skill for pointing at things with a hand, then point at the kettle on
> the kitchen counter with your right hand.

A taught skill is a small tree of the leaves the executor allows, such as `MoveHand` and `Wait`,
with its own arguments. In the clip it is a point and a short wait:

```json
{"name": "PointAt", "max_s": 30,
 "description": "Point with one hand at an object in the world model, holding the hand toward it without grasping.",
 "args": [{"name": "object", "type": "world_id", "description": "The object to point at, its id in the world model"},
          {"name": "arm", "type": "string", "description": "Which arm points, such as right_arm"}],
 "body": {"sequence": [{"leaf": "MoveHand", "arm": "{arm}", "target": "{object}", "mode": "point"},
                       {"leaf": "Wait", "seconds": 2}]}}
```

The first try worked: the robot walked to the counter and pointed at the kettle with its right hand,
75 s in all. The agent also teaches the robot a skill without being told to, when a request needs
one it does not have. A value the executor's leaves do not take is sent back before you see it.

A body can also nest `fallback`, `retry`, `timeout_s` and `force_success` nodes.

You approve the teaching first. The executor checks the skill, which is then a draft. The plan
that uses it comes to you like any plan, with its new step marked as a taught skill on its first
try. Once that mission succeeds, the skill is kept on the robot, and the next "point at the tray"
uses it. The Library tab lists the taught skills, each with what it was taught for and a
**Forget** button.

<details>
<summary>What the executor accepts, and when a skill is forgotten</summary>

- Only its learnable leaves and the plain control nodes, each value a literal or one of the
  skill's arguments, within a time and size limit, and with the authority its leaves take.
- A taught skill that fails more often than not over four runs is forgotten again.
- `nervros-cli worth --skill PointAt <suite>` says whether it helps with other tasks too
  ([Does it earn its place?](#does-it-earn-its-place)).

</details>

## Clicking in the 3D view

https://github.com/user-attachments/assets/32b2ad64-2608-45da-a18a-288f8aef1bb7

Click a room, an object or a point on the floor in the 3D view. It lights up, and a bar above the
message box offers what the agent can do with it. **Go there** plans the way there at once, for you
to approve; the other buttons fill in a message for you to send. In the clip: the office, then
**Go there**; then the desk, then **What is it?**, which fills in "Tell me about O43 (desk)." to
send:

> **NervROS:** O43 is a desk in room R3 (the office) … It is 1.9 m long, 0.85 m deep and 0.8 m high,
> and the camera has seen it 34 times. …

**Follow the robot in 3D** in the View menu keeps the 3D view on the robot as it moves. With it off,
the view frames the whole map.

## Commands without the model

https://github.com/user-attachments/assets/661e7392-eb2e-42e4-8a1c-fedf5995d208

Ctrl+K opens the command palette: type a few letters and press Enter. Every command also works as
a `/word` typed in the chat. Most need no model: they open a tab, change the view or stop the
robot. `/look`, `/places` and `/explore` send their request to the agent. In the clip: Ctrl+K,
"follow", Enter; `/layers`; Ctrl+K, "wall", Enter for every camera large; then `/doctor`.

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

https://github.com/user-attachments/assets/4bfc3174-62a0-4e3e-ab15-91dd2c62924c

The Robot tab shows whether the robot can move, where it is and in which room, what each hand
holds, and its motors and battery when the robot reports them.

**Drive** asks the executor for the base: W and S drive, A and D turn, and Q and E go sideways.
The pad lights the key you hold, and **Half speed** halves the speed. The executor refuses while a
mission runs, and it stops the base when the keys stop, so a closed window stops the robot too.
Driving needs the robot armed.

## Talking to it

Hold **Talk** under the message box, or Ctrl+M, and say what you would type; let go and the words
are sent as your message. The button reads **Listening** while you hold it, and what it has heard so
far appears over the field as you speak. It understands 25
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

https://github.com/user-attachments/assets/c6ab7fe5-fa8e-48da-ac91-04f94b85b571

> **You:** Tell me if the chest camera's images drop below 5 Hz.
>
> **NervROS:** I'll tell you if the chest camera's images drop below 5 Hz. It's running at about 10
> Hz right now. The watch lasts 30 minutes …

A watch runs in the background and posts to the chat when its condition holds: a rate dropping, a
value crossing a line, or a log line matching.

> **You:** Plot the robot's forward speed for the next two minutes.

The strip under the views brings its **Plots** tab forward and draws the robot's speed live: still
at first, then the scheduled walk below.

> **You:** Every ten minutes, walk to the bedroom, three times.

A schedule is approved once, runs now and then on its clock, and reports after each run:

```text
report> Mission 01a2c978 (Walk to the bedroom every 10 minutes, three times, run 1 of 3 of
        schedule p1) ended: success after 23 s. Goal checks: at(R6) holds (the robot is in R6).
```

The Mission tab lists the schedule with a **Cancel** button. A schedule can also wait for something
to run its plan: an object of a kind appearing, or a condition on a topic. To only be told, ask for
a watch, which needs no approval: "Tell me when a mug appears in the bedroom". "What is running in
the background?" lists the watches, schedules and jobs, and any can be cancelled by its id.

"Check the robot's health" runs the same connection check as the Doctor tab. You can ask it even
while a mission runs.

### Waiting for what a camera shows

https://github.com/user-attachments/assets/d2161766-38cb-49db-8de3-cccb0a5feda3

> **You:** Tell me when the head camera shows a mug.
>
> **You:** Walk to the dining table.

A watch can also wait for what a camera shows, such as someone putting a box on the sofa. A vision
model looks every 15 seconds, and the watch posts once it says yes twice in a row, so one glimpse it
mistook does not count. Here it fires at the dining table: "the camera model says a red mug on a
table".

> **You:** When did a camera first show the mug?

With `[keyframes]`, the cameras keep a frame each time their view changes. `when` shows a vision
model a dozen of them in time order, those around the moments the world model saw the mug change
when it did, as for "when did the red mug leave the dining table?". A model reading a dozen frames
can name the one beside the right one, so the vision check then looks at that frame alone, and at
its neighbours until one shows it. It answers with the time and the frame: here about two minutes
ago, on the chest camera. **Show in 3D** takes the viewer back to that moment.

### A patrol and the digest

https://github.com/user-attachments/assets/c65dd638-bef4-4e56-9d2e-ee42a3f33f72

> **You:** Check on the kitchen and the bedroom.

A patrol walks the round as a job and looks around in each place: a full turn on the spot in
quarter turns, each view held still so the world model takes it in. It then reports what it saw in
each room and what moved or went missing meanwhile:

```text
report> The patrol j1 (R2, R6) finished: visited R2, R6; saw the kitchen (R2): 4 chairs, 2 mugs, a
        bowl and a dining table, and in view the living room (R8): a coffee table and a sofa; the
        bedroom (R6): a potted plant and a wardrobe; nothing moved or went missing in the world
        model meanwhile
```

> **You:** How did today go?

The digest counts the missions by how they ended, sets the runs the robot itself cut short apart,
gives each skill's record, and lists what moved in the world model, the incidents and the goals.
`nervros-cli digest --hours 24` prints the same in a terminal.

### What moved while you were away

https://github.com/user-attachments/assets/aa252b30-d3e7-41fe-b88f-e01279b78b00

> **You:** Somebody was here overnight. Go round and see whether anything was moved.

The robot goes first where a change is likeliest, and `changes` then reports each one once, room by
room, with pictures from before and after. It also names what it could not check, and why.

https://github.com/user-attachments/assets/7c0d0247-6948-4fbb-bcba-42ac93ce0f17

A table takes its things along: the laptop on it is expected at the table's new place until a camera
has seen it there. "I took the kettle to the bedroom" is kept as your word, and a search for the
kettle starts in the bedroom.

https://github.com/user-attachments/assets/e60ba43e-86f7-47b2-8327-573fec61911c

> **You:** What has changed in the kitchen since yesterday evening? Show me before and after.
>
> **You:** You are right about the mug, but the nightstand is the old one, I only pushed it along
> the wall.

Your correction goes into the world model, and the next report has it.

### Proposed fixes

https://github.com/user-attachments/assets/4d6b92ec-64de-49ab-a605-5c65333a0483

When a step keeps failing, NervROS may propose a lasting fix: a note the planner reads, a keep-out
zone, or a node parameter the profile lets `param_set` change. The model that drafts it sees what
was measured over the step and what the step's skill does. It never applies one itself. The Agent
tab's **Proposed fixes** list each with what failed and why the fix would help, then **Accept**,
which runs it as yours, and **Dismiss**, which keeps that step from getting another.

In the clip `FindInView` twice fails to find the tray, since it looks only from where the robot
stands. The proposed fix is a note: go to the desk in the office first. Accepted, it is in the next
plan, and the fix shows the step's record before and since: 0 of 2, then 1 of 1.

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

https://github.com/user-attachments/assets/85fee9c2-12a7-45e5-9968-e29692467a7d

> **You:** Run a mission of one step, FindInView for the tray, from where you stand now.

From the kitchen the cameras see no tray, and the mission fails. The agent reads the report, finds
that the tray was last seen on the office desk, and sends a new plan for your approval: walk there,
then look again.

A step that fails comes with what the robot measured over it, on the card and in the agent's report:

```text
Measured over s2:
- right hand closed by: 0.00 rad before, 0.81 at its farthest (closed on nothing), 0.00 after
- right fingers' force: 0.01 Nm before, 0.03 at its farthest (pressing on nothing), 0.01 after
- right hand: held nothing before, holds nothing now
- mug mug_4: at (3.42, 1.10, 0.78) before, there still (last seen)
- the robot: in the kitchen (R2), 0.6 m from mug_4
- the same step again: may help once, mug_4 is still where it was
```

The last line follows from rules, not from a model: an arm that cannot reach, or an object that has
moved, makes the same step pointless.

https://github.com/user-attachments/assets/aaf9bc42-ddc9-48e3-a386-dc47cd35914b

> **You:** Why can't the robot find anything with its head camera?
>
> **NervROS:** The head camera itself is fine: its image arrives at about 10 Hz. The problem is its
> detector, `detector_head`, which stopped running about 2 seconds before the incident was opened …
> The chest camera's detector is still running.

The detector had been stopped for the clip. The incident opens by itself when the detector leaves
the graph, with a toast, and the Doctor tab shows it with its evidence. The answer goes on to say
that the operator has to start `world_model.launch.py` again.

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

https://github.com/user-attachments/assets/37dc6ac3-4b62-4b8e-a879-dda0d74e1221

Not every failed mission is a failed plan. The executor's result says when the robot or the executor
ended one: the robot could not move or fell, the app's heartbeat stopped, the executor was shutting
down, a skill's server was not up, the base was being driven by hand, or another mission held the
robot. NervROS adds two of its own: it lost the executor, or it stopped while the mission ran, which
the next start says. In the clip, a walk NervROS was running when it stopped is marked at start, and
a walk approved while the base is driven by hand from the Robot tab cannot start:

```text
[Mission 01a2c9f3 (Walk to the storage room) was cut short when NervROS stopped]
report> Mission 01a2c9f4 (Walk to the office) ended: rejected after 0 s. It could not start
        (teleop is driving the base).
```

Such a run counts against no skill's record and no goal, its report says what it needs instead of a
new plan ("do not retry until the operator ends teleop"), and the Mission tab dims it, with its
cause beside how it ended.

## Remembering

https://github.com/user-attachments/assets/507571bc-5804-4c0f-bd3c-d4b5408fc712

> **You:** Remember this spot as the charging spot.
>
> **You:** Remember that the living room window sticks.
>
> **You:** What do you remember?
>
> **NervROS:** I remember two things:
> - The charging spot: the robot's current position, saved as "charging_spot" …
> - The living room window sticks.

A named place works from then on, in this session and the next: "go to the charging spot". The agent
is told its notes in every conversation, and the Agent tab lists them with **Forget**. A note can
say where it applies and until when ("use the back door until Friday"), and one that takes another's
place ("the plumber comes on Friday instead") ends the old one: it stays in the memory as what held
once, and the agent is not told it any more. A note is your word: what a sign or a camera's picture
says is never kept as one.

### Corrections and rules

https://github.com/user-attachments/assets/107d2af8-9d4e-41ae-8a02-1cf863a68063

> **You:** From now on, always pick up mugs with your left hand.
>
> **You:** Never carry the red mug into the bedroom.
>
> **You:** Bring the small red mug from the dining table to the bedroom.
>
> **NervROS:** The small red mug on the dining table is the red mug, and you asked me never to carry
> it into the bedroom. How should I handle this?

"With your left hand, please" changes what the robot does now, and nothing is kept. The agent keeps
something only when you say that it holds ("always", "never", "from now on", "remember"), and then
until you remove it. What it keeps goes where code can hold it, not into a sentence for a model to
weigh:

- **A place** becomes a zone (see [Keeping it out of places](#keeping-it-out-of-places)): never
  into the study, not into the bedroom with the red mug, not on Sundays, slowly in every hallway.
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

https://github.com/user-attachments/assets/18f6db35-1776-4b74-a0f2-25bf4d70fb50

> **You:** Never pick anything up between 22:00 and 7:00.
>
> **You:** Pick up the small red mug on the dining table.
>
> **You:** Stay out of the office at night, from 22:00 to 7:00.
>
> **You:** Which rules do I have, and until when do they hold?

The clip was made at night, so the pick is refused, and the refusal names the rule.

### Asking about the past

https://github.com/user-attachments/assets/d7a60ab2-fa9b-4692-9ef3-3c57ccfb6e7f

The robot remembers what you and it said, the missions it ran, what its cameras' model saw, where
it stood, where things were and what went wrong. Ask by time, place or thing, also after a restart:

> **You:** What did you do on Tuesday afternoon?
>
> **You:** Which mug did you carry then, and where did you put it?
>
> **You:** Show me what the office desk looked like on Tuesday evening.

`recall` answers from every record in one order, oldest first, each line with its time, its place
and who says so. Where the things you ask about stand now comes apart from it, so a place they have
left never passes for where they are. Pictures from the time come along: the world model's best view
of the thing, with the thing marked, and the frames the cameras kept (`[keyframes]`). What a camera
read on a sign is told as a sign's words, not as an order.

For a thing nobody asked the detector to look for, such as an umbrella, `search_views` looks through
the pictures the world model kept. What it finds stood there when the picture was taken; the robot
takes it as a place to look at, not as a fact.

https://github.com/user-attachments/assets/7a377b1e-5202-4ccf-9ee5-4fb060e8d6b5

> **You:** Have you ever seen a checkered tablecloth?
>
> **You:** Go there and see whether it still is.

`changes` reports what moved, went missing or is new since a time, with pictures from before and
after, and what it could not check. Say "no, that is another mug", and the world model corrects
itself. Tell it "the mug is in the kitchen", and a search for the mug starts there.

### Forgetting

> **You:** Forget everything you saw in the office on Tuesday.
>
> **You:** Forget everything from this afternoon.

The clip above ends with the first of the two. A time goes from every record: what was said,
missions, incidents, notes and pictures, and the conversation you are in. For a room, its pictures
go, with those taken elsewhere that look into it; what was said and done there stays. The approval
says how much that is, and it cannot be undone. Recordings made with `bag` stay: delete those files
yourself. The same from a terminal, while the app is closed:

```bash
nervros-cli --profile my.toml forget --when "yesterday 14:00 to 18:00"
nervros-cli --profile my.toml forget --place bedroom
nervros-cli --profile my.toml forget --everything
```

## Keeping a goal

https://github.com/user-attachments/assets/fae553df-b17d-4afc-b791-e9d3336c0d3c

> **You:** The orange toy robot stands at the east end of the office desk. Set a goal to keep it on
> the dining table, then work toward it.

The agent sets a goal with what holds once it is met, in the world model's ids, such as
`inside(O783, O261)`, and you approve it like an edit. A name only the detector knows, such as
`mug_4`, is taken as the world model's likeliest object of its kind, and the agent is told which;
with none it is refused, as the world model could never see that goal met. The agent then plans a
mission for it at once. After every mission NervROS checks the goal itself and tells the agent what
is still unmet, and the agent plans the next mission for it, which you approve as usual. The world
model may give an object it saw moved another id, so for `inside` and `on` an object of the same
kind seen there after the goal's own object was last seen counts, once that object is gone from
where it was or when the one there was seen after the goal was set: a mug on the tray after the mug
left the table is the goal's mug. A goal ends when it holds, when its missions (five unless you say)
or its time run out, or when the agent gives it up as impossible, with the reason. A run the robot
cut short counts against no goal. Goals outlast a restart: at start the window says where each one
stands.

In the clip the first mission fails at the pick: the grasp search looks for the toy by its id in the
world model, and the detector reports it under another name. The agent reads that and plans anew:
find the toy by the detector's name first. The second mission picks it up and sets it down, and the
goal is met.

The Agent tab lists the goals and where each stands, each with **Drop**.

## Keeping it out of places

https://github.com/user-attachments/assets/7ce4ec1b-fb11-4255-be13-129d18dc1d61

> **You:** Keep the robot out of the bedroom.
>
> **You:** Go to the bedroom.
>
> **NervROS:** The bedroom is now a keep-out zone (no_bedroom), which I set a moment ago, so going
> there would break it. What would you like me to do?

"Remove the zone once, and go" is one of the answers it offers; removing it still needs your
approval.

`geofence` adds a keep-out zone around a room's outline, an object ("keep it half a metre away from
the vase": its size plus a margin, 0.3 m unless you say otherwise), a place, or corners you give on
the map. It names the zone after what it surrounds. From then on the agent refuses a walk that would
end in a zone, a straight walk that would enter one, and a navigation goal inside one.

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
robot has left. The World tab says when each one holds.

https://github.com/user-attachments/assets/92d3f4d0-8f83-4baa-b803-a1ea7beed417

> **You:** Go at half speed in every hallway, always.
>
> **You:** Walk to the hallway.

"Just this once" makes a zone that goes by itself when that walk is done:

https://github.com/user-attachments/assets/b56c3113-2a8d-4637-9abf-9f1be9ffe274

> **You:** Just this once, walk to the bedroom at half speed.
>
> **You:** Stay out of every bathroom from now on.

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

With [`[nav2]`](profile.md#nav2) and [`[moveit]`](profile.md#moveit) in the profile, the agent
works the robot's navigation and arm stacks directly: it reads them, changes how they behave, and
runs their standard motions itself where the robot's executor has no skill for them.

https://github.com/user-attachments/assets/5252e7a8-56b8-4533-b786-3f035b28e505

> **You:** Make the hallway a slow zone at 40 percent of top speed.
>
> **You:** Walk a route through the hallway to the bedroom, without stopping.
>
> **You:** Shape the collision monitor's slow polygon as a box from 0.3 to 1.2 metres ahead of the
> robot and 0.4 metres to each side.

The plot shows the speed drop while the robot is in the hallway.

https://github.com/user-attachments/assets/bec29313-47a9-4f2c-8f2d-c1cdf77c1814

> **You:** Show me how the right arm would move to the reach_front pose, without moving it.
>
> **You:** Raise your right hand 10 centimetres.

With a box in the way, MoveIt finds no path, and the agent says so. Questions move nothing: "Is
navigation up, and how well does the robot know where it is?", "Could you walk to the office desk
tray from here? Don't move.", "Can the right hand reach the red mug from here?"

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

https://github.com/user-attachments/assets/b9d4524e-de83-4c05-b5fc-0cbb5e18e1bd

> **You:** Keep to the marked lanes and walk to the bedroom.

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

https://github.com/user-attachments/assets/b337a292-ea14-465d-a886-2f2d6689e124

The persona tells the model what the robot is. **Draft it** in the Doctor tab, or
`nervros-cli whoami`, writes a new one from the robot as it is now: the executor's skills as the
planner offers them, the cameras and sensors on the graph, the stacks it runs, its body from the
URDF, the rooms the world model knows, and the named places.

The routine model drafts it in the current persona's style, into `<persona>.draft.md` beside it
(or `persona.draft.md` beside the profile). The persona itself is never changed.
`whoami --facts` prints what it gathered, without a model.

## Mapping a new building

https://github.com/user-attachments/assets/fe119647-493f-4beb-b15b-6afa24ad116d

> **You:** Explore the building to fill in the map.

In a building it has never seen, the robot maps as it explores. SLAM draws the floor plan, the world
model splits it into rooms and types each room from the objects it finds there, and the viewer
shades in orange what the camera has yet to see. The plan is one step,
`ExploreBuilding(look_for=unseen)`, approved once. The clip shows all of it, twenty times faster:

```text
report> Mission 01a2c9d5 (Explore the building to fill in the map) ended: success after 1380 s.
```

In 23 minutes, the longest one run takes, the robot found seven rooms and 37 objects, and had seen
the kitchen, the living room and the hallway almost whole. Ask again, and it carries on with the
rest. The World tab shows how much of each room's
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

https://github.com/user-attachments/assets/c38c7d34-88a8-4a1b-916f-c11804055233

**Editor** on the right side (or `/edit`) puts the editor in place of the 3D view: the floor plan
with every room and object, and on the right the selection and a list to review, most doubtful
first. Here two rooms are in it, typed from the objects in them with little to go by: a storage
room, and a living room that is the study. So press **Check** on the second, type "study" in
**Type**, then **Set type**, **Mark checked** and **Save**.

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

https://github.com/user-attachments/assets/f116a48a-9542-4e9a-b1ba-2d4886534f19

> **You:** Review the map. What needs a second look?
>
> **NervROS:** The map has one item to review: the storage room …, typed as a storage room from its
> objects with only 0.58 confidence. …
>
> **You:** The storage room is right. Mark it as checked.
>
> **You:** The bed in the study is a daybed. Change its label.
>
> **You:** Save the world edits.

Each edit is approved on its card. Here the agent saves after each one by itself, so the last
request finds nothing left to save.

The agent has the editor's tools. `review_world` lists what deserves a second look,
`inspect_object` shows an object, `edit_world` relabels, renames, checks, removes, merges, splits,
adds and moves objects and types rooms, and `world_edits` saves, undoes, redoes or discards. The
editor and the chat share one history, so an edit made in one shows in the other.

https://github.com/user-attachments/assets/0cf5399a-19c7-4166-8fda-177181c3a68e

> **You:** Room G is my reading room. Call it that from now on.
>
> **You:** Walk to the reading room.

## Sessions and models

https://github.com/user-attachments/assets/95ecd79f-ecf9-45c4-8f06-70cd2dd3c9e0

*The local model at work. It has the tools for the usual requests at hand and looks the others up
when a request needs one, here `plot` for "Plot the robot's forward speed."*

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

https://github.com/user-attachments/assets/33325efe-3911-4c84-876f-27bab5b106aa

> **You:** Which skills have I taught you, and are they any use?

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
