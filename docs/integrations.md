# Integrations

NervROS works with the ROS stacks a robot runs, Nav2 and MoveIt today, through integrations: one
module each under `crates/nervros-core/src/integrations/`, switched on by its profile section
(`[nav2]`, `[moveit]`; see [the profile](profile.md)). Nothing outside that directory names a
stack, so a robot that runs Nav2 and MoveIt needs a profile, not code, and another stack can be
added the same way.

An integration gives the agent four things:

- **Tools** for reads and for changes to how the stack behaves, called over ROS directly: Nav2's
  `nav_status`, `nav_check`, `collision_monitor` and `nav_admin`, the zones' `geofence`; MoveIt's
  `arm_status`, `arm_check`, `scene` and `arm_settings`.
- **A status line** with the operator's message whenever it has changed, so the model knows what the
  stack is doing before it is asked.
- **Native steps**: standard motions NervROS runs itself as mission steps (below).
- **Stop**: the Stop button and `stop` cancel every goal the integration sent; MoveIt is also told
  to stop any trajectory it runs. Hands keep their grip.

## What changes the robot's behaviour asks first

| Free | Asks the operator (may be allowed for the session) | Always asks |
|---|---|---|
| Adding a slow zone or a keep-out zone, slowing one down | Removing a slow zone, raising its speed | Removing a keep-out zone |
| The collision monitor or a polygon on, a polygon grown | The monitor or a polygon off, a polygon shrunk | |
| Adding a scene obstacle, slowing the arms | Removing an obstacle, attaching or detaching an object, clearing the octomap or the costmaps, raising the arms' speed, another planner | |

Localization, the navigation servers' lifecycle and maps (`nav_admin`) ask, and none runs during a
mission. No read disturbs a motion: a path check is refused while Nav2 is on its way, since a
`ComputePathToPose` request cuts into the navigator's own, and arm previews use MoveIt's plan
service, never its move action. NervROS reshapes only the collision polygons the robot hands it,
beside the robot's own fixed stop polygon.

## Native steps

A mission may hold steps NervROS runs itself beside the robot executor's skills:

| Stack | Steps |
|---|---|
| Nav2 | `GoToPose`, `GoToTarget` (with a world model), `WalkRoute` (through places without stopping), `WalkGraph` (along the route graph, with `route_server`), `TurnInPlace`, `WalkStraight` (forward or back), `Wait`, `Follow` (behind a person or a thing that moves), `Dock` and `Undock` (with `[nav2] docking`) |
| MoveIt | `ArmTo` (a named or remembered pose), `HandTo` (just above an object, or a point), `HandLine` (a short straight hand move), `Grip` (a hand's named state) |

They take the names an executor's skills would. A skill of the same name in the executor's catalog
is used instead: on the G1 the executor walks, turns and moves the arms itself, and NervROS runs
only routes, walks along the route graph, following, waits and straight hand moves. While the
executor's catalog cannot be read, no step runs as a native one, since none can be told from the
executor's own. A robot with no executor at all plans with native steps only.

A composite executor (`mission/composite.rs`) stands between the missions and the robot's
executor, so planning, approval, the plan checks, the ledger, track records and goal checks work as
they do for executor skills:

- The catalog is the executor's with the native steps it lacks. A plan of executor steps only goes
  to the executor unchanged, tree and hash.
- A mixed plan runs stretch by stretch: each run of executor steps is a mission of its own on the
  executor, with what earlier steps handed on filled in; each native step runs here with its
  timeout and retries. The operator approves the whole plan once.
- Stop ends a native step as cancelled and its goal with it, and calls the executor's `StopAll`.
  Pause stops the way to a place, a route, a turn or a straight move and sends what was left once
  resumed; an arm move finishes first, as a pick does; a wait does not count down while paused, and
  a robot that follows something stands and keeps looking at it.
- The plan check holds native steps to their catalog entries (enums, number ranges, `x;y;yaw`) and
  refuses one whose action server is not running. Routes are checked against keep-out zones.

On a robot whose executor holds the arms, an arm step borrows them through the executor's
`LendResources` (`[mission] lend`) and gives them back after it, also when the step is cut short.
The executor refuses while a mission runs or the base is driven by hand, and takes the arms back on
`StopAll`, when NervROS's heartbeat stops, or when the time it lent them for runs out. A hand that
holds something keeps its arm held. A step that moves the base borrows that too, and asks for it
again every 30 s while it runs, since the executor may lend it for less time than a long walk takes.

### Following

`Follow` takes its target from a TF frame of that name, when there is one, and otherwise asks the
world model to keep it in sight ([`[world] track`](profile.md#world)): words such as `person`, or an
object's id. Nav2's own following server drives straight at its target, forward only, and refuses to
check for collisions, so NervROS does not use it. It remembers where the target went and sends Nav2
ordinary walks to the point of that trail the set distance behind it, a new one as the target moves
on. Where the target walked is free floor and leads round corners, and costmaps, zones and speed
limits hold as on any other walk:

- a target that stands is waited for, and one that comes closer is not walked round;
- one that goes into a keep-out zone is waited for outside it;
- one out of sight is looked for along its trail, for `follow.lost_s`. When the robot does not have
  the place where it was last seen in view, it first goes to where it does, at the distance asked or
  as near as the last corner makes it, and watches from there for 3 s. Then it goes up to that place,
  or the last point of the trail where Nav2's costmap lets it stand, and turns round once, and again
  every 15 s. The costmap is asked again every 2 s, and the robot walks on with what is free: until
  the target has left, it marks the place where it was last seen itself;
- one that stood when it was last seen is never walked up to, since it is likely still there.

If NervROS dies with a native goal open, [`nervros_watchdog`](../ros/nervros_watchdog/README.md)
on the robot cancels it: NervROS sends its open goals on `[ros] open_goals` twice a second while
any is open, and the watchdog cancels each by id once they stop coming.

## Adding a stack

1. A module beside `nav2.rs` and `moveit.rs` with a config struct for its profile section, added
   to `Profile` and documented in [the profile](profile.md).
2. A type implementing `Integration`: `id`, `tools`, `status`, `stop`, and if it draws or runs
   motions, `attach` and `natives`. Start it in `Integrations::start` when its section is there,
   and add what it finds on the graph to `discover` for `nervros-cli doctor`.
3. Its tools follow the rules above: `assess` says what a call changes, with `Risk::WorldEdit` for
   a change that loosens what keeps the robot safe and `always_asks` for one never allowed for the
   session.
4. Its native steps implement `NativeSkill`: a catalog entry, the actions it needs on the graph,
   and `run`, which sends goals through `run_goal` so Stop, Pause, the watchdog and timeouts reach
   them.
