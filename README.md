# grasplan

Documentation can be found under: https://grasplan-documentation.readthedocs.io/en/latest/

Open-set grasp fallback
-----------------------

The pick action uses the configured Grasplan planner for objects present in
that planner's object catalog. If the object class is not in the catalog, the
goal is forwarded to an AnyGrasp server using the same `PickObjectAction`
interface. A failed Grasplan attempt for a known object is final and does not
trigger the fallback, unless `known_pick_open_set_fallback` is on (see below).

`known_pick_open_set_fallback` (default `false`, careful, read per goal): a known object whose stored grasps were all
refused in planning (MTC ended with "none of the N grasps could be planned") before any stage of a pick solution ran in
the goal (the goal-scoped latch of the MTC executor, set before every gripper command and pick motion) gets one second
try in the same goal with the open-set path above: the grasp view, a `GenerateGrasps` goal on the server's known-target
action (`anygrasp_generate_known_action_name`, default the generate action's name + `_known_target`: the server takes
exactly that pose selector entry as its target, segments the image in that entry's box and leaves the entry as it is; a
server without that action gets no second try), and the measured box as the planning object. The grasp finder's object
is picked only when all 8 corners of its measured box lie inside the known entry's box grown by
`known_pick_fallback_target_margin` (default `0.03` m) per side, in the frame of that box; the log says how far the
measured box reaches beyond the known one along each axis. A check of position and extent (a measured box that took in a
neighbour, a wall or the table spills out), not an identity proof: an object wholly inside that volume passes; a box measured around only part of the object can still spill out and be refused. The status text names both attempts. An object attached by the second try is noted in
`~open_set_fallback_held`, so the place and insert nodes handle it as an open-set object; a normal pick clears it. With
the flag off nothing of this runs and no parameter is written.

For the handcoded planner, known classes are the keys below the
`handcoded_grasp_planner_transforms` parameter. Numeric instance suffixes are
ignored, so (for example) `relay_3` is checked as class `relay`. The fallback
forwards the original object text unchanged.

An optional second grasp list per class, `handcoded_grasp_planner_extra_transforms` (same format), is used only with
`extra_grasp_sets` (default `false`, careful, read on every pick), and only after the whole pick with the stored grasps
(the single plan and the old way) failed in planning: then its grasps go through the same pipeline, with the
ids after the stored ones (`grasp_32` ... for 32 stored grasps). A pick the stored grasps can do never sees them; once
they are exhausted an extra grasp may run, also on an object the extras were not made for (for example a standing
can). The failure text of a pick that tried both is the one of the extras. Extras never make a class known. The arm may
already stand at its pre-pick pose (the untangle poses and the start move of the old way), as the stored grasps did;
any pick stage of the goal that ran rules the extras out: any gripper command of a pick solution (its pre-open too,
also when it fails; a single plan sends it before its untangle legs) and any arm motion from the move to the pregrasp
on; so do a detour after a refused pick and a cancel. The gripper opening before planning is no pick stage. Without
MTC (`use_mtc` false, MoveIt's pickup) only the planning and IK failure codes MoveIt reports let them run; that
path is not tested with extras.

The fallback is configured by these private parameters on `pick_object_node`:

- `anygrasp_action_name` (default `/mobipick/grasp_object`)
- `anygrasp_generate_action_name` (default `/mobipick/generate_grasps`)
- `anygrasp_handles_execution` (default `false`): when `false`, AnyGrasp only generates candidates and Grasplan executes them through MoveIt; set it to `true` to retain AnyGrasp-owned execution
- `anygrasp_server_timeout` (default `2.0` seconds)
- `anygrasp_result_timeout` (default `300.0` seconds; `0` waits indefinitely)
- `anygrasp_view_service` (default `/mobipick/grasp_view`): a `grasplan/ViewObject` service that moves the
  camera to a view of the object suited to AnyGrasp (sampled around its committed pose, the whole object within the
  depth range); when it is unavailable or fails (e.g. no committed pose: perceive the object first) the pick fails
- `anygrasp_named_view_fallback` (default `false`): `true` restores the old fallback to `anygrasp_arm_pose`
  (default `anygrasp`, an SRDF arm pose) when the view service is unavailable or fails
- `open_set_pick_start_pose` (default `transport`): after the grasp view, open-set picks move the arm to this SRDF
  pose (guarded named move) and plan the grasp from there instead of from the view; empty plans from the view
- `open_set_low_object_max_height` (default `0.05` m) and `open_set_small_object_max_footprint` (default `0.06` m, `0`
  = off): an object lower than the first, or with both horizontal sides below the second, is grasped from the top
  only: grasps more than `open_set_low_object_max_tilt_deg` (default `10`, `0` = rule off) off vertical are dropped,
  the others lowered to the fingertip clearance (`open_set_low_object_sink`, default `true`), else the top-down grasps
- `open_set_grasp_funnel_markers` (default `false`, read once per pick; debug output, no behaviour change): after each
  open-set filter step the surviving grasps are published as arrows on the latched MarkerArray `~grasp_funnel`, one
  namespace per step in this order: `candidates`, `low_object_kept`, `clearance_kept`, `ik_reachable` (an IK solution,
  also one in collision only), `cable_pass` (cable guard on: the leading grasps of `offered` that the cable ranking
  predicts to pass; MTC tries them first), `offered` (every grasp handed to MTC, at most
  `external_grasp_max_attempts`: the `cable_pass` ones, then the held-back rest, tried only after all of those failed),
  `topdown_fallback` (when used), `executed` (the grasp MTC ran), with a count label per step above the object
  (namespace `funnel_counts`). `cable_pass` ranks, it removes nothing, so `offered` can hold more grasps; the steps
  with their counts and grasp ids go as JSON to the latched `~grasp_funnel_summary` (std_msgs/String). The retry
  from the start pose is not shown
- `open_set_box_padding` (default `0.0` m = off): taken off every side of the externally detected target box (each
  side shorter by twice the value, at least 5 mm, centre kept) before it goes into the planning scene and the grasp
  geometry; the open-set detector pads every side of the box it reports, so an open fingertip right beside the object
  would already be inside it
- `open_set_align_jaw_to_box` (default `false`): a near-vertical open-set grasp whose jaw is more than 15 deg off
  both horizontal axes of the target box (a jaw across the box diagonal pinches two edges and the object slides out in
  the lift) gets a copy turned about its approach onto the nearest box axis whose side fits the open gripper (1 cm
  clearance per side) and moved along its jaw so the jaw's midline passes through the box centre, offered right before
  the original; round boxes are left alone
- `open_set_align_jaw_narrowest_side` (default `false`, with `open_set_align_jaw_to_box`): the first turned copy closes
  across the narrowest horizontal side of the target box that fits the open gripper instead of the nearest one, also
  for a grasp that already closes across a wider side; the nearest-side copy, when it is another side, comes second,
  then the original. Every grasp that then closes across that narrowest side, copy or original, is tried before all
  the others (each group in its quality order); the cable ranking still puts the grasps predicted to pass the cable
  guard first. It uses the detected box and the gripper's open distance only
- `open_set_strip_reported_padding` (default `false`): take off the padding the detection itself reports
  (`DetectedObject.box_padding`) instead of `open_set_box_padding`, so the value always matches the detector that
  produced the box; a detection that reports none (0) falls back to `open_set_box_padding`
- `open_set_complete_one_sided_boxes` (default `true`): a standing box at least 1.5x taller than wide whose side along
  the line of sight from `open_set_camera_frame` is the shorter one (one view sees only the front of a can) gets its
  full depth behind the visible face, in the planning scene and for grasping
- `max_box_sink_into_support` (default `0.09` m, `0` = off): a perceived box whose bottom is deeper than this inside
  its support is left out of the planning scene as implausible (a false detection); the object being picked stays
- `lift_sunk_target_to_support` (default `false`): a closed-set pick target whose box bottom reaches into its
  support (a pose estimate a few mm too low) is raised whole until its bottom is 1 mm above the support top, so its
  grasps and its planning scene box start from where it stands; a lift of at most `lift_sunk_target_max` (default
  `0.03` m) including the 1 mm clearance (a sink of up to 29 mm), a deeper one stays as perceived and is reported. Never lowers; tilted, floating and open-set targets are left as
  they are. Acts only with `clamp_object_boxes_to_support` on (it needs the support boxes). It changes where the
  gripper goes: the release at a place or insert is up to the lift lower than before
- `drop_boxes_overlapping_target` (default `0.2`, `0` = off): a perceived box that shares at least this fraction of
  the smaller volume with the open-set target is left out of the planning scene (a false detection on the target)
- `drop_unknown_copy_of_target` (default `false`, careful): for a closed-set pick, a pose selector entry whose class
  has no stored grasps and that may be the target itself, stored a second time by the search for unknown objects, is
  left out of the planning scene for this pick: each centre lies inside the other box, the boxes share at least half
  of the smaller volume and their volumes are within a factor two. Such a copy otherwise blocks every lift (the held
  object starts inside it). The entry stays out of the planning scene until the next goal builds the scene from the
  pose selector again (as the open-set path does with boxes on its target), whatever the end of this goal; the pose
  selector keeps it, and a successful pick says it was left out. Meanwhile named arm moves have no box for the part of
  a wrongly judged distinct object outside the target's box. A heuristic: geometry cannot prove
  that two boxes are one object, and the node knows no container classes, so distinct contents filling most of a
  known box can be taken for a copy of it

On `place_object_node` and `insert_object_node` (with `disentangle_required`): an object picked open-set (its class is
not in the pick node's catalog `pick_grasp_catalog_param`, default
`/mobipick/pick_object_node/handcoded_grasp_planner_transforms`) skips the `poses_to_go_before_place` /
`poses_to_go_before_insert` untangle detour and moves to `open_set_place_start_pose` (default `transport`, empty = no
move) instead; `open_set_skip_untangle_detour: false` keeps the detour for every object.
- `external_grasp_ik_prefilter` (default `true`): before planning, drop AnyGrasp grasps whose grasp pose has no
  IK solution (`compute_ik`, 0.1 s each, no collision check); `external_grasp_max_attempts` (default `12`, `0` =
  all): then offer only the best N to the planner. A standing Pringles can once cost ~2 min of MTC on 50 grasps.
  The log gives the time of the pre-filter and of every batch.
- `anygrasp_use_gripper_width` (default `false`): when disabled, unknown
  objects use the fully closed `gripper_close` posture. When enabled, each
  AnyGrasp candidate's predicted jaw width is used instead.
- `anygrasp_gripper_width_offset` (default `0.0` metres): added to predicted
  widths when width control is enabled; use a small negative value to close
  farther. The result is clamped between `gripper_close` and `gripper_open`.
- `anygrasp_gripper_max_effort` (default `-1.0`): non-negative values override
  the grasp posture's effort limit for unknown objects. Negative values retain
  `gripper_joint_efforts`. Units and torque/force interpretation depend on the
  configured gripper controller.

With the Grasplan pick server and AnyGrasp server running, exercise the
fallback with an object description that is absent from the active planner's
catalog:

```bash
rosrun grasplan open_set_pick_obj_test_action_client "red mug"
```


pre-commit Formatting Checks
----------------------------

This repo has a [pre-commit](https://pre-commit.com/) check that runs in CI.
You can use this locally and set it up to run automatically before you commit
something. To install, use pip:

```bash
pip3 install --user pre-commit
```

To run over all the files in the repo manually:

```bash
pre-commit run -a
```

To run pre-commit automatically before committing in the local repo, install the git hooks:

```bash
pre-commit install
```

## Push aside (grasplan `push_aside`)

### What it does
The arm pushes one object along its table with the fingers of the open gripper, on purpose and slowly, to uncover what it hides
(`reveal`) or to move it out of the way (`reposition`). The skill chooses the push from what the robot knows: the object's
box, the table top, the other objects and the camera position. It plans the whole motion as one task (approach, down, forward
to the contact, push, back, up), checks it against the planning scene and the table edge before anything moves, executes it at
a capped speed (0.03 m/s, never above 0.05) and retreats.

The skill does not judge its own result. The caller looks at the scene before and after and compares (see "How to read a result").

### Switching it on
The skill is off in code. It runs only when the node parameter `~push_aside_enabled` is true. Off, every goal is refused with
the reason "push-aside is switched off".

| Flag (ROS parameter, off in code) | Class | Meaning |
| --- | --- | --- |
| `push_aside_enabled` | careful | allows the push action: a new arm motion with deliberate contact |
| `push_reachability_ranking` (launch argument; it starts the reachability map node and names its service in `~push_reach_service`) | careful | ranks the push candidates by the arm's reachability along the push (see "How the push is chosen") |

"careful" means: test it with the real robot only with the emergency stop in hand, one supervised run at a time. Pushing with
contact to neighbouring objects is not part of this version and has no flag. Real-robot status: no real-robot run has been done.

### How to call it
Action `PushObject` (action name `push_object`, namespaced like the other grasplan actions). The server is hosted by the pick node, which must run with `~use_mtc`; the parameter `~push_aside_enabled` is read on that node. A pick and a push never run together: the second goal is refused. The goal names an object known
to the pose selector; observe the scene first, the server fills the planning scene from the pose selector like a pick does.

- `object_id`: the object (`<class>_<instance id>`)
- `purpose`: `reveal` (default) or `reposition`
- `distance`: metres, 0 = chosen by the server; `reposition` needs a distance and a direction
- `direction_hint`: preferred direction in the planning frame, zero = chosen by the server
- `view_point`: the camera position of the observation, in the map frame for direct callers. Without it every push is refused (`reposition` too), because what the object hides cannot be told, unless the goal sets `allow_unknown_space`.
- `allow_unknown_space`: treat the space the observer cannot see behind the object as free.
- `allow_side_collisions`: always refused in this version.

Cancelling the goal stops the arm and plans the way back once; that way back cannot be cancelled by the same request. Before the way back is planned the skill waits until the arm joints stand still (at most 3 s), because the arm keeps moving for up to about a second after a stop; the way back starts from where the arm really is. If the arm is not still in time, no way back is started, the arm may still move, and the reason says so. Before every arm motion the skill also checks that the first point of the path is close to where the arm is (the controller's start tolerance); if not, nothing is sent and the reason names the joint and the difference. Tested once in the simulation (see "Before the push"): the stop and the way back worked. The box ran on about 2 cm after the stop request (simulator measurement: about half is the arm slowing down over half a second, the other half is a delay of about a third of a second before it starts to slow, and why it keeps its speed for that time is not yet known; it does not carry over to the real robot). How to stop a push from a script: cancel the goal. In the simulator a cancel of the action goal, and `cancel_manipulation()` of the Robot API from a second thread, each ended the push (the box moved 1.3 cm and 0.8 cm in the 3 s after the stop). A Ctrl+C (SIGINT) to the Python process that called `push_aside` did not stop the push: the arm went on (the box moved 8.4 cm in the 3 s after the signal), and the call returned only about 70 s later. One trial per way, in the simulator only.

From Python, use the Robot API: `robot.arm.push_aside(object_id, purpose='reveal')` (for the Mobipick: package `mobipick_api`). It observes, pushes,
observes again, classifies and stores the measured pose.

### How the push is chosen
Candidate directions around the object are ranked: the push must end well inside the table (a circle that holds the object however it turns keeps the edge margin
inside the table at every step; an object that already stands nearer to an edge may only be pushed in directions that
increase its distance to every such edge), keep clear of other objects, and, for `reveal`, uncover
the hidden area behind the object. The push length for `reveal` comes from the object's width across the view ray plus 3 cm; a push is at most 0.25 m by default (`~push_max_distance`) and never more than 0.30 m, and the edge margin is 0.05 m by default (`~push_edge_margin`, at least 0.04 m). The edge rule usually cuts the reveal length, so one push uncovers only the side of the hidden area that the object moves away from (see "Limits"). Contact height: only the fingertips touch the object. The part of the gripper above the fingertip (the inner knuckle) does not reach lower than the fingertip, but it is thicker along the push direction, so beside the wall of a tall object it would arrive first and stop the motion. The tool therefore never stands lower than 0.025 m below the top of the object (the parameter push_clear_height, 0.01 to 0.030 m). The contact point is raised to that height (never lower than the old default height for objects up to 5 cm tall, which are unchanged). A tall object whose raised contact would be above half of its depth along the push is refused with the text "would tip over: the gripper has to stand near the top to clear it", because pushing it that high could topple it. The planned contact point is where the first fingertip point touches, also on a slanted side; where another gripper part would still enter the wall, planning fails and the goal is refused.

With the launch argument `push_reachability_ranking` (off by default) the skill also asks the reachability map of the arm (package `arm_reachability`; its node loads a map built beforehand and never builds one during a run) about the straight line the tool would really drive. A line that no sampled arm pose reaches is left out; for the others the lowest comfort value along the line is one term of the ranking score, beside the distance from other objects, the push length and the purpose. The option needs `push_aside_enabled`, and the node only loads a map: build it beforehand (see the `arm_reachability` README), or the node ends with an error. Two limits: only the line from the approach point to the end of the push is scored (not the hover, the way up or the way back), and a line is left out when no sampled pose was found for it, which does not prove it unreachable. Without a named service, or when the service is missing or fails, the push is planned without it (every line ranks the same) and the result field `reachability` says "reachability not used in the ranking" and why.

### How to read a result
The action returns only: `NO_FEASIBLE_PUSH`, `INSUFFICIENT_PERCEPTION`, `EXECUTION_FAILURE` or `EXECUTED_UNVERIFIED` (the arm moved and
nothing is known about the object). The Robot API observes again and turns that into one of seven outcomes:

| Outcome | Meaning |
| --- | --- |
| `SUCCESS` | found again, moved along the direction by at least 80 % of the intended length |
| `PARTIAL_SUCCESS` | found again, moved at least 2 cm but less than 80 % |
| `NO_DISPLACEMENT` | found again, moved less than 2 cm |
| `NO_FEASIBLE_PUSH` | no push passed the checks; the arm touched nothing |
| `INSUFFICIENT_PERCEPTION` | object, table or view unknown; the object was not touched (a second look after the two fixed moves may have moved the arm) |
| `EXECUTION_FAILURE` | the motion did not finish (controller error, protective stop, watchdog, cancel), the object left its table, or nothing moved at all (switched off, a pick running, no MTC, bad arguments); the field `contact_made` tells whether the object was touched; `contact_made` false does not mean the arm did not move (the two fixed moves before the push may have moved it) |
| `VERIFICATION_FAILURE` | the motion finished but the object was not found again, or found twice. The look after the push searches only near the expected end pose, so this also means "the object may be elsewhere on the table" (for example when it did not stand where the push expected it), not only "touched and lost" |

Every result carries a plain-language `reason`, the intended and the measured displacement, whether the table edge margin was violated and whether it was checked, and the objects
that became visible. The stored entry of the object is removed only when the push was stopped or the arm state is unknown, or the object was not found again; observe again before the next goal. After a failure with contact where the object is found again, the measured pose is stored.

### Before the push: the two fixed moves and the object's own map cells
Order of a goal: the refusal checks, then the object goes into the planning scene and the camera position is fixed once in the
map frame. A first geometric check follows (free the object's own cells, read the map, test the candidates): if no push is
possible, the goal is refused here and **the arm has not moved at all**. Otherwise the arm makes the same two fixed moves
away from the box that a pick of a known object makes first (fixed named poses, the same for any object, run through the pick's own guarded named moves). Without them the way from the
look pose to the point above the box was refused by the arm's motion guard. After the second move the object's cells are freed again, the map is read
again and the candidates are tested again; this second test decides, against the occupied points of both map reads together
(a cell seen at the look and freed by the sensor's rays during the moves still blocks a push). Then the motion is planned.
If the moves are not used on this robot or in this mode, the push makes no detour and a refusal by the motion guard is reported as it is.

The object's own cells are freed because the object, attached to the gripper for planning, would otherwise stand in its own
cells and the push would stop at zero distance. Only the cells inside the object's box as measured (no padding) are freed,
before the first map read, and again after the moves (twice when the arm makes the moves, once otherwise); clutter one cell (2.5 cm) or more beyond the surface stays. Freed cells fill again with the next observation
in which the object is no longer there.

What follows from this:
- A refusal between the moves and the push has `contact_made` false although the arm moved. `contact_made` false does not mean
  "no arm motion": a refusal after the first move has started ends with where the arm stands (the last pose, or the place a failed move left it). The checks and the first geometric test come before any arm motion; a refusal there means the arm did not move.
- Each move is checked: a failure, a refusal by the guard or an exception stops the goal, names the pose, and nothing more is freed or
  planned. A stop request is seen before the first move, between the moves and after the second. A running named move
  is a blocking call that a stop request does not interrupt (as in every pick); on the real robot the emergency stop is the
  stop for it.
- The place the object may be in is written also when the way back failed and the arm stands at the contact: the old box is
  known to be wrong, and the written box covers the gripper (the reason says so). It is not written when the arm may still
  move.
- The detour has no flag of its own: it exists only inside the push skill, which is off in code.
- After a stop, the arm is waited for until its joints stand still, then the tool position is read (at or after that time) for the
  travel and for the way back; a position that is older is not used (the travel is then unknown and no way back is started).
- Tested in the simulation, a single box alone on the table, each a check and not one of the counted trials. A push to the end: SUCCESS (the box
  moved 0.138 m of 0.152 m planned, the box stayed on its table; it was the only object on that table), with both fixed moves and every stage
  accepted by the planner's cable guard. A push cancelled after 3 cm of box movement: the report was EXECUTION_FAILURE, stopped on request, with contact; the way back
  ran (the tool ended 0.05 m behind the contact point and 0.15 m higher), the way back did not move the box, the scene was restored, no protective stop. One bar was missed
  by 1.4 mm: the box moved 0.0514 m, the bar was at most 0.05 m. The report text names no place for the box in this case; the place is in the planning scene and contains the box's true footprint.
  The series of scenes that followed is summed up in "How it is tested".

### Limits
- Tall objects that would tip when pushed at the height the gripper needs are refused (see the contact height above); short objects are unchanged.
- An object less than 0.14 m deep along the view cannot be uncovered behind: the fingers would reach into the hidden area. Refused. (This follows from the design; no simulation run pushed such a small object.)
- One push uncovers only one side of what the object hides. On a 0.80 m table the edge rule let the box move 0.152 m, while uncovering its whole shadow needed about 0.336 m. With no other objects around, the two opposite directions score equal to within 0.001, so which side gets uncovered is decided by small differences. If the wanted object is not in the list after a `SUCCESS`, look again, then push the other way.
- `VERIFICATION_FAILURE` does not tell "the object did not follow" from "the object is lost": a box standing 0.15 to 0.25 m away from where the push expected it was answered `VERIFICATION_FAILURE` every time.
- Near a table edge the reachability map scored the candidate lines as reachable, yet every feasible direction failed in motion planning (no IK above the approach, the push too short, or the cable guard): `NO_FEASIBLE_PUSH`.
- The table edge rule is strict and never relaxed: near an edge it often leaves no feasible push.
- Unseen low clutter is read from the octomap only. Where the sensor configuration masks the cloud near collision objects (10 cm on
  one robot configuration) nothing lower than that is seen. A depth-picture source for this: not yet built.
- On the way back after a stop in mid-push the gripper may touch the pushed object again (only the object, at push speed). The box ran on about 2 cm after a stop in the simulator; on the real robot that number is not known.
- No force limit and no preview of the push: not yet built.
- Switched off = push goals are refused; a direct call of the Robot API (`arm.push_aside`) still makes the first look (the arm moves to its look pose) before the skill refuses, because the readiness check asks only whether the push action server is there. The answer is then `EXECUTION_FAILURE`.
- The table and the camera position are taken as given.

### How it is tested
- Geometry, outcome classification and motion planning are pure functions with unit tests (`src/grasplan/test/test_push_aside_geometry.py`,
  `test_push_aside_skill.py`, `test_push_aside_motion.py`), offline, no ROS master needed. A mutation test record for the skill: not yet.
- Simulation, single pushes: box alone, to the end and cancelled after 3 cm; the cancel run met five of six bars (the box's travel missed by 1.4 mm).
- Simulation, a series of scenes (a test bench outside this package that calls the Robot API directly, without the language planner; ground truth from the simulator):
  - box alone: `SUCCESS` 5 of 5, with and without the reachability ranking;
  - box hiding an object behind it: revealed 5 of 5, with and without the ranking;
  - one object beside the box: the push went the free way 3 of 3; boxed in by other objects: `NO_FEASIBLE_PUSH` 3 of 3, as wanted;
  - box near a table edge: `NO_FEASIBLE_PUSH` 3 of 3 (failed: no feasible line could be planned; the edge margin held);
  - box shifted 0.15 m or 0.25 m away from where the push expected it: `VERIFICATION_FAILURE` 6 of 6 in two sets (failed: the wanted answer was `NO_DISPLACEMENT` or `PARTIAL_SUCCESS`);
  - a small object hidden off-centre behind the box: not revealed in 5 of 5 (`SUCCESS`, but the push uncovered the other side), and a known object found by a look after the push in 2 of 4 (failed; one push uncovers one side);
  - stopping a push: a goal cancel and a thread cancel stopped it, a Ctrl+C to the calling process did not (one trial each).
  Scenes with several hidden objects were not built: no hidden spot with enough clearance existed for the objects used.
- Real robot: not yet.
