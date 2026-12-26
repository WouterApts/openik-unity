# Core reference

This page describes the OpenIK components, editor tools, and scripting API.
To set up your first chain, read [Getting started](getting-started.md). For character leg grounding and aiming setups, read the [Humanoid guide](humanoid-guide.md).

## Solvers

A solver turns the joints of a chain until the last joint, the *end effector*, reaches a target.
Joint limits always take priority, so a limited chain can stop short of its target.

### Choose a solver

| Component | Solves | Sliders |
| --- | --- | --- |
| <picture><source media="(prefers-color-scheme: dark)" srcset="../Editor/Icons/d_FABRIK%20Solver%20Logo.png"><source media="(prefers-color-scheme: light)" srcset="../Editor/Icons/FABRIK%20Solver%20Logo.png"><img src="../Editor/Icons/FABRIK%20Solver%20Logo.png" alt="" width="18" height="18"></picture> `FABRIKSolver` | One chain, with one end position. | Yes |
| <picture><source media="(prefers-color-scheme: dark)" srcset="../Editor/Icons/d_CCD%20Solver%20Logo.png"><source media="(prefers-color-scheme: light)" srcset="../Editor/Icons/CCD%20Solver%20Logo.png"><img src="../Editor/Icons/CCD%20Solver%20Logo.png" alt="" width="18" height="18"></picture> `CCDIKSolver` | One chain, with one end position. | No |
| <picture><source media="(prefers-color-scheme: dark)" srcset="../Editor/Icons/d_Jacobian%20Solver%20Logo.png"><source media="(prefers-color-scheme: light)" srcset="../Editor/Icons/Jacobian%20Solver%20Logo.png"><img src="../Editor/Icons/Jacobian%20Solver%20Logo.png" alt="" width="18" height="18"></picture> `JacobianIKSolver` | One chain, with one end position and an optional rotation or direction for the last segment. | Yes |
| <picture><source media="(prefers-color-scheme: dark)" srcset="../Editor/Icons/d_Two%20Bone%20IK%20Solver.png"><source media="(prefers-color-scheme: light)" srcset="../Editor/Icons/Two%20Bone%20IK%20Solver.png"><img src="../Editor/Icons/Two%20Bone%20IK%20Solver.png" alt="" width="18" height="18"></picture> `TwoBoneIKSolver` | One chain of exactly three joints, with one end position and an optional end rotation. | No |
| <picture><source media="(prefers-color-scheme: dark)" srcset="../Editor/Icons/d_Multi%20FABRIK%20Solver.png"><source media="(prefers-color-scheme: light)" srcset="../Editor/Icons/Multi%20FABRIK%20Solver.png"><img src="../Editor/Icons/Multi%20FABRIK%20Solver.png" alt="" width="18" height="18"></picture> `MultiFABRIKSolver` | Multiple connected chains, with one end position per subchain. | Yes |
| <picture><source media="(prefers-color-scheme: dark)" srcset="../Editor/Icons/d_Aim%20IK%20Solver.png"><source media="(prefers-color-scheme: light)" srcset="../Editor/Icons/Aim%20IK%20Solver.png"><img src="../Editor/Icons/Aim%20IK%20Solver.png" alt="" width="18" height="18"></picture> `AimIKSolver` | One chain, with an aim direction for an attached object and an optional roll. | No |

A solver without slider support keeps sliders at their current length and logs a warning.

### Shared settings

By default, every solver runs in `LateUpdate` and moves the chain.
To change when a solver runs or applies its result, see [Execution settings](#execution-settings).

| Setting | Default | Effect |
| --- | --- | --- |
| **Tolerance** | 0.001 | Maximum error to count as converged, in world units (1 millimeter at 1 unit per meter). Multi FABRIK sets this per chain. Aim IK uses degrees (default 0.1). |
| **Max Iterations** | 10 | Maximum passes per solve. The solver stops early inside Tolerance. Higher values cost more CPU time and cannot bypass reach or joint limits. Not used by Two Bone. |
| **Reference Pose** | None | Saved pose that the solver measures joint limits and segment lengths from. If empty, the solver uses the pose at initialization. See [Reference pose](#reference-pose). |
| **Solve From Reference Pose** | Off | Starts each solve from the reference pose instead of the current pose, so the result does not depend on the previous frame. |
| **Synchronize Limited Joints** | Off | Slows faster speed-limited joints so all limited joints arrive together. See [Synchronize Limited Joints](#synchronize-limited-joints). |
| **Weight** | 1 | Blends the incoming pose (0) with the full IK pose (1). At 0, automatic updates and `Step` skip solving. See [Weight and animation](#weight-and-animation). |
| **Reset Before Animation** | Off | Puts the joints back in their initialization pose each frame, before the Animator runs. |
| **Static Solver Configuration** | Off | Reads joint limits, speed limits, and pole sections once at initialization. If they do not change in Play mode, turn this on. |
| **Gizmo Mode** | Selected Only | Draws chain joints, segments, and poles in the Scene view when selected (**Selected Only**) or at all times (**Always**). |

#### Weight and animation

The *incoming pose* is the pose that the joints hold before the solve.
On an animated rig, the Animator writes it every frame. A **Weight** of 0.5 then holds the chain halfway between the animation and IK.
A blended pose can place joints outside their limits.

A joint that nothing animates still holds its last IK pose when the next solve starts.
A partial **Weight** then adds up to full IK within a few frames.
This happens on rigs without an Animator, and on joints that a clip does not key.
To hold a partial blend there, turn on **Reset Before Animation**.

Aim IK and Leg Grounder remember the incoming pose, so they do not need that setting.
If two solvers move the same joint, turn the setting on for one of them.

### FABRIK

`FABRIKSolver` runs two passes per iteration.
The first pass starts at the target and works back to the root.
The second pass puts the root back in place and works forward to the tip.
Joint limits apply in both passes.
If the target is out of reach, the chain stretches toward it.

**Singularity Handling** is on by default.
It helps a straight chain bend when the target lies on the chain's own line.

### CCD

`CCDIKSolver` turns one joint at a time, from the tip to the root.
Joints near the tip turn first, so they bend the most.
A straight chain needs a slight bend in its starting pose to fold.

**Rotation Step** sets the fraction of each turn that the solver applies, from 0.01 to 1 (default).
Lower values spread the bend across the chain and steady chains with tight limits.

### Jacobian

`JacobianIKSolver` adjusts all joints together in each iteration with damped least squares.
It solves position and can also match the target's orientation.
**Orientation Mode** selects the orientation goal:

- **None:** matches only the end-effector position.
- **Full Rotation** (default): matches the second-to-last joint's rotation to the target's rotation. That joint turns the last segment, and the end effector keeps its local rotation relative to it.
- **Last Segment Direction:** aligns the last segment with the target's forward axis (`+Z`). Twist stays free.

| Setting | Default | Effect |
| --- | --- | --- |
| **Damping** | 0.1 | Keeps the solver stable near singularities, such as a straight chain. Higher values make smaller corrections and can need more iterations. |
| **Step Size** | 1 | Scales each iteration's step, from 0.01 to 1. |
| **Orientation Weight** | 1 | Weights orientation relative to position, from 0 to 3. At 0, the solver ignores orientation. |

If the target can move out of reach, raise **Damping** so the chain does not oscillate.
Like CCD, a straight chain needs a slight bend in its starting pose to fold.
These settings do not change how fast the chain moves. To limit that, use [joint speed limits](#joint-speed-limits).

With orientation enabled, **Tolerance** checks the sum of the distance error and the orientation error (in radians) multiplied by **Orientation Weight**.

### Two Bone

`TwoBoneIKSolver` places a chain of three joints (**Root**, **Middle**, and **End**) in one analytic step.
It is the fastest solver and does not use **Max Iterations**.

A [pole](#poles) on **Middle** sets the bend side.
Without a pole, a bent limb keeps its current bend side, and a nearly straight limb bends toward its reference pose.

A hinge on **Middle** is solved exactly within its limits.
If **Middle** is not a hinge, a hinge on **Root** is solved the same way.
Other joint limits apply after the solve, so they can stop **End** short of the target.

**End Rotation** sets how **End** turns, within its joint limits:

- **None** (default): keeps its rotation relative to **Middle**.
- **Match Target:** follows the target's rotation and keeps the offset captured at initialization (`EndRotationOffset`).
- **Align Up:** aligns its local up axis with the target's up axis, for example to plant a foot on a slope.
- **Copy Target:** copies the target's exact rotation, for example to hold a grip.

**Softness** eases the limb into full extension so it does not snap straight.
The easing starts at this fraction of the limb's length before full extension, from 0 (default) to 0.5.
When you need exact reach on distant targets, set **Softness** to 0.

### Multi FABRIK

`MultiFABRIKSolver` solves connected FABRIK chains together as one tree.

Add a <picture><source media="(prefers-color-scheme: dark)" srcset="../Editor/Icons/d_Multi%20FABRIK%20Chain.png"><source media="(prefers-color-scheme: light)" srcset="../Editor/Icons/Multi%20FABRIK%20Chain.png"><img src="../Editor/Icons/Multi%20FABRIK%20Chain.png" alt="" width="18" height="18"></picture> **FABRIK Chain** (`MultiFABRIKChain`) component to the first joint of each chain.
That transform is joint 0, and **Joints** lists the remaining joints down to the tip.
Each chain has its own **Target**, **Tolerance**, **Singularity Handling**, and **Poles**.
At least one chain must have a target.
A pole section cannot start at or cross a branch joint.

Drag the chains into the solver's **Chains** list in any order.
The solver sorts them into a tree and reports setup errors, such as a missing root or a joint shared by two chains.

| Setting | Default | Effect |
| --- | --- | --- |
| **Pull** (per chain) | 1 | How strongly the chain pulls the joint it branches from, from 0 to 1. |
| **Pin** (per chain) | 0 | How strongly the chain resists chains that branch from it, from 0 to 1. |
| **Root Pin** | 1 | How strongly the root keeps its incoming position, from 0 to 1. |

**Junction Mode** sets how chains connect at a shared joint:

- **Rigid** (default): branches keep fixed offsets on the shared joint and turn together as one piece.
- **Point:** each branch starts on its own direct child pivot and turns independently. All pivots must share the same local position. Put joint limits on the pivots, not on the shared joint.

<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="images/multi-fabrik-junctions-dark.svg">
    <source media="(prefers-color-scheme: light)" srcset="images/multi-fabrik-junctions-light.svg">
    <img src="images/multi-fabrik-junctions-light.svg" alt="Comparison of Rigid and Point junctions in Multi FABRIK" width="680">
  </picture>
</p>

If you disable a FABRIK Chain component, its joints keep their incoming pose while child branches still solve.

From scripts, read each chain's `LastResult` for error and convergence, and use `GetPull`, `SetPull`, `GetPin`, and `SetPin` on the solver.
To change the tree in Play mode, call `AddChain` or `RemoveChain`.
Without a Reference Pose, the solver resets the joints to their initialization pose before it rebuilds.
With a Reference Pose, the joints stay in place, and the reference pose must include every joint of the new tree.

### Aim IK

`AimIKSolver` points an object, such as a head or a weapon, at a target by turning the joints that carry it.
To set it up on a character, follow the [Humanoid guide](humanoid-guide.md#aiming).

| Setting | Default | Effect |
| --- | --- | --- |
| **Target** | None | The object to aim at. If empty, the solver does nothing. |
| **Aim Transform** | None | The transform that points at the target. It must be the last joint or a descendant of it. |
| **Joints** | Empty | The joints that turn, from root to tip. You can skip transforms in between. |
| **Weight** (per joint) | 1 | The joint's share of the turn, from 0 to 1. At 0, the joint keeps its local rotation. |
| **Aim Axis** | (0, 0, 1) | Direction that points at the target, in the Aim Transform's local space. |
| **Max Aim Angle** | 180 | Maximum turn of the aim from the incoming pose, in degrees. At 180, there is no limit. |
| **Pole Target** | None | Optional object that controls roll. The solver turns **Pole Axis** toward it, around the aim line. |
| **Pole Axis** | (0, 1, 0) | Local axis on the Aim Transform that turns toward **Pole Target**. |
| **Pole Weight** | 1 | How far to roll toward **Pole Target**, from 0 to 1. |
| **Tolerance (degrees)** | 0.1 | Maximum aim error to count as converged, in degrees. |

Only the ratio between joint weights matters. Two joints at 1 turn the same as two joints at 0.25.
If a joint reaches its limit, the other joints take over the rest of the turn.
A ball socket joint can twist toward the target up to its **Twist Half Angle**.
The joints and the Aim Transform must have a uniform, positive scale.

#### Max Aim Angle

For a head or an upper body, set **Max Aim Angle** below 180.
The aim then stops at that angle when the target is further to the side.
When the target goes behind the character, the aim turns back to the incoming pose. This prevents a sudden flip from one side to the other.
The aim starts to turn back at 120 degrees from the incoming pose, or at **Max Aim Angle** if that is larger.

For a turret that can turn all the way around, keep **Max Aim Angle** at 180.
Each solve then continues from the last result, so the turret can follow a target in circles.
Its roll can drift while it does this. To hold the roll, use a **Pole Target**.
For a turret that must stop at an angle, add a [hinge](#hinge) with limits instead.

#### Aim IK scripting

This example adds an Aim IK solver from a script:

```csharp
AimIKSolver aim = gameObject.AddComponent<AimIKSolver>();
aim.AimTransform = muzzle;
aim.SetChain(new[] { spine, chest });
aim.Target = target;
```

`SetChain` gives each joint a weight of 1. To change a weight, set `aim.Joints[0].weight`.
If you change the joints or their hierarchy, call `SetChain` again.
The solver measures joint limits from the pose at its first solve.
If an Animator moves the rig, assign a [reference pose](#reference-pose) instead.

## Poles

A pole sets the side that a middle joint, such as an elbow or knee, bends toward.
The joint turns toward the *pole target* while the end effector stays in place.
Only the direction to the pole target matters, not its distance.

<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="images/pole-section-dark.svg">
    <source media="(prefers-color-scheme: light)" srcset="images/pole-section-light.svg">
    <img src="images/pole-section-light.svg" alt="Diagram of a pole section rotating around the line from start to end toward a pole target" width="680">
  </picture>
</p>

To add a pole on FABRIK, CCD, or Jacobian, expand **Poles** and click **+**.
That adds an entry for the first unused middle joint and creates a pole target in the scene.
On Two Bone, assign **Pole Target** directly below **Joints** or click **Create**.
On Multi FABRIK, add poles on each **FABRIK Chain** component.
Aim IK does not use bend poles. Its **Pole Target** controls [roll](#aim-ik) instead.

| Setting | Default | Effect |
| --- | --- | --- |
| **Bend Joint** | None | The middle joint that bends toward the pole target. |
| **Pole Target** | None | The transform that the joint bends toward. If empty, the pole is off. |
| **Weight** | 1 | How far the bend turns toward the pole target, from 0 to 1. |

### Poles and joint limits

Joint limits take priority, so a joint can stop before it faces the pole target.
In scripts, `IKPole.IsLimited` is true if limits removed more than 1 degree of the turn.

A pole turns a *section* of the chain as one piece, normally from the joint before the bend joint to the joint after it.
Both endpoints of the section must twist.
If an endpoint is a hinge or slider, the section extends outward to the next joint that can twist.
The Inspector shows the active section below each pole.
If every joint in the chain is a hinge, a pole usually has no effect.

## Joints

Without a joint component, a joint turns freely in all directions.
To restrict movement, add one of these components to the joint's GameObject:

| Component | Movement | Example |
| --- | --- | --- |
| <img src="../Editor/Icons/Hinge%20IKJoint%20Logo.png" alt="" width="18" height="18"> `HingeIKJoint` | Turns around one local axis. | Knee or robot arm joint |
| <img src="../Editor/Icons/Ball%20IKJoint%20Logo.png" alt="" width="18" height="18"> `BallSocketIKJoint` | Swings inside a cone and twists around its axis. | Shoulder or hip |
| <img src="../Editor/Icons/Prismatic%20IKJoint%20Logo.png" alt="" width="18" height="18"> `SliderIKJoint` | Slides along one local axis without turning. | Piston or rail |

<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="images/joint-constraints-dark.svg">
    <source media="(prefers-color-scheme: light)" srcset="images/joint-constraints-light.svg">
    <img src="images/joint-constraints-light.svg" alt="Diagrams of Hinge, Ball socket, and Slider joint constraints" width="680">
  </picture>
</p>

The solver measures all limits from the [reference pose](#reference-pose), relative to the previous joint in the chain.
For the first joint, the solver measures against its Transform parent, or world space if it has no parent.

Select a joint in the Scene view to inspect its axis and limit gizmo.
To disable a joint's limits and speed limit without removing it from the chain, turn off **Joint Is Enabled**.

You can change limit values in Play mode because the solver reads them before each solve.
The solver reads constraint axes only at initialization.
If **Static Solver Configuration** is on, the solver also reads limit values only at initialization.

Rotation limits on the last joint apply only with Jacobian, Aim IK, and Two Bone with an **End Rotation**.
The other solvers do not write the last joint's rotation.

### Hinge

| Setting | Default | Effect |
| --- | --- | --- |
| **Hinge Axis** | (0, 0, 1) | Local axis that the joint turns around. |
| **Hinge Min Angle** | -90 | Lowest angle from the reference pose, from -180 to 0 degrees. |
| **Hinge Max Angle** | 90 | Highest angle from the reference pose, from 0 to 180 degrees. |
| **Zero Angle Offset** | 180 | Rotates the gizmo around the hinge axis to align it visually. Does not change the limits. |

Zero degrees is the reference pose.
If a knee is straight in the reference pose, limits of 0 and 140 let it bend to one side only.

### Ball socket

| Setting | Default | Effect |
| --- | --- | --- |
| **Constraint Axis** | (0, 0, 1) | Local axis at the center of the swing cone. Point it toward the next joint so twist turns the segment around its own length. |
| **Swing Pitch Half Angle** | 90 | Maximum swing to each side, in degrees. With the default axis, this limits rotation around local Y. |
| **Swing Yaw Half Angle** | 90 | Maximum swing in the perpendicular direction, in degrees. With the default axis, this limits rotation around local X. |
| **Twist Half Angle** | 180 | Maximum twist around **Constraint Axis** in each direction, in degrees. Zero locks twist, and 180 removes the limit. |

When **Swing Pitch Half Angle** and **Swing Yaw Half Angle** differ, the range forms an elliptical cone.
The Scene view gizmo draws this cone, so you can see which direction is wider.

### Slider

| Setting | Default | Effect |
| --- | --- | --- |
| **Slide Axis** | (0, 0, 1) | Local axis that the joint slides along. |
| **Min Length** | 0 | Lowest travel on the axis, in world units. Can be negative. |
| **Max Length** | 1 | Highest travel on the axis, in world units. |

Zero is the position in the reference pose.
A slider moves relative to the previous joint, so it does not travel on the first joint of a chain.
See [Choose a solver](#choose-a-solver) for solvers that move sliders.

### Joint speed limits

By default, every joint jumps straight to the solved pose.
To cap its movement speed, turn on **Limit Speed** under **Motion** on its joint component.

| Setting | Default | Effect |
| --- | --- | --- |
| **Max Angular Speed (°/s)** | 90 | Maximum speed for a hinge or ball socket, in degrees per second. |
| **Max Linear Speed (m/s)** | 0.5 | Maximum speed for a slider, in meters per second. |

Speed limits apply relative to the previous joint, so motion carried from parent joints does not count.
At 0, the joint holds its angle or position.

Speed limits do not depend on frame rate or **Max Iterations**.
In `LateUpdate`, they use `Time.deltaTime`, so limited joints pause when `Time.timeScale` is 0.
In `FixedUpdate`, they use `Time.fixedDeltaTime`.

While limited joints are catching up, each solve starts from the previous solution so the chain moves steadily toward one pose.
If **Solve From Reference Pose** is on, each solve starts from the reference pose instead.

Do not turn on speed limits on joints that an Animator moves, or on the legs of a Leg Grounder.
Those joints go back to the incoming pose every frame, so IK can move them only one frame's distance away from it.
**Reset Before Animation** causes the same effect.
To fade IK in smoothly on an animated rig, animate the solver's **Weight** instead.

On joints that nothing animates, a partial **Weight** does not hold while speed limits are on. The chain keeps moving until it reaches full IK.

### Synchronize Limited Joints

Speed-limited joints can arrive at different times.
To make all limited joints arrive together, turn on **Synchronize Limited Joints** on the solver.
Faster joints slow down to match the slowest joint, while unlimited joints still jump straight to the solved pose.

## Reference pose

The solver measures joint limits and segment lengths from the reference pose.
Without one, each solver captures the rig's pose at initialization, usually in `Awake`.

If a rig starts active in the middle of an animation, save a fixed reference pose with an **OpenIK Reference Pose** (`IKReferencePose`) component:

1. Add **OpenIK Reference Pose** to the root object of the rig.
2. Put the rig in its reference pose, for example a T-pose.
3. Click **Capture Reference Pose**.
4. Assign the component to the **Reference Pose** field on each solver.

The component records the local position, rotation, and scale of its own transform and every transform below it.
All solvers on the rig can share one component.

| Button | Effect |
| --- | --- |
| **Update Reference Pose** | Overwrites the saved pose with the rig's current pose. |
| **Apply Reference Pose** | Puts the rig back in the saved pose. |

The Inspector also lists the solvers that use the pose (**Used by**) and includes a 3D **Preview**.

If you add, remove, or reparent joints, or change segment lengths, click **Update Reference Pose**.
If a solver joint is missing from the reference pose, the solver logs an error and disables itself.
Copied rigs and prefab instances need no update.

A reference pose does not move the rig in Play mode.
To start every solve from the saved pose, turn on **Solve From Reference Pose**.
In Edit mode, joint gizmos also read the saved pose so their limit arcs stay fixed when you rotate a joint.

You can capture and assign a reference pose from a script:

```csharp
IKReferencePose pose = rig.AddComponent<IKReferencePose>();
pose.Capture();
solver.ReferencePose = pose;
```

If you assign a different reference pose at runtime, the solver initializes again on the next solve.

## Leg Grounder

`LegGrounder` moves the feet and hips of an animated character to fit the ground.
It moves the target of each leg solver and runs the solver itself.
To set up a character, follow the [Humanoid guide](humanoid-guide.md#place-the-feet).

The *Root plane* is the floor that the animation was made on. It passes through **Root**, at a right angle to its up axis.
Some settings use leg lengths, so they work for characters of any size.

### Rig and legs

| Setting | Default | Effect |
| --- | --- | --- |
| **Weight** | 1 | Blends the incoming pose (0) with the corrected pose (1). |
| **Update Mode** | LateUpdate | **LateUpdate** runs every frame, after the Animator. **Manual** runs only when a script calls `Step`. |
| **Root** | Own transform | Defines the Root plane. |
| **Hips** | None | The hips bone to raise or lower. If empty, only the legs move. |
| **Legs** | Empty | One entry per leg. |

Each entry in **Legs** has these settings. **Calibrate Feet** measures **Ankle Height** and **Foot Rotation** for you.

| Setting | Default | Effect |
| --- | --- | --- |
| **Solver** | None | The leg's solver, with joints from hip to ankle. It needs a **Target**. |
| **Toes** | None | Optional toe bone. The toes bend up onto steps, and the heel lifts around the toe joint. |
| **Animate Knee Pole** | Off | Moves the knee pole so the knee bends as in the animation. Needs a Two Bone Solver with a pole target. |
| **Contact Parameter** | Empty | Animator float parameter with the leg's [contact curve](#contact-curves). |
| **Ankle Height** | 0.1 | Height of the ankle above the sole. |
| **Heel Length** | 0.08 | Length of the sole behind the ankle. |
| **Toe Length** | 0.2 | Length of the sole in front of the ankle, to the tip of the toes. |
| **Width** | 0.1 | Width of the sole. At 0, only the center line checks the ground. |
| **Foot Rotation** | (0, 0, 0) | Rotation of the sole relative to the ankle, in degrees. Z points to the toes, and Y points up. |

The sole sizes are in the ankle's local units, so they follow the scale of the rig.

### Ground and feet

| Setting | Default | Effect |
| --- | --- | --- |
| **Ground Layers** | Default raycast layers | Layers that count as ground. Leave out the character's own colliders. |
| **Max Step Height** | 0.5 | How far above and below the Root plane to look for ground, in meters. |
| **Max Foot Angle** | 40 | Steepest slope that feet tilt to match, in degrees. |
| **Foot Smooth Time** | 0.1 | Seconds for a foot to settle at a new height and tilt. If this is too high, feet can briefly float or sink. |
| **Max Toe Lift** | 45 | How far the toes can bend up, in degrees, including their bend in the animation. |
| **Foot Lock Strength** | 0 | How much to correct sliding while a foot is planted. At 1, the foot stays in place. If the animation slides it further than a tenth of the leg length, the foot slides along. |
| **Foot Lock Release Time** | 0.08 | Seconds to ease out the foot lock when the foot starts to swing. |
| **Look Ahead Time** | 0.1 | How far ahead a swinging foot checks the ground, in seconds, so it rises before a step. |

### Contact

| Setting | Default | Effect |
| --- | --- | --- |
| **Contact Source** | Sole Height | How to decide if a foot is planted. **Sole Height** uses the height of the sole in the animation. **Contact Curves** uses [curves in the clips](#contact-curves). |
| **Animator** | None | The Animator that plays the clips with contact curves. If empty, the Animator on **Root** is used. |
| **Planted Clearance** | 0.0225 | A sole this close to the Root plane counts as planted, in leg lengths. |
| **Swing Clearance** | 0.135 | A sole this high above the Root plane counts as swinging, in leg lengths. |

### Contact curves

A contact curve is 1 while a foot is planted and 0 while it swings.
To add these curves to your clips, set **Contact Source** to **Contact Curves** and click **Create Contact Curves**.

The button plays each clip on a hidden copy of the character and finds when each foot stands on the floor.
It needs calibrated feet and clips that were made on a flat floor.
A clip that walks in place must also keep one speed and direction. A clip with root motion can change both.

The button adds a curve for each foot to the clip, and a float parameter for each foot to the Animator Controller.
It also enters the parameter names in **Contact Parameter**.

The default value of these parameters is -1, which means that a clip has no curve. Such a clip uses **Sole Height**.
While it blends with a clip that has curves, a planted foot can let go for a moment.
To prevent this, add curves to every clip that moves the legs, including idle clips.
Read-only clips, and clips that a state plays mirrored, cannot get curves.

For a clip inside a model file, such as an FBX, the curves go into the import settings of that file. Undo does not remove them there.
To replace the curves of a clip, choose it in the window and click the button again.

You can also add the curves by hand:

1. Add a float parameter for each foot to the Animator Controller, such as `LeftFootContact`. Set its default value to -1.
2. Add a curve with the same name to each clip.
3. Enter the name in the **Contact Parameter** of the leg.

### Hips

| Setting | Default | Effect |
| --- | --- | --- |
| **Hips Smooth Time** | 0.12 | Seconds for the hips to settle at a new height. |
| **Hips Motion Smooth Time** | 0 | Seconds to smooth the up and down motion of the hips in the animation. At 0, the motion does not change. |
| **Max Hips Drop** | 0.5 | How far the hips can move down, in meters. |
| **Slope Look Ahead** | 0.15 | How far ahead the hips measure the slope, in leg lengths. |
| **Uphill Lead** | 1 | How much the hips follow the leading foot on a climb, from 0 to 1. Higher values also release the trailing foot earlier. |

### Advanced

| Setting | Default | Effect |
| --- | --- | --- |
| **Max Support Speed** | 3 | Fastest that a foot rises or drops to follow the ground, in meters per second. |
| **Max Leg Extension** | 0.999 | How far a planted leg can stretch, as a fraction of its length. |
| **Trailing Start** | 0.1 | How far behind its hip a planted foot can start to lift its heel, in leg lengths. |
| **Fully Trailing** | 0.3 | How far behind its hip a planted foot trails fully, in leg lengths. |
| **Swing Speed** | 1.35 | Foot speed at which **Look Ahead Time** has its full effect, in leg lengths per second. At 0, foot speed has no effect. |

### Leg Grounder scripting

| Member | Effect |
| --- | --- |
| `Step(deltaTime)` | Places the feet and hips and solves the legs. Call it after the animation, once per frame. |
| `ResetState()` | Clears smoothing and foot locks. Call it after a teleport. |
| `Initialize()` | Measures the rig again. Call it after you change the scale of the rig. |
| `AddLeg(solver, toes, contactParameter)` | Adds a leg and returns it. After the last leg, call `CalibrateFeet`. |
| `CalibrateFeet()` | Does the same as the **Calibrate Feet** button. Call it while the character stands flat on the Root plane. |

Most settings are also properties, such as `MaxStepHeight`, `MaxFootAngle`, and `LookAheadTime`.
Each item in `Legs` reports the state of one leg, such as `ContactWeight`, `HasSupport`, and `GroundNormal`.
Set a leg's `ContactOverride` from 0 to 1 to control its contact from a script. A negative value turns the override off.

The leg solvers run only in `Step`, so the legs follow the animation while Leg Grounder is disabled.
To use a leg solver yourself during that time, set its `UpdateMode`. Leg Grounder takes the solver back when you enable it again.

## Solving and applying

Every solver update runs in two steps:

1. **Solve** computes a new pose and stores it in `LastSolution`. It never moves transforms.
2. **Apply** moves transforms toward `LastSolution` within joint speed limits, then blends with **Weight**.

### Execution settings

The **Execution** section at the top of every solver's Inspector controls both steps.

**Update Mode** sets when the solver runs:

- **LateUpdate** (default): runs once per frame in `LateUpdate`, after the Animator.
- **FixedUpdate:** runs on every fixed physics step. Use this for chains that interact with physics, such as a Rigidbody target or joint colliders.
- **Manual:** runs only when a script calls it. Use this to control the order of several solvers.

**Apply Mode** sets what happens after each solve:

- **Automatic** (default): applies the solved pose to the transforms.
- **Manual:** leaves transforms unchanged until a script calls `Apply` or `SnapToSolution`. Use this to inspect or blend `LastSolution` first.

**Interpolate** appears below **FixedUpdate** and is on by default.
It blends between the last two fixed steps, like Rigidbody interpolation.
The displayed chain then trails by up to one fixed step.
Interpolation runs only when **Apply Mode** is **Automatic**.

Do not use **FixedUpdate** on joints that an Animator moves.
The Animator runs after `FixedUpdate` and overwrites the IK pose, or **Interpolate** overwrites the animation in `LateUpdate`.

## Scripting

All runtime types live in the `OpenIK` namespace.
If your project uses assembly definitions, add a reference to `OpenIK.Runtime`.

Most Inspector fields are public properties, such as `Target`, `Weight`, and `MaxIterations`.
All solvers share these members:

| Member | Effect |
| --- | --- |
| `Step(deltaTime)` | Solves, then applies the pose if **Apply Mode** is **Automatic**. Skips both at Weight 0. |
| `Solve()` | Solves without moving transforms. Returns false if the setup is invalid or there is no target. |
| `Apply(deltaTime)` | Moves transforms toward `LastSolution` within speed limits, then blends with **Weight**. |
| `SnapToSolution()` | Applies `LastSolution` at the current **Weight** without speed limits. |
| `LastSolution` | Result of the latest solve. |
| `ApplicationStatus` | Outcome of the latest apply. |
| `Solved` | Event raised after each solve, before application. |
| `Applied` | Event raised after the solver writes to the transforms. |

Solvers with a **Poles** list also provide `AddPole(bendJoint, poleTarget)` and `RemovePole(pole)`.

### Set up a solver from a script

Add the component, then assign the joints and the target:

```csharp
FABRIKSolver arm = gameObject.AddComponent<FABRIKSolver>();
arm.SetChain(new[] { shoulder, elbow, hand });
arm.Target = target;
```

CCD, Jacobian, and Two Bone work the same way.
For Multi FABRIK, call `AddChain(name, joints, target)` for each chain.
For Aim IK, see [Aim IK scripting](#aim-ik-scripting).

A prefab can already contain the joints. The script then only assigns `Target` on the new instance.

Assign the joints and the target before the solver's next update.
If one is still missing at that moment, the solver logs an error and disables itself.
After the first solve, you can set `Target` to null to pause the solver.

The solver measures joint limits and segment lengths from the pose at its first solve.
If an Animator moves the rig, assign a [reference pose](#reference-pose) too.

To change the joints later, call `SetChain` again.
Joints that stay in the chain keep their limits, and new joints are measured in their current pose.
If you change the scale of the rig, call `solver.SetChain(solver.ChainJoints)` to measure the segments again.

### Run solvers in a fixed order

To make one chain always solve before another, set **Update Mode** to **Manual** on both solvers and step them from your script:

```csharp
void LateUpdate()
{
    armSolver.Step(Time.deltaTime);
    handSolver.Step(Time.deltaTime);
}
```

### Read the solution

`LastSolution` holds the full unweighted solved pose.
If a speed limit or partial **Weight** holds the joints back, the scene transforms are not in this pose yet.

| Property | Value |
| --- | --- |
| `WorldPositions`, `WorldRotations` | Solved world-space pose of each joint, from root to tip. |
| `Converged` | True if the error is within **Tolerance**. |
| `FinalError` | Remaining error, in the same units as **Tolerance**. |
| `IterationsUsed` | Number of iterations run in this solve. |

The solver reuses the same `LastSolution` object and arrays on every solve.
If you need the pose later, copy it.

### Check the applied pose

`ApplicationStatus` reports the pose written to the transforms.

| Property | Value |
| --- | --- |
| `Applied` | True if the latest solution was written to the transforms. |
| `ReachedSolution` | True if the joints reached `LastSolution` at full **Weight**. |
| `PositionError` | Distance from the end effector to the target, in meters. In Multi FABRIK, this is the largest distance across active chains. |
| `OrientationError` | Rotation error in degrees. In Aim IK, this is the aim angle error. |
| `AnyJointLimited` | True if a speed limit stopped a joint short of `LastSolution`. |
| `AnyJointBlocked` | True if a limited joint made no progress toward `LastSolution`. |
| `AnyJointStartedOutsideLimits` | True if a limited joint started outside its limits before this step, for example after a teleport. |

An error is `NaN` when the solver does not solve for it.
FABRIK reports `NaN` for `OrientationError`, and Aim IK reports `NaN` for `PositionError`.
If a target is out of reach, `ReachedSolution` can be true while `PositionError` is large.

## Extending OpenIK

Custom joints and solvers use the same Inspector and scripting API as the built-in ones.

### Custom joints

Derive a custom joint from `ConstrainedJoint` to create runtime constraints.
This example locks a joint to its reference rotation:

```csharp
using OpenIK;

public class LockedIKJoint : ConstrainedJoint
{
    public override void UpdateConstraints() { }

    public override IAngularConstraint CreateAngularConstraint(in IAngularConstraint.SetupData setupData)
    {
        return new FixedAngularConstraint();
    }
}
```

| Override | Purpose |
| --- | --- |
| `CreateAngularConstraint` | Returns the rotation constraint. By default, the joint turns freely. |
| `CreateSegmentConstraint` | Returns the segment constraint. By default, the solver keeps segment length fixed. |
| `UpdateConstraints` | Recomputes cached values from settings. Runs before each solve. |
| `ApplyAngularConfig`, `ApplySegmentConfig` | Copies changed settings to the runtime constraints. Runs before each solve. |
| `MotionSupport` | Declares which speed limits the joint supports. Default is `None`. |

To define a new constraint type, implement `IAngularConstraint` or `ISegmentConstraint`.
Both extend `IJacobianDofProvider`, which exposes degrees of freedom to `JacobianIKSolver`.
To support speed limits, also implement `IAngularMotionProvider` or `ISegmentMotionProvider`.

### Custom solvers

Derive a single-chain solver from `SingleChainSolverBase` and implement `SolveChain`.
This example rotates each joint toward the target from tip to root:

```csharp
using OpenIK;
using UnityEngine;

public class SimpleCCDSolver : SingleChainSolverBase
{
    protected override SolveResult SolveChain(in IKGoal goal)
    {
        SolverJoint end = Chain.Joints[Chain.Count - 1];
        float error = Vector3.Distance(end.SolverPosition, goal.Position);
        int iteration = 0;

        while (iteration < MaxIterations && error > Tolerance)
        {
            for (int i = Chain.Count - 2; i >= 0; i--)
            {
                SolverJoint joint = Chain.Joints[i];
                Vector3 toEnd = end.SolverPosition - joint.SolverPosition;
                Vector3 toGoal = goal.Position - joint.SolverPosition;

                // Turn the joint within its limits.
                Quaternion before = joint.SolverRotation;
                Quaternion desired = Quaternion.FromToRotation(toEnd, toGoal) * before;
                joint.SolverRotation = joint.ClampRotation(Chain.GetParentSolverRotation(i), before, desired);

                // Carry downstream joints along.
                Quaternion turn = joint.SolverRotation * Quaternion.Inverse(before);
                Chain.RotateAndRepositionDownstream(i, turn);
            }

            ApplyPoles();
            error = Vector3.Distance(end.SolverPosition, goal.Position);
            iteration++;
        }

        return new SolveResult(iteration, error);
    }
}
```

Inside `SolveChain`, read and write only `SolverPosition` and `SolverRotation` on `Chain`, never scene transforms.
The base class fills `LastSolution` and applies the result.

| Override | Purpose |
| --- | --- |
| `WritesEndRotation` | If the solver writes the last joint's rotation, return true. |
| `SupportsSliderTranslation` | If the solver does not move sliders, return false. The base class then warns about sliders. |
| `RequiredJointCount` | Exact number of joints required. Default 0 accepts two or more. |
| `OnInitialized` | Runs each time the chain is built, before the next solve. |
| `OnConstraintsRebound` | Runs when a joint changes constraint type, for example when **Joint Is Enabled** changes. |

Analytic solvers can call `TryGetPoleDirection` instead of `ApplyPoles` to place the bend directly, as `TwoBoneIKSolver` does.

### Solvers with their own setup

If a solver does not use one target and one joint list, derive from `OpenIKSolverBase` directly and implement these members:

| Member | Purpose |
| --- | --- |
| `ValidateSetup` | Checks the setup. If invalid, log the reason, disable the component, and return false. |
| `BuildChain` | Calls `Chain.Initialize` with your joints. For a tree, also pass parent indices. |
| `HasGoal` | Returns true when the solver has a goal to solve. |
| `SolveChain` | Computes the solved pose in `Chain`. |
| `IsConverged` | Returns true when the solve result is within tolerance. |
| `ComputeActualPositionError` | Measures the distance to the target from the applied transforms. |

## Editor tools

### Pose Tool

The OpenIK Pose Tool poses a rig in Edit mode with its own solvers and saves the result as a one-frame `AnimationClip`.
Use it to make reusable poses, such as weapon grips or aim poses, directly in the Scene view.
Open it from **Window > Animation > OpenIK Pose Tool**, or choose **Pose Rig** from a solver or Reference Pose context menu.
For full posing instructions, see the [Humanoid guide](humanoid-guide.md).

### Timeline Preview

With the Unity Timeline package installed, click **Preview** in the Timeline window to preview OpenIK solvers.
You do not need extra setup.
The preview skips Leg Grounder with its leg solvers, and solvers whose **Update Mode** or **Apply Mode** is **Manual**.

OpenIK simulates the timeline forward from frame 0 and caches each frame's pose, so scrubbing forward or backward matches Play mode.
The cache rebuilds automatically after you edit the timeline, clips, solvers, joints, targets, or poles.

### Preferences

Open **Edit > Preferences > OpenIK** (macOS: **Unity > Settings > OpenIK**) to set the gizmo colors and sizes, **Show Joints** for the Pose Tool, and **Solve IK in Timeline Preview**.

## Troubleshooting

| Symptom | What to check |
| --- | --- |
| **A component disables itself** | Read the Console error, which names the problem. Check for a missing **Target**, wrong joint count, or null joint. Also check for an invalid Multi FABRIK tree or a joint missing from **Reference Pose**. |
| **Chain does not move** | Check **Weight** (must be above 0) and **Execution**. With **Update Mode** set to **Manual**, a script must call `Step`. With **Apply Mode** set to **Manual**, a script must call `Apply` or `SnapToSolution`. |
| **Target stays out of reach** | Check chain length and joint limits before raising **Max Iterations**. With speed limits on, inspect `ApplicationStatus.ReachedSolution` and `ApplicationStatus.PositionError`. |
| **Pole has no effect** | Check **Bend Joint**, **Pole Target**, and **Weight**, then read the section line in the Inspector. Hinges and sliders extend the pole section, Multi FABRIK sections cannot start at or cross a branch joint, and all-hinge chains usually ignore poles. In scripts, `IKPole.IsLimited` is true if joint limits cut the turn short. |
| **Unexpected pose or limits** | Check joint order from root to end (the Console logs wrong hierarchy order), local constraint axes, and the reference pose. If a rig initializes mid-animation, assign an **OpenIK Reference Pose**. |
| **Feet float, sink, or tilt wrongly** | Check that **Ground Layers** contains the ground and leaves out the character's own colliders. Check that **Root** is at floor height. Then stand the character flat on the floor and click **Calibrate Feet** again. |
| **Animated joints drift or snap** | If the Animator does not key every chain joint, turn on **Reset Before Animation**. Turn off joint speed limits on Animator-driven joints and use **Weight** instead. If **Update Mode** is **FixedUpdate** with an Animator, switch to **LateUpdate**. |
