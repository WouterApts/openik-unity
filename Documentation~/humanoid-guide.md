# Humanoid guide

This guide sets up foot placement and aiming on an animated character, and shows how to save a pose as a clip.
To see a finished setup, open the [Humanoid Walker](samples.md#humanoid-walker) sample.

If your character starts in the middle of an animation, first save a [reference pose](core-reference.md#reference-pose) and assign it to every solver.

## Place the feet

**Leg Grounder** moves the feet and hips of an animated character to fit the ground.
It does not move the character itself, so you still need a character controller or your own movement script.

1. Add a **Two Bone Solver** for each leg. Assign the upper leg, lower leg, and foot to **Root**, **Middle**, and **End**.
2. Create an empty GameObject for each leg, outside the character's bones. Assign it to the solver's **Target**.
3. To add a knee pole, click **Create** next to **Pole Target**.
4. Add **OpenIK > Leg Grounder** to the character's root object. Assign the hips bone to **Hips**.
5. Add both legs to **Legs**. For each leg, assign the solver and the toe bone, and turn on **Animate Knee Pole**.
6. Set **Ground Layers** to the layers of your ground, without the character's own colliders.
7. Put the character in a standing pose with flat feet, such as a T-pose. The soles must be at the height of its root object. Then click **Calibrate Feet**.
8. Compare the sole outlines in the Scene view with the feet. If they do not match, change **Heel Length**, **Toe Length**, and **Width**.

Press Play and walk over a slope or some stairs.
Leg Grounder runs the leg solvers and moves their targets, so you do not need to change their **Update Mode**.

### Create contact curves

Leg Grounder needs to know when each foot is planted.
By default, it looks at the height of the sole in the animation.
Many walk clips keep the feet low while they swing. Both feet then count as planted all the time, and the body sinks on stairs.

Contact curves in the clips tell Leg Grounder exactly when each foot is planted:

1. Set **Contact Source** to **Contact Curves**.
2. Click **Create Contact Curves**. A window lists the clips of the character's Animator Controller.
3. Leave all clips chosen, and click **Create Contact Curves** in the window.

The window then shows how much of the time each foot is planted, for example **Planted 62%, 61%**.
For a walk, about 60% is normal.
To learn what the button changes in your clips, see [Contact curves](core-reference.md#contact-curves).

### Tune the movement

| Problem | Fix |
| --- | --- |
| The body sinks on stairs | [Create contact curves](#create-contact-curves). |
| Planted feet slide | Raise **Foot Lock Strength** (default 0). |
| Feet hit the edges of raised steps | Raise **Look Ahead Time**. |
| Feet snap to new heights | Raise **Foot Smooth Time**. |
| Hips move too abruptly on stairs | Raise **Hips Smooth Time**. |
| Feet miss high or low ground | Raise **Max Step Height**. |
| Feet tilt too far on steep ground | Lower **Max Foot Angle**. |

### Jumps and teleports

While the character is in the air, fade the grounder's `Weight` to 0.
After a teleport, call `ResetState()` so the feet do not ease in from the old position.

## Aiming

1. Add an **Aim IK Solver**. Set **Target** to the object that the character aims at.
2. Assign the head bone or the weapon's muzzle to **Aim Transform**.
3. Set **Aim Axis** to the local axis that points out of the face or barrel.
4. Add the bones that turn to **Joints**, from root to tip. Use the neck and head for a head, or the spine and chest for a weapon.
5. Set **Max Aim Angle** to about 80, so the character does not twist to look behind itself.

To keep the head or weapon upright, place an object well above it and assign that object to **Pole Target**.
To start or stop aiming smoothly, animate the solver's **Weight**.
For the other settings, see [Aim IK](core-reference.md#aim-ik).

## Run everything in order

The arms must solve after the weapon has moved, but Unity does not guarantee the order of components in `LateUpdate`.
Set **Update Mode** to **Manual** on Leg Grounder, the aim solvers, and the arm solvers.
Then step them from one script:

```csharp
void LateUpdate()
{
    legGrounder.Step(Time.deltaTime);
    weaponAim.Step(Time.deltaTime);
    rightArm.Step(Time.deltaTime);
    leftArm.Step(Time.deltaTime);
    headAim.Step(Time.deltaTime);
}
```

## Save a pose as a clip

Use the Pose Tool to make a grip or aim pose with the solvers on your character.
The character needs an Animator to save clips.

1. Open **Window > Animation > OpenIK Pose Tool**. Assign the character to **Rig Root** and click **Start Posing**.
2. In the Scene view, click a sphere to select a target, or a cube to select a pole. Move it, and the limb follows.
3. Aim IK solvers start disabled, so you can place the weapon first. To aim it, enable the solver in the **Solvers** list.
4. Click **Save Pose as Animation Clip…**.
5. Click **Done** to keep the pose in the scene, or **Cancel** to undo all scene changes from this session. Saved clips stay.

Play the clip on an Animator layer. Use an Avatar Mask to limit it to the arms or upper body.
On a Humanoid rig, the clip can differ slightly from the pose you made. Turn on **Preview Clip** to check it.
