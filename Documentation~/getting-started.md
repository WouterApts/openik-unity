# Getting started

To install OpenIK, see the [README](../README.md#install).

## Create a chain

1. Create a parented chain of at least two GameObjects, or use an existing rig (for example, `Shoulder` > `Elbow` > `Hand`).
2. Create a separate target GameObject outside the chain.
3. Add **OpenIK > FABRIK Solver** to the root of the chain or to another GameObject.
4. Assign the target GameObject to **Target**.
5. Add the chain's transforms to the solver's **Joints** list, from root to tip.
6. Press Play and move the target in the Scene view.

The last transform in **Joints** is the *end effector*. It moves to reach the target.

## Limit the joints

Without a joint component, a joint turns freely.
To limit a joint, add one of these components to its GameObject:

- **Hinge IK Joint** turns around one axis, like a knee.
- **Ball Socket IK Joint** swings and twists, like a shoulder.
- **Slider IK Joint** slides along one axis, like a piston.

Set the axis and limits in the Inspector. The solver measures limits from the chain's pose at the start of Play mode.
See [Joints](core-reference.md#joints).

## Set the bend direction

A pole sets the side that an elbow or knee bends toward.

1. On the solver, expand **Poles** and click **+**. This creates a pole target in the scene.
2. Move the pole target to the side that the joint must bend toward.

On a **Two Bone Solver**, click **Create** next to **Pole Target** instead.
See [Poles](core-reference.md#poles).

## Next steps

| Goal | Read |
| --- | --- |
| Find the right solver for your chain | [Choose a solver](core-reference.md#choose-a-solver) |
| Connect chains that share a joint | [Multi FABRIK](core-reference.md#multi-fabrik) |
| Limit how fast a joint moves | [Joint speed limits](core-reference.md#joint-speed-limits) |
| Run a solver in `FixedUpdate` or from a script | [Execution settings](core-reference.md#execution-settings) |
| Add a solver to a rig from a script | [Set up a solver from a script](core-reference.md#set-up-a-solver-from-a-script) |
| Keep feet on slopes and stairs | [Humanoid guide](humanoid-guide.md) |
| Point a head or weapon at a target | [Aim IK](core-reference.md#aim-ik) |
| Keep joint limits fixed on an animated rig | [Reference pose](core-reference.md#reference-pose) |
| Pose a rig in Edit mode and save a clip | [Pose Tool](core-reference.md#pose-tool) |
| Try finished scenes | [Samples](samples.md) |
