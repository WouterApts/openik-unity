<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="Documentation~/images/openik-logo-white.svg">
    <source media="(prefers-color-scheme: light)" srcset="Documentation~/images/openik-logo-dark.svg">
    <img src="Documentation~/images/openik-logo-dark.svg" alt="OpenIK" width="360">
  </picture>
</p>

**OpenIK** is a free, open-source inverse kinematics package for Unity.
Use its six solvers to move a robot arm, place a character's feet on uneven ground, or aim a weapon.
You can set joint limits, pose a rig in the Editor, and save poses as animation clips.

https://github.com/user-attachments/assets/124f04d5-e9f4-4067-ba43-f49f7a5b3c19

[Install OpenIK](#install) · [Quick start](#quick-start) · [Humanoid IK and demo](#humanoid-ik) · [Documentation](#documentation)

## Features

### Solvers

- **FABRIK:** Solves for position using Forward And Backward Reaching IK.
- **CCD:** Solves for position using Cyclic Coordinate Descent.
- **Jacobian:** Solves for both position and orientation using the damped least-squares Jacobian method.
- **Two Bone:** Solves chains of three joints, such as arms and legs, in one analytic step.
- **Multi FABRIK:** Solves chains that branch from a shared joint. Each branch can have its own target.
- **Aim IK:** Points an object, such as a head or a weapon, at a target.

### Joints and control

- **Joint constraints:** Hinge angle limits, ball-and-socket swing/twist limits, and slider travel limits.
- **Joint speed limits:** Cap each joint's angular or linear speed.
- **Pole targets:** Control the bend direction of elbows and knees, or the roll of an Aim IK solver.
- **Reference pose:** Save a pose of your rig and set joint limits relative to it.
- **Execution control:** Run a solver in `LateUpdate`, in `FixedUpdate`, or from a script, and choose when it applies the result.

### Editor tools

- **Inspectors and gizmos:** Set joint limits in the Inspector and see them in the Scene view.
- **Pose Tool:** Pose a rig in Edit mode with its own solvers and save the pose as an animation clip.
- **Timeline Preview:** Preview supported IK solvers while scrubbing a Timeline in Edit mode. See [which solvers the preview skips](Documentation~/core-reference.md#timeline-preview).

## Requirements

- Unity 6 (6000.0) or newer.
- Unity installs Mathematics 1.3.3 and the Physics module automatically.
- Timeline Preview requires the Unity Timeline package.

The core package works without the Universal Render Pipeline (URP) or the Input System package.
The samples require URP and support both the Input Manager and the Input System package.

## Install

In Unity, open **Window > Package Manager**, select **+ > Install package from
git URL** (called **Add package from git URL** in some versions), and paste:

```text
https://github.com/WouterApts/openik-unity.git#v1.0.0
```

The version tag pins your project to a release. To upgrade later, change the tag
in your project's `Packages/manifest.json` to the desired published version.

## Quick start

1. Parent at least two GameObjects in a chain, such as `Shoulder > Elbow > Hand`. Give each joint a different position.
2. Create a separate target GameObject outside the chain.
3. Add **OpenIK > FABRIK Solver** to the root of the chain or to another GameObject.
4. Assign the target GameObject to **Target**.
5. Add the chain's transforms to **Joints**, from root to tip.
6. Press Play and move the target in the Scene view.

To limit joints, set a bend direction, or choose another solver, read [Getting started](Documentation~/getting-started.md).

## Humanoid IK

To set up a character, follow the [Humanoid guide](Documentation~/humanoid-guide.md).
The Humanoid Walker sample shows Leg Grounder, Aim IK, and Two Bone solvers working together.

https://github.com/user-attachments/assets/8f4f9130-7a52-4ef1-ae89-c072dc2a26ea

[Download the OpenIK 1.0 demo (1080p, 60 fps, 359 MiB)](https://github.com/WouterApts/openik-unity/releases/download/v1.0.0/OpenIK-v1.0-1080p.mp4)

<sub>Music by Scott Buckley, ["Neon"](https://www.scottbuckley.com.au/library/neon/) ([CC BY 4.0](https://creativecommons.org/licenses/by/4.0/))</sub>

Leg Grounder fits the feet of a walking or running character to slopes, stairs, and rough ground.
It tilts the feet, lifts the heels and toes, and raises or lowers the hips so the legs can reach.
Use **Create Contact Curves** to detect when each foot is planted in your animation clips.
The Pose Tool lets you save grip and aim poses as animation clips.

## Samples

The samples need a Unity 6 project with URP.

1. In the Package Manager, select **OpenIK** and open **Samples**.
2. Import **Shared Assets**. The other samples do not work without it.
3. Import the samples that you want to try.
4. Open a scene in `Assets/Samples/OpenIK/<version>/` and press Play.

| Sample | Shows |
| --- | --- |
| Sample Chains | Chains with joint limits, speed limits, poles, and branches |
| Robotic Painter | A robot arm that paints with the Jacobian solver |
| Spider Walker | A spider that walks over hills on four FABRIK legs |
| Humanoid Walker | A robot that walks, runs, and aims with Leg Grounder, Two Bone, and Aim IK |

For the controls, see the [sample guide](Documentation~/samples.md).

The [HK MP5SD model by TastyTony](Samples~/Shared%20Assets/Models/HK%20MP5SD/Source.txt) is licensed under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/).

## Documentation

- [Getting started](Documentation~/getting-started.md): your first chain, joint limits, and bend direction.
- [Humanoid guide](Documentation~/humanoid-guide.md): foot placement, aiming, and posing for a character.
- [Core reference](Documentation~/core-reference.md): solvers, joints, scripting, editor tools, and troubleshooting.
- [Samples](Documentation~/samples.md): scenes and controls.
- [Changelog](CHANGELOG.md): changes in each release.

## Development

To work on OpenIK, clone the repository outside your Unity project.
In the Package Manager, select **+ > Install package from disk** and choose the `package.json` file.

To run the tests, install the Unity Test Framework and add `"com.wouterapts.openik"` to the `testables` array in `Packages/manifest.json`.
Then run the OpenIK EditMode tests from **Window > General > Test Runner**.

## License

The package code is available under the [MIT license](LICENSE.md).
