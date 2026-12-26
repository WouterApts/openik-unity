# Samples

The samples need a Unity 6 project with URP. OpenIK itself does not need URP.

## Import

1. In the Package Manager, select **OpenIK** and open **Samples**.
2. Import **Shared Assets**. The other samples do not work without it.
3. Import the samples that you want to try.
4. Open a scene in `Assets/Samples/OpenIK/<version>/` and press Play.
5. If the scene has keyboard controls, click the Game view to focus it.

If you update OpenIK, import **Shared Assets** again before the other samples.
The samples work with the Input Manager and the Input System package.
If the colors look wrong, set **Color Space** to **Linear** in **Project Settings > Player > Other Settings**.

## Sample Chains

`Basic Chains.unity` has eight labeled chains.
They show hinges, ball sockets, sliders, speed limits, and poles with the FABRIK, CCD, Jacobian, and Two Bone solvers.

`Multi FABRIK Chains.unity` has two rigs with branches.
The left rig uses **Rigid** junctions, so its branches turn together.
The right rig uses **Point** junctions, so each branch turns independently.

In Play mode, move the white targets in the Scene view.
These chains always draw their gizmos. If the Scene view is slow, turn off **Gizmos**.

## Humanoid Walker

`Humanoid Walker.unity` has a robot that walks and runs over stairs, slopes, and uneven ground.
Leg Grounder places its feet, Aim IK points its weapon and head, and Two Bone solvers keep its hands on the weapon.

| Control | Action |
| --- | --- |
| `WASD` or arrow keys | Move |
| `Shift` | Run (not while you aim) |
| Right mouse button (hold) | Look around, and aim if the weapon is equipped |
| Left mouse button | Fire the equipped weapon |
| `E` or mouse wheel | Equip or stow the weapon |
| `R` | Return to the start |

To see the original animation, turn off **Leg Grounder** in the Game view panel.
The panel also has slow motion and a wireframe of the animated feet.
To build a similar character, read the [Humanoid guide](humanoid-guide.md).

## Robotic Painter

`Robotic Painter.unity` has a robot arm that paints on a canvas with the Jacobian solver.

| Control | Action |
| --- | --- |
| Left mouse button (hold) | Paint on the canvas |
| Left mouse button on a bucket | Pick up that color |
| Right mouse button (hold) | Orbit the camera |
| Mouse wheel | Zoom |
| `R` | Clear the canvas |
| `P` | Draw the portrait |
| `Esc` | Stop the portrait and return to free painting |

When the arm picks up paint, its joints obey [speed limits](core-reference.md#joint-speed-limits) and arrive together. This makes the motion look more natural.

## Spider Walker

`IK Spider.unity` has a spider that walks over hills on four FABRIK legs.

| Control | Action |
| --- | --- |
| `W` / `S` or Up / Down | Move forward or backward |
| `A` / `D` or Left / Right | Turn |
| Right mouse button (hold) | Look around |

To change the walk, edit **Step Threshold**, **Step Height**, and **Step Duration** on the `Leg Stepper` objects.
