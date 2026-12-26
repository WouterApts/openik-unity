using System.Collections.Generic;
using UnityEngine;
using UnityEngine.Rendering;

namespace OpenIK.Showcase
{
    /// <summary>One walk of the aiming blend tree: its direction and the speed of its feet.</summary>
    [System.Serializable]
    public struct AimWalkDirection
    {
        [Tooltip("Direction of the walk, in degrees clockwise from forward.")]
        public float angle;
        [Tooltip("Speed of the walk, in meters per second, as placed in the blend tree.")]
        [Min(0.1f)] public float speed;
    }

    /// <summary>Moves the robot with a Character Controller and drives its locomotion blend tree.</summary>
    [DefaultExecutionOrder(-50)] // Capture the animated feet in LateUpdate before LegGrounder runs.
    [RequireComponent(typeof(CharacterController))]
    public class OpenIKBotWalker : MonoBehaviour
    {
        [Header("Rig")]
        public Animator animator;
        [Tooltip("Fits the animated legs to the ground after the Animator evaluates.")]
        public LegGrounder grounder;
        [Tooltip("Movement input is relative to this camera. Uses the main camera when empty.")]
        public Transform viewCamera;

        [Header("Movement")]
        [Tooltip("Speed of the walk clip, in meters per second.")]
        [Min(0.1f)] public float walkSpeed = 1.25f;
        [Tooltip("Speed of the run clip, in meters per second.")]
        [Min(0.1f)] public float runSpeed = 5.1f;
        [Tooltip("The walks of the aiming blend tree, as placed in it. Aiming does not run.")]
        public AimWalkDirection[] aimWalks =
        {
            new() { angle = 0f, speed = 1.3f },
            new() { angle = 90f, speed = 1.3f },
            new() { angle = 180f, speed = 1.3f },
            new() { angle = -90f, speed = 1.3f }
        };
        [Tooltip("Smooths the aiming blend input, in seconds.")]
        [Min(0f)] public float aimDirectionBlend = 0.1f;
        [Min(0.1f)] public float acceleration = 5f;
        [Tooltip("Maximum turn rate, in degrees per second.")]
        [Min(0.1f)] public float turnSpeed = 240f;
        [Tooltip("Smooths the body height when the capsule steps up or down a ledge, in seconds.")]
        [Min(0.01f)] public float stepSmoothTime = 0.12f;

        [Header("Body lean")]
        [Tooltip("The bone that leans, at the base of the upper body. Uses the Avatar's Spine when empty.")]
        public Transform leanBone;
        [Tooltip("Forward lean while walking uphill, in degrees per degree of climb.")]
        [Min(0f)] public float walkClimbLean = 0.35f;
        [Tooltip("Forward lean while running uphill, in degrees per degree of climb.")]
        [Min(0f)] public float runClimbLean = 0.6f;
        [Tooltip("Backward lean while moving downhill, in degrees per degree of descent.")]
        [Min(0f)] public float descentLean = 0.15f;
        [Tooltip("Lean into speeding up and slowing down, in degrees per m/s².")]
        [Min(0f)] public float accelerationLean = 0.8f;
        [Tooltip("Sideways lean into turns, as a share of the angle that would balance the turn.")]
        [Range(0f, 1f)] public float turnLean = 0.35f;
        [Tooltip("The furthest the upper body leans, in degrees.")]
        [Range(0f, 30f)] public float maxLean = 12f;
        [Tooltip("Smooths the lean, in seconds.")]
        [Min(0.01f)] public float leanSmoothTime = 0.25f;

        [Header("Foot placement")]
        [Tooltip("Blends the Leg Grounder in or out.")]
        public bool footIK = true;
        public bool showControls = true;

        [Header("Debug view")]
        public bool showAnimatedFeet;
        public bool slowMotion;
        [Range(0.05f, 1f)] public float slowMotionSpeed = 0.25f;

        private static readonly int SpeedHash = Animator.StringToHash("Speed");
        private static readonly int PlaybackHash = Animator.StringToHash("Playback");
        private static readonly int AimingHash = Animator.StringToHash("Aiming");
        private static readonly int MoveXHash = Animator.StringToHash("MoveX");
        private static readonly int MoveZHash = Animator.StringToHash("MoveZ");
        private CharacterController controller;
        private RobotAimController aim;
        private Vector3 velocity, spawnPosition;
        private Quaternion spawnRotation;
        private float verticalSpeed, turnVelocity;
        private float visualOffset, visualVelocity;
        private Vector3 visualRestPosition;
        private bool overrideInput, running;
        private Vector2 input;
        private GUIStyle textStyle;
        private Vector3[] animatedAnkles, animatedToes;
        private bool capturedFeet, controlsTimeScale;
        private float previousTimeScale, previousFixedDeltaTime;
        // Layout of the controls panel, in pixels on a screen that is 1080 pixels high.
        private const float PanelMargin = 16f;
        private const float PanelPadding = 12f;
        private const float PanelWidth = 240f;
        private const float RowHeight = 22f;
        private const float KeyWidth = 100f;
        private const float SectionGap = 10f;
        private const float CheckboxSize = 14f;
        private const int ToggleCount = 3;
        private static readonly Color PanelColor = new(0f, 0f, 0f, 0.5f);
        private static readonly Color KeyColor = new(1f, 1f, 1f, 0.6f);
        private static readonly Color AnimationColor = new(0.2f, 0.9f, 1f);
        private static readonly Color SolvedColor = new(1f, 0.65f, 0.15f);
        private List<FootWireframe> footWireframes;
        private Material wireframeMaterial;

        // The capsule's smoothed climb and ground speeds, for the climb lean, and the body's previous
        // velocity and heading, for the lean into speed changes and turns.
        private float climbSpeed, groundSpeed;
        private Vector3 previousVelocity;
        private float previousYaw;
        private Vector2 lean, leanVelocity;
        private const float ClimbSmoothTime = 0.3f;

        private sealed class FootWireframe
        {
            public SkinnedMeshRenderer source;
            public Mesh mesh;
            public int[] edges;
        }

        private void Awake()
        {
            controller = GetComponent<CharacterController>();
            aim = GetComponent<RobotAimController>();
            if (animator)
            {
                visualRestPosition = animator.transform.localPosition;
            }
            spawnPosition = transform.position;
            spawnRotation = transform.rotation;
        }

        private void OnEnable()
        {
            if (!viewCamera && Camera.main)
            {
                viewCamera = Camera.main.transform;
            }
            ResetMotion();
        }

        private void OnDisable()
        {
            if (animator)
            {
                animator.transform.localPosition = visualRestPosition;
            }
            capturedFeet = false;
            RestoreTimeScale();
        }

        /// <summary>Moves the robot from a script instead of the keyboard, relative to the camera.</summary>
        /// <param name="movement">Horizontal and forward movement, clamped to unit length.</param>
        /// <param name="run">Whether to use the running speed. Ignored while aiming.</param>
        public void SetMovementInput(Vector2 movement, bool run)
        {
            overrideInput = true;
            input = Vector2.ClampMagnitude(movement, 1f);
            running = run;
        }

        /// <summary>Returns movement control to the keyboard.</summary>
        public void ClearMovementInput() => overrideInput = false;

        /// <summary>Moves the robot to a new pose and clears its motion and smoothing state.</summary>
        /// <param name="position">World position of the capsule's base.</param>
        /// <param name="rotation">World rotation. Only the heading is used.</param>
        public void Teleport(Vector3 position, Quaternion rotation)
        {
            controller.enabled = false;
            transform.SetPositionAndRotation(position, Quaternion.Euler(0f, rotation.eulerAngles.y, 0f));
            controller.enabled = true;
            ResetMotion();
        }

        private void ResetMotion()
        {
            velocity = Vector3.zero;
            verticalSpeed = 0f;
            turnVelocity = 0f;
            visualOffset = 0f;
            visualVelocity = 0f;
            climbSpeed = 0f;
            groundSpeed = 0f;
            previousVelocity = Vector3.zero;
            previousYaw = transform.eulerAngles.y;
            lean = Vector2.zero;
            leanVelocity = Vector2.zero;
            if (animator)
            {
                animator.transform.localPosition = visualRestPosition;
            }
            if (grounder)
            {
                grounder.ResetState();
            }
        }

        private void Update()
        {
            UpdateSlowMotion();
            if (!animator)
            {
                return;
            }
            float dt = Time.deltaTime;
            if (dt <= 0f)
            {
                return;
            }

            Vector2 move = overrideInput ? input : Vector2.ClampMagnitude(SampleInput.Move, 1f);
            bool run = overrideInput ? running : SampleInput.Run;
            Vector3 forward = viewCamera ? Vector3.ProjectOnPlane(viewCamera.forward, Vector3.up).normalized : Vector3.forward;
            Vector3 right = Vector3.Cross(Vector3.up, forward);
            bool aiming = aim && aim.isActiveAndEnabled && aim.Aiming;
            float movementSpeed;
            if (aiming)
            {
                AimBlend aimWalk = AimWalk(move);
                movementSpeed = aimWalk.speed;
            }
            else
            {
                movementSpeed = run ? runSpeed : walkSpeed;
            }
            Vector3 desired = (forward * move.y + right * move.x) * movementSpeed;
            // The aiming blend tree only walks, so aiming brakes a run quickly instead of sliding the walk.
            bool brakeRun = aiming && velocity.magnitude > FastestAimWalk();
            float rate = brakeRun ? acceleration * 3f : acceleration;
            velocity = Vector3.MoveTowards(velocity, desired, rate * dt);
            bool moving = velocity.sqrMagnitude > 0.0025f;
            float bodyYaw = transform.eulerAngles.y;
            float targetYaw = moving ? Quaternion.LookRotation(velocity).eulerAngles.y : bodyYaw;
            // While aiming, face the camera when moving. When standing still, keep the heading unless
            // GetBodyYaw turns the body.
            if (aiming)
            {
                targetYaw = moving ? Quaternion.LookRotation(forward).eulerAngles.y : bodyYaw;
            }
            if (aim && aim.isActiveAndEnabled)
            {
                targetYaw = aim.GetBodyYaw(bodyYaw, targetYaw);
            }
            if (moving || Mathf.Abs(Mathf.DeltaAngle(bodyYaw, targetYaw)) > 0.01f)
            {
                float yaw = Mathf.SmoothDampAngle(bodyYaw, targetYaw, ref turnVelocity, 0.14f, turnSpeed, dt);
                transform.rotation = Quaternion.Euler(0f, yaw, 0f);
            }
            else
            {
                turnVelocity = Mathf.MoveTowards(turnVelocity, 0f, turnSpeed * dt * 4f);
            }

            if (controller.isGrounded && verticalSpeed < 0f)
            {
                verticalSpeed = -2f;
            }
            verticalSpeed = Mathf.Max(verticalSpeed - 20f * dt, -30f);
            Vector3 before = transform.position;
            bool wasGrounded = controller.isGrounded;
            controller.Move((velocity + Vector3.up * verticalSpeed) * dt);
            if (wasGrounded && !controller.isGrounded && verticalSpeed <= 0f)
            {
                SnapDown();
            }

            // Smooth ledge height changes. Probe below the capsule to distinguish slopes from step edges.
            Vector3 moved = transform.position - before;
            float horizontal = new Vector2(moved.x, moved.z).magnitude;
            float slopeRise = horizontal * Mathf.Tan(GroundSlope() * Mathf.Deg2Rad) + 0.002f;
            float slopeMovement = Mathf.Clamp(moved.y, -slopeRise, slopeRise);
            float stepMovement = moved.y - slopeMovement;
            visualOffset = Mathf.Clamp(visualOffset - stepMovement, -0.4f, 0.4f);
            visualOffset = Mathf.SmoothDamp(visualOffset, 0f, ref visualVelocity, stepSmoothTime, Mathf.Infinity, dt);
            animator.transform.localPosition = visualRestPosition + Vector3.up * visualOffset;

            float speed = horizontal / dt;
            Vector3 horizontalVelocity = new Vector3(moved.x, 0f, moved.z) / dt;
            Vector3 localVelocity = transform.InverseTransformDirection(horizontalVelocity);
            animator.SetBool(AimingHash, aiming);
            float directionBlend = aiming ? aimDirectionBlend : 0.08f;
            Vector2 blend = new Vector2(localVelocity.x, localVelocity.z);
            if (aiming)
            {
                // The share of full speed in this direction places the blend input between the idle and the rim.
                AimBlend walk = AimWalk(blend);
                float share = walk.speed > 0f ? Mathf.Clamp01(blend.magnitude / walk.speed) : 0f;
                blend = walk.input * share;
            }
            animator.SetFloat(MoveXHash, blend.x, directionBlend, dt);
            animator.SetFloat(MoveZHash, blend.y, directionBlend, dt);
            animator.SetFloat(SpeedHash, speed, 0.08f, dt);
            float playback = speed < walkSpeed ? Mathf.Clamp(speed / walkSpeed, 0.45f, 1f) : 1f;
            animator.SetFloat(PlaybackHash, playback);
            if (grounder)
            {
                float grounderWeight = footIK ? 1f : 0f;
                grounder.Weight = Mathf.MoveTowards(grounder.Weight, grounderWeight, 4f * dt);
            }
            UpdateLean(moved, dt);

            if ((!overrideInput && SampleInput.GetKeyDown(KeyCode.R)) || transform.position.y < -10f)
            {
                Teleport(spawnPosition, spawnRotation);
            }
        }

        private struct AimBlend
        {
            public Vector2 input;
            public float speed;
        }

        // Match movement to the blended foot velocity to avoid sliding. Direction is (right, forward).
        private AimBlend AimWalk(Vector2 direction)
        {
            bool noWalks = aimWalks == null || aimWalks.Length == 0;
            if (direction.sqrMagnitude < 1e-6f || noWalks)
            {
                return new AimBlend();
            }
            direction.Normalize();
            float angle = Mathf.Atan2(direction.x, direction.y) * Mathf.Rad2Deg;
            int before = 0;
            int after = 0;
            float beforeGap = 360f;
            float afterGap = 360f;
            for (int i = 0; i < aimWalks.Length; i++)
            {
                // Clockwise angle from the walk to the direction, and from the direction to the walk.
                float behind = Mathf.Repeat(angle - aimWalks[i].angle, 360f);
                float ahead = Mathf.Repeat(aimWalks[i].angle - angle, 360f);
                if (behind < beforeGap)
                {
                    beforeGap = behind;
                    before = i;
                }
                if (ahead < afterGap)
                {
                    afterGap = ahead;
                    after = i;
                }
            }
            AimWalkDirection first = aimWalks[before];
            AimWalkDirection second = aimWalks[after];
            Vector2 firstFeet = AimDirection(first.angle) * first.speed;
            Vector2 secondFeet = AimDirection(second.angle) * second.speed;
            // The weight of the second walk at which the mixed feet move along the direction.
            float firstCross = Cross(direction, firstFeet);
            float secondCross = Cross(direction, secondFeet);
            float weight = 0f;
            bool between = before != after && !Mathf.Approximately(firstCross, secondCross);
            if (between)
            {
                weight = Mathf.Clamp01(firstCross / (firstCross - secondCross));
            }
            float span = beforeGap + afterGap;
            float blendAngle = first.angle + weight * span;
            float blendSpeed = Mathf.Lerp(first.speed, second.speed, weight);
            Vector2 input = AimDirection(blendAngle) * blendSpeed;
            float speed = Vector2.Lerp(firstFeet, secondFeet, weight).magnitude;
            return new AimBlend { input = input, speed = speed };
        }

        private float FastestAimWalk()
        {
            float fastest = 0f;
            foreach (AimWalkDirection walk in aimWalks)
            {
                fastest = Mathf.Max(fastest, walk.speed);
            }
            return fastest;
        }

        private static Vector2 AimDirection(float degrees)
        {
            float radians = degrees * Mathf.Deg2Rad;
            return new Vector2(Mathf.Sin(radians), Mathf.Cos(radians));
        }

        private static float Cross(Vector2 a, Vector2 b) => a.x * b.y - a.y * b.x;

        private void UpdateSlowMotion()
        {
            if (!slowMotion)
            {
                RestoreTimeScale();
                return;
            }

            if (!controlsTimeScale)
            {
                previousTimeScale = Time.timeScale;
                previousFixedDeltaTime = Time.fixedDeltaTime;
                controlsTimeScale = true;
            }
            float speed = Mathf.Clamp(slowMotionSpeed, 0.05f, 1f);
            Time.timeScale = previousTimeScale * speed;
            Time.fixedDeltaTime = previousFixedDeltaTime * speed;
        }

        private void RestoreTimeScale()
        {
            if (!controlsTimeScale)
            {
                return;
            }
            Time.timeScale = previousTimeScale;
            Time.fixedDeltaTime = previousFixedDeltaTime;
            controlsTimeScale = false;
        }

        // Blend lean from slope, acceleration, and turning. X is forward lean, Y sideways, in degrees.
        private void UpdateLean(Vector3 moved, float dt)
        {
            float blend = 1f - Mathf.Exp(-dt / ClimbSmoothTime);
            Vector3 across = new Vector3(moved.x, 0f, moved.z);
            float speed = across.magnitude / dt;
            climbSpeed = Mathf.Lerp(climbSpeed, moved.y / dt, blend);
            groundSpeed = Mathf.Lerp(groundSpeed, speed, blend);
            // Standing still or shuffling does not count as climbing.
            float climb = climbSpeed / Mathf.Max(groundSpeed, 0.5f * walkSpeed);
            float climbDegrees = Mathf.Atan(climb) * Mathf.Rad2Deg;
            float moving = Mathf.InverseLerp(0f, walkSpeed, groundSpeed);
            float runShare = Mathf.InverseLerp(walkSpeed, runSpeed, groundSpeed);
            float slopeLean;
            if (climbDegrees > 0f)
            {
                float climbLean = Mathf.Lerp(walkClimbLean, runClimbLean, runShare);
                slopeLean = climbDegrees * climbLean * moving;
            }
            else
            {
                slopeLean = climbDegrees * descentLean * moving;
            }

            Vector3 acceleration = (velocity - previousVelocity) / dt;
            previousVelocity = velocity;
            float forwardAcceleration = Vector3.Dot(acceleration, transform.forward);
            float speedLean = forwardAcceleration * accelerationLean;

            // A turn to the right has a positive yaw rate and leans the body right.
            float yaw = transform.eulerAngles.y;
            float yawRate = Mathf.DeltaAngle(previousYaw, yaw) * Mathf.Deg2Rad / dt;
            previousYaw = yaw;
            float sideAcceleration = speed * yawRate;
            float balance = Mathf.Atan(sideAcceleration / 9.81f) * Mathf.Rad2Deg;
            float sideLean = balance * turnLean;

            Vector2 target = new Vector2(slopeLean + speedLean, sideLean);
            target = Vector2.ClampMagnitude(target, maxLean);
            lean = Vector2.SmoothDamp(lean, target, ref leanVelocity, leanSmoothTime, Mathf.Infinity, dt);
        }

        // Turns the lean bone after the Animator writes its pose and before the Leg Grounder runs. The legs
        // hang from the hips, so the lean does not move the feet.
        private void ApplyLean()
        {
            Transform bone = leanBone;
            if (bone == null && animator != null && animator.isHuman)
            {
                bone = animator.GetBoneTransform(HumanBodyBones.Spine);
            }
            if (bone == null || lean.sqrMagnitude < 1e-6f)
            {
                return;
            }
            Quaternion forward = Quaternion.AngleAxis(lean.x, transform.right);
            Quaternion side = Quaternion.AngleAxis(-lean.y, transform.forward);
            bone.rotation = side * forward * bone.rotation;
        }

        private void LateUpdate()
        {
            ApplyLean();
            capturedFeet = false;
            if (!showAnimatedFeet || !grounder)
            {
                return;
            }
            int count = grounder.Legs.Count;
            if (animatedAnkles == null || animatedAnkles.Length != count)
            {
                animatedAnkles = new Vector3[count];
                animatedToes = new Vector3[count];
            }
            for (int i = 0; i < count; i++)
            {
                LegGrounder.Leg leg = grounder.Legs[i];
                if (!leg.solver || leg.solver.ChainJoints.Count == 0)
                {
                    continue;
                }
                var joints = leg.solver.ChainJoints;
                animatedAnkles[i] = joints[joints.Count - 1].position;
                animatedToes[i] = leg.toes ? leg.toes.position : animatedAnkles[i];
            }
            capturedFeet = true;
            DrawAnimatedFootMeshes();
        }

        private void DrawAnimatedFootMeshes()
        {
            if (footWireframes == null)
            {
                InitializeFootWireframes();
            }
            if (!wireframeMaterial)
            {
                return;
            }
            foreach (FootWireframe foot in footWireframes)
            {
                if (!foot.source || !foot.source.enabled)
                {
                    continue;
                }
                // Bake before grounding changes the bones. Rendering later still shows this animation pose.
                foot.source.BakeMesh(foot.mesh);
                foot.mesh.subMeshCount = 1;
                foot.mesh.SetIndices(foot.edges, MeshTopology.Lines, 0);
                Graphics.DrawMesh(foot.mesh, foot.source.transform.localToWorldMatrix, wireframeMaterial,
                    gameObject.layer, null, 0, null, ShadowCastingMode.Off, false);
            }
        }

        private void InitializeFootWireframes()
        {
            footWireframes = new List<FootWireframe>();
            Shader shader = Resources.Load<Shader>("AnimatedFeetWireframe");
            if (!shader || !animator)
            {
                return;
            }
            wireframeMaterial = new Material(shader) { hideFlags = HideFlags.HideAndDontSave };
            wireframeMaterial.color = AnimationColor;
            foreach (SkinnedMeshRenderer source in animator.GetComponentsInChildren<SkinnedMeshRenderer>())
            {
                if (!source.sharedMesh)
                {
                    continue;
                }
                Transform[] bones = source.bones;
                var footBones = new bool[bones.Length];
                for (int b = 0; b < bones.Length; b++)
                {
                    foreach (LegGrounder.Leg leg in grounder.Legs)
                    {
                        if (!leg.solver || leg.solver.ChainJoints.Count == 0 || !bones[b])
                        {
                            continue;
                        }
                        var joints = leg.solver.ChainJoints;
                        Transform ankle = joints[joints.Count - 1];
                        if (bones[b] == ankle || bones[b].IsChildOf(ankle))
                        {
                            footBones[b] = true;
                        }
                    }
                }
                BoneWeight[] weights = source.sharedMesh.boneWeights;
                var selected = new bool[weights.Length];
                bool hasFeet = false;
                for (int v = 0; v < weights.Length; v++)
                {
                    BoneWeight w = weights[v];
                    float influence = (footBones[w.boneIndex0] ? w.weight0 : 0f)
                        + (footBones[w.boneIndex1] ? w.weight1 : 0f)
                        + (footBones[w.boneIndex2] ? w.weight2 : 0f)
                        + (footBones[w.boneIndex3] ? w.weight3 : 0f);
                    selected[v] = influence >= 0.5f;
                    hasFeet |= selected[v];
                }
                if (!hasFeet)
                {
                    continue;
                }

                var mesh = new Mesh { name = "Animated feet wireframe", hideFlags = HideFlags.HideAndDontSave };
                mesh.MarkDynamic();
                source.BakeMesh(mesh);
                int[] triangles = mesh.triangles;
                var edges = new List<int>();
                var unique = new HashSet<ulong>();
                for (int t = 0; t < triangles.Length; t += 3)
                {
                    int a = triangles[t];
                    int b = triangles[t + 1];
                    int c = triangles[t + 2];
                    if (!selected[a] || !selected[b] || !selected[c])
                    {
                        continue;
                    }
                    AddEdge(a, b);
                    AddEdge(b, c);
                    AddEdge(c, a);
                }
                footWireframes.Add(new FootWireframe { source = source, mesh = mesh, edges = edges.ToArray() });

                void AddEdge(int a, int b)
                {
                    ulong key = ((ulong)(uint)Mathf.Min(a, b) << 32) | (uint)Mathf.Max(a, b);
                    if (!unique.Add(key))
                    {
                        return;
                    }
                    edges.Add(a);
                    edges.Add(b);
                }
            }
        }

        private void OnDestroy()
        {
            if (footWireframes != null)
            {
                foreach (FootWireframe foot in footWireframes)
                {
                    Destroy(foot.mesh);
                }
            }
            if (wireframeMaterial)
            {
                Destroy(wireframeMaterial);
            }
        }

        private void DrawDebugView()
        {
            if (Event.current.type != EventType.Repaint || !grounder)
            {
                return;
            }
            Camera camera = viewCamera ? viewCamera.GetComponent<Camera>() : Camera.main;
            if (!camera)
            {
                return;
            }
            if (!showAnimatedFeet || !capturedFeet || animatedAnkles.Length != grounder.Legs.Count)
            {
                return;
            }
            for (int i = 0; i < grounder.Legs.Count; i++)
            {
                LegGrounder.Leg leg = grounder.Legs[i];
                if (!leg.solver || leg.solver.ChainJoints.Count == 0)
                {
                    continue;
                }
                var joints = leg.solver.ChainJoints;
                Vector3 solved = joints[joints.Count - 1].position;
                DrawWorldLine(camera, animatedAnkles[i], solved, Color.white);
                DrawWorldLine(camera, animatedAnkles[i], animatedToes[i], AnimationColor, 3f);
                if (leg.toes)
                {
                    DrawWorldLine(camera, solved, leg.toes.position, SolvedColor, 3f);
                }
                DrawFootMarker(camera, animatedAnkles[i], AnimationColor, 9f);
                DrawFootMarker(camera, solved, SolvedColor, 5f);
            }
        }

        private static void DrawFootMarker(Camera camera, Vector3 position, Color color, float radius)
        {
            Vector3 point = camera.WorldToScreenPoint(position);
            if (point.z <= camera.nearClipPlane)
            {
                return;
            }
            Vector2 center = new(point.x, Screen.height - point.y);
            DrawScreenLine(center - Vector2.right * radius, center + Vector2.right * radius, color, 2f);
            DrawScreenLine(center - Vector2.up * radius, center + Vector2.up * radius, color, 2f);
        }

        private static void DrawWorldLine(Camera camera, Vector3 from, Vector3 to, Color color, float width = 1f)
        {
            Vector3 a = camera.WorldToScreenPoint(from);
            Vector3 b = camera.WorldToScreenPoint(to);
            if (a.z <= camera.nearClipPlane || b.z <= camera.nearClipPlane)
            {
                return;
            }
            DrawScreenLine(new Vector2(a.x, Screen.height - a.y), new Vector2(b.x, Screen.height - b.y), color, width);
        }

        private static void DrawScreenLine(Vector2 from, Vector2 to, Color color, float width)
        {
            Vector2 delta = to - from;
            if (delta.sqrMagnitude < 0.01f)
            {
                return;
            }
            Matrix4x4 matrix = GUI.matrix;
            Color previousColor = GUI.color;
            GUI.color = color;
            GUIUtility.RotateAroundPivot(Mathf.Atan2(delta.y, delta.x) * Mathf.Rad2Deg, from);
            GUI.DrawTexture(new Rect(from.x, from.y - width * 0.5f, delta.magnitude, width), Texture2D.whiteTexture);
            GUI.matrix = matrix;
            GUI.color = previousColor;
        }

        // The slope of the ground straight below the capsule, in degrees, up to the slope it can walk.
        private float GroundSlope()
        {
            Vector3 origin = transform.position + controller.center;
            float reach = controller.height * 0.5f + controller.stepOffset + controller.skinWidth;
            if (!Physics.Raycast(origin, Vector3.down, out RaycastHit hit, reach, Physics.DefaultRaycastLayers, QueryTriggerInteraction.Ignore))
            {
                return 0f;
            }
            return Mathf.Min(Vector3.Angle(hit.normal, Vector3.up), controller.slopeLimit);
        }

        // Keeps the capsule on the ground when it walks off a step it could also have climbed.
        private void SnapDown()
        {
            float radius = controller.radius;
            Vector3 origin = transform.position + controller.center + Vector3.down * (controller.height * 0.5f - radius);
            float reach = controller.stepOffset + controller.skinWidth;
            if (Physics.SphereCast(origin, radius * 0.95f, Vector3.down, out RaycastHit hit, reach, Physics.DefaultRaycastLayers, QueryTriggerInteraction.Ignore)
                && Vector3.Angle(hit.normal, Vector3.up) <= controller.slopeLimit)
            {
                controller.Move(Vector3.down * hit.distance);
                verticalSpeed = -2f;
            }
        }

        private void OnGUI()
        {
            DrawDebugView();
            if (aim && aim.Aiming)
            {
                Color oldColor = GUI.color;
                GUI.color = aim.AimError < 2f ? Color.white : new Color(1f, 0.65f, 0.15f);
                float x = Screen.width * 0.5f;
                float y = Screen.height * 0.5f;
                GUI.DrawTexture(new Rect(x - 7f, y - 1f, 14f, 2f), Texture2D.whiteTexture);
                GUI.DrawTexture(new Rect(x - 1f, y - 7f, 2f, 14f), Texture2D.whiteTexture);
                GUI.color = oldColor;
            }
            if (showControls)
            {
                DrawControls();
            }
        }

        /// <summary>The area of the controls panel in GUI coordinates, with the origin at the top left of the screen.</summary>
        public Rect ControlsRect
        {
            get
            {
                float scale = PanelScale();
                float rows = ControlCount() + ToggleCount;
                float height = PanelPadding * 2f + rows * RowHeight + SectionGap;
                return new Rect(PanelMargin * scale, PanelMargin * scale, PanelWidth * scale, height * scale);
            }
        }

        // Enlarges the panel on high-resolution screens so the text stays readable.
        private static float PanelScale()
        {
            return Mathf.Max(1f, Screen.height / 1080f);
        }

        private int ControlCount()
        {
            return aim ? 6 : 4;
        }

        private void DrawControls()
        {
            float scale = PanelScale();
            if (textStyle == null)
            {
                textStyle = new GUIStyle
                {
                    font = PanelFont(),
                    alignment = TextAnchor.MiddleLeft,
                    normal = { textColor = Color.white }
                };
            }
            textStyle.fontSize = Mathf.RoundToInt(14f * scale);

            Rect panel = ControlsRect;
            DrawBox(panel, PanelColor, 0f, 4f * scale);
            float padding = PanelPadding * scale;
            Rect row = new Rect(panel.x + padding, panel.y + padding, panel.width - padding * 2f, RowHeight * scale);
            DrawControl(ref row, "WASD", "Move");
            DrawControl(ref row, "Shift", "Run");
            if (aim)
            {
                DrawControl(ref row, "Right mouse", "Look and aim");
                DrawControl(ref row, "Left mouse", "Fire");
                DrawControl(ref row, "E", "Equip or stow");
            }
            else
            {
                DrawControl(ref row, "Right mouse", "Look");
            }
            DrawControl(ref row, "R", "Reset");

            row.y += SectionGap * scale;
            footIK = DrawToggle(ref row, footIK, "Leg Grounder");
            showAnimatedFeet = DrawToggle(ref row, showAnimatedFeet, "Show animated feet");
            slowMotion = DrawToggle(ref row, slowMotion, "Slow motion");
        }

        // The built-in font is Arial, which Unity replaces with a bold font when it is not installed, as on Linux.
        private static Font PanelFont()
        {
            string[] installedFonts = Font.GetOSInstalledFontNames();
            string[] preferredFonts = { "Arial", "Liberation Sans" };
            foreach (string fontName in preferredFonts)
            {
                bool installed = System.Array.IndexOf(installedFonts, fontName) >= 0;
                if (installed)
                {
                    return Font.CreateDynamicFontFromOSFont(fontName, 14);
                }
            }
            return Resources.GetBuiltinResource<Font>("LegacyRuntime.ttf");
        }

        private void DrawControl(ref Rect row, string key, string action)
        {
            float keyWidth = KeyWidth * PanelScale();
            Color previousColor = GUI.color;
            GUI.color = KeyColor;
            GUI.Label(new Rect(row.x, row.y, keyWidth, row.height), key, textStyle);
            GUI.color = previousColor;
            GUI.Label(new Rect(row.x + keyWidth, row.y, row.width - keyWidth, row.height), action, textStyle);
            row.y += row.height;
        }

        private bool DrawToggle(ref Rect row, bool value, string label)
        {
            float scale = PanelScale();
            float size = CheckboxSize * scale;
            // The whole row is clickable. The checkbox and label are drawn on top of it.
            bool result = GUI.Toggle(row, value, GUIContent.none, GUIStyle.none);
            Rect box = new Rect(row.x, row.y + (row.height - size) * 0.5f, size, size);
            DrawBox(box, KeyColor, scale, 2f * scale);
            if (result)
            {
                float inset = 3f * scale;
                Rect mark = new Rect(box.x + inset, box.y + inset, size - inset * 2f, size - inset * 2f);
                DrawBox(mark, Color.white, 0f, scale);
            }
            float labelOffset = size + 8f * scale;
            GUI.Label(new Rect(row.x + labelOffset, row.y, row.width - labelOffset, row.height), label, textStyle);
            row.y += row.height;
            return result;
        }

        // Draws a filled box when the border width is zero, and an outline otherwise.
        private static void DrawBox(Rect rect, Color color, float borderWidth, float radius)
        {
            GUI.DrawTexture(rect, Texture2D.whiteTexture, ScaleMode.StretchToFill, true, 0f, color, borderWidth, radius);
        }
    }
}
