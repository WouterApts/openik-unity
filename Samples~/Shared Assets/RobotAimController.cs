using System.Collections.Generic;
using UnityEngine;

namespace OpenIK.Showcase
{
    /// <summary>One shot from the robot's weapon, reported after its raycast.</summary>
    public struct RobotShot
    {
        /// <summary>Where the shot left the barrel, in world space.</summary>
        public Vector3 origin;
        /// <summary>Direction of the aimed barrel.</summary>
        public Vector3 direction;
        /// <summary>Where the shot struck, or where it ends at the weapon's range when it hit nothing.</summary>
        public Vector3 point;
        /// <summary>Surface normal at the hit, or the reversed shot direction when it hit nothing.</summary>
        public Vector3 normal;
        /// <summary>The collider the shot struck, or null.</summary>
        public Collider collider;
    }

    /// <summary>Runs the robot's IK in order: legs, weapon aim, hand grips, and head aim. Also handles firing.</summary>
    [DefaultExecutionOrder(100)]
    public class RobotAimController : MonoBehaviour
    {
        [Header("Rig")]
        public OpenIKBotWalker walker;
        public Camera viewCamera;
        public Transform weaponPivot, weapon, muzzle, aimTarget, weaponUpTarget, headUpTarget;
        public AimIKSolver weaponAim, headAim;
        public TwoBoneIKSolver rightArm, leftArm;

        [Header("Controls")]
        [SerializeField] private bool equipped = true;
        [Min(0.01f)] public float aimBlendTime = 0.15f;
        [Tooltip("Time to raise the weapon from the ready pose to the aim pose, in seconds.")]
        [Min(0.01f)] public float raiseTime = 0.2f;
        [Min(1f)] public float range = 100f;
        public LayerMask hitLayers = Physics.DefaultRaycastLayers;

        [Header("Body turn")]
        [Tooltip("While aiming, the whole body turns once the target is more than this many degrees to either side of its " +
                 "facing, or sooner when the weapon cannot reach it, so the torso, weapon, and arms stay within their joint limits.")]
        [Range(0f, 90f)] public float bodyTurnAngle = 45f;
        [Tooltip("A body turn continues until the target is within this many degrees of the facing.")]
        [Range(0f, 90f)] public float bodyTurnSettleAngle = 10f;

        [Header("Shot feedback")]
        public GameObject muzzleFlash, impact;
        public LineRenderer tracer;
        [Min(0f)] public float shotInterval = 0.12f;
        [Tooltip("How far each shot pushes the weapon back, in meters.")]
        [Min(0f)] public float recoilDistance = 0.02f;
        [Tooltip("How far each shot tips the barrel up, in degrees.")]
        [Min(0f)] public float recoilAngle = 4f;
        [Tooltip("How far each shot pushes the trigger-side shoulder back, in meters. The chest turns and leans to follow it.")]
        [Min(0f)] public float shoulderRecoilDistance = 0.03f;
        [Tooltip("Time from a shot to the strongest kick, in seconds. The weapon settles back over about six times this.")]
        [Min(0.01f)] public float recoilTime = 0.04f;

        // The Animator holds the weapon: the Weapon Pose layer blends the ready and aim clips by WeaponRaise,
        // and the additive Chest Turn layer turns the chest for the aim pose.
        private const string WeaponPoseLayer = "Weapon Pose", ChestTurnLayer = "Chest Turn";
        private static readonly int WeaponRaiseHash = Animator.StringToHash("WeaponRaise");
        private const float ImpactHoldTime = 0.5f, ImpactFadeTime = 1f;
        // Barrel error, in degrees, above which the weapon counts as unable to reach the target.
        private const float AimShortfallAngle = 0.5f;
        private readonly List<(GameObject dot, Renderer renderer, float until)> impacts = new();
        private MaterialPropertyBlock impactProperties;
        private float aimWeight, raiseWeight, nextShot, flashUntil, lastScroll = float.NegativeInfinity;
        // Recoil spring: 0 at rest, about 1 at the peak of a single shot's kick.
        private float recoil, recoilVelocity;
        private Vector3 aimedMuzzlePosition, aimedMuzzleDirection;
        // The flash's authored pose on the barrel, and its pose at the last shot in the character's space.
        private Vector3 flashLocalPosition, pinnedFlashPosition;
        private Quaternion flashLocalRotation, pinnedFlashRotation;
        private int weaponPoseLayer = -1, chestTurnLayer = -1;
        private bool fireRequested, scriptedShot, ownsCursor, ownsRig, turningBody, aimFallsShort;
        private CursorLockMode previousCursorLock;
        private bool previousCursorVisible;
        private readonly UpdateMode[] solverModes = new UpdateMode[4];
        private readonly bool[] solverResets = new bool[4];

        public bool Equipped => equipped;
        public bool Aiming { get; private set; }
        /// <summary>
        /// When true, the weapon aims at Scripted Target and fires only on RequestShot, ignoring the mouse, the
        /// equip keys, and the view camera's aim.
        /// </summary>
        public bool ScriptedControl { get; set; }
        /// <summary>Whether the weapon is raised and aimed while Scripted Control is on.</summary>
        public bool ScriptedAiming { get; set; }
        /// <summary>World point the weapon aims at while Scripted Control is on.</summary>
        public Vector3 ScriptedTarget { get; set; }
        /// <summary>Raised after each shot's raycast, before the shot's effects are shown.</summary>
        public event System.Action<RobotShot> ShotFired;
        public int ShotCount { get; private set; }
        public bool LastShotHit { get; private set; }
        public Vector3 LastShotPoint { get; private set; }
        /// <summary>Angle in degrees between the aimed barrel and the target, measured before recoil.</summary>
        public float AimError { get; private set; }

        /// <summary>Returns the heading the body turns toward, keeping an aimed target within reach of the upper body.</summary>
        /// <param name="bodyYaw">Current body heading, in degrees.</param>
        /// <param name="desiredYaw">Heading the body turns toward when not aiming, such as its movement direction.</param>
        /// <returns>The heading to turn toward, in degrees.</returns>
        public float GetBodyYaw(float bodyYaw, float desiredYaw)
        {
            if (!Aiming || !TryGetTargetYaw(out float targetYaw))
            {
                turningBody = false;
                return desiredYaw;
            }

            // Past the turn angle, keep turning until the target is nearly in front again. Otherwise the body
            // would stop where the upper body can only just reach the target. The aim pose can leave the torso
            // less room on one side, so when the weapon falls short, turn the body straight toward the target.
            float offset = Mathf.Abs(Mathf.DeltaAngle(targetYaw, bodyYaw));
            if (offset > bodyTurnAngle || aimFallsShort)
            {
                turningBody = true;
            }
            else if (offset <= bodyTurnSettleAngle + 1f)
            {
                turningBody = false;
            }
            float limit = turningBody ? Mathf.Min(bodyTurnSettleAngle, bodyTurnAngle) : bodyTurnAngle;
            if (aimFallsShort)
            {
                limit = 0f;
            }
            return targetYaw + Mathf.Clamp(Mathf.DeltaAngle(targetYaw, desiredYaw), -limit, limit);
        }

        private bool TryGetTargetYaw(out float yaw)
        {
            yaw = 0f;
            if (!aimTarget) return false;
            Vector3 direction = Vector3.ProjectOnPlane(aimTarget.position - transform.position, Vector3.up);
            // A target at the feet has no clear heading, so use the camera's view direction.
            if (direction.sqrMagnitude < 1f && viewCamera) direction = Vector3.ProjectOnPlane(viewCamera.transform.forward, Vector3.up);
            if (direction.sqrMagnitude < 1e-6f) return false;
            yaw = Quaternion.LookRotation(direction).eulerAngles.y;
            return true;
        }

        // Puts the wrist target on the animated hand and the elbow pole out along the animated bend. The
        // target rides on the weapon and the pole on the chest, so after the aim solve moves them, the arm
        // solves back to the grip and bend the animation showed. A straight arm keeps its pole.
        private static void PlaceGripTarget(TwoBoneIKSolver arm)
        {
            var joints = arm.ChainJoints;
            arm.Target.SetPositionAndRotation(joints[2].position, joints[2].rotation);
            Vector3 reach = joints[2].position - joints[0].position;
            Vector3 bend = Vector3.ProjectOnPlane(joints[1].position - joints[0].position, reach);
            if (bend.sqrMagnitude < 1e-6f) return;
            for (int i = 0; i < arm.Poles.Count; i++)
                if (arm.Poles[i].Target) arm.Poles[i].Target.position = joints[1].position + bend;
        }

        private void OnEnable()
        {
            if (!Application.isPlaying) return;
            if (impact) impact.SetActive(false);
            if (muzzleFlash)
            {
                flashLocalPosition = muzzleFlash.transform.localPosition;
                flashLocalRotation = muzzleFlash.transform.localRotation;
            }
            if (!walker || !weaponAim || !headAim || !rightArm || !leftArm || !weaponPivot || !weapon || !muzzle || !aimTarget || !weaponUpTarget || !headUpTarget)
                return;
            if (!viewCamera) viewCamera = Camera.main;
            if (walker.animator)
            {
                weaponPoseLayer = walker.animator.GetLayerIndex(WeaponPoseLayer);
                chestTurnLayer = walker.animator.GetLayerIndex(ChestTurnLayer);
            }
            ownsRig = true;
            if (walker.grounder) walker.grounder.UpdateMode = GrounderUpdateMode.Manual;
            OpenIKSolverBase[] solvers = { weaponAim, rightArm, leftArm, headAim };
            for (int i = 0; i < solvers.Length; i++)
            {
                solverModes[i] = solvers[i].UpdateMode;
                solverResets[i] = solvers[i].ResetBeforeAnimation;
                solvers[i].UpdateMode = UpdateMode.Manual;
                // The Animator does not write Weapon aim pivot or UpperNeck when a clip holds their default
                // value, so without a reset each solve would build on the previous frame's aim.
                solvers[i].ResetBeforeAnimation = true;
            }
            SetEquipped(equipped);
        }

        private void OnDisable()
        {
            ReleaseCursor();
            foreach (var hit in impacts) if (hit.dot) Destroy(hit.dot);
            impacts.Clear();
            if (!ownsRig) return;
            ownsRig = false;
            if (viewCamera && viewCamera.TryGetComponent(out ThirdPersonFollowCamera followCamera)) followCamera.UseShoulderOffset = false;
            if (walker && walker.grounder) walker.grounder.UpdateMode = GrounderUpdateMode.LateUpdate;
            OpenIKSolverBase[] solvers = { weaponAim, rightArm, leftArm, headAim };
            for (int i = 0; i < solvers.Length; i++)
            {
                if (!solvers[i]) continue;
                solvers[i].UpdateMode = solverModes[i];
                solvers[i].ResetBeforeAnimation = solverResets[i];
            }
            SetWeaponLayers(0f, 0f);
            if (weapon) weapon.gameObject.SetActive(false);
            HideFeedback();
        }

        /// <summary>Fires one shot on the next update while Scripted Control is on and the shot interval allows it.</summary>
        public void RequestShot()
        {
            scriptedShot = true;
        }

        /// <summary>Shows or hides the weapon. Unequipping returns the arms and fingers to animation.</summary>
        /// <param name="value">Whether the robot holds its weapon.</param>
        public void SetEquipped(bool value)
        {
            equipped = value;
            if (viewCamera && viewCamera.TryGetComponent(out ThirdPersonFollowCamera followCamera)) followCamera.UseShoulderOffset = value;
            if (weapon) weapon.gameObject.SetActive(value);
            if (!value) { Aiming = false; aimWeight = raiseWeight = 0f; fireRequested = false; recoil = 0f; recoilVelocity = 0f; HideFeedback(); }
        }

        private void Update()
        {
            if (ScriptedControl)
            {
                UpdateScripted();
                return;
            }
            bool scroll = Mathf.Abs(SampleInput.mouseScrollDelta.y) > 0.01f;
            // One toggle per wheel gesture, including trackpads that send several consecutive frames.
            bool toggle = scroll && Time.unscaledTime - lastScroll > 0.2f;
            if (scroll) lastScroll = Time.unscaledTime;
            if (SampleInput.GetKeyDown(KeyCode.E) || toggle) SetEquipped(!equipped);
            bool orbit = SampleInput.GetMouseButton(1) && Application.isFocused;
            Aiming = equipped && orbit;
            if (orbit && !ownsCursor && !PointerOverControls())
            {
                previousCursorLock = Cursor.lockState; previousCursorVisible = Cursor.visible;
                ownsCursor = true; Cursor.lockState = CursorLockMode.Locked; Cursor.visible = false;
            }
            if (!orbit || SampleInput.GetKeyDown(KeyCode.Escape)) ReleaseCursor();
            aimWeight = Mathf.MoveTowards(aimWeight, Aiming ? 1f : 0f, Time.deltaTime / Mathf.Max(0.01f, aimBlendTime));
            raiseWeight = Mathf.MoveTowards(raiseWeight, Aiming ? 1f : 0f, Time.deltaTime / Mathf.Max(0.01f, raiseTime));
            fireRequested = equipped && SampleInput.GetMouseButtonDown(0) && !PointerOverControls();
            // Unequipped, the arms and fingers stay with the locomotion animation.
            float raise = Mathf.SmoothStep(0f, 1f, raiseWeight);
            SetWeaponLayers(equipped ? 1f : 0f, equipped ? raise : 0f);
        }

        private void UpdateScripted()
        {
            ReleaseCursor();
            Aiming = equipped && ScriptedAiming;
            float aimGoal = Aiming ? 1f : 0f;
            aimWeight = Mathf.MoveTowards(aimWeight, aimGoal, Time.deltaTime / Mathf.Max(0.01f, aimBlendTime));
            raiseWeight = Mathf.MoveTowards(raiseWeight, aimGoal, Time.deltaTime / Mathf.Max(0.01f, raiseTime));
            fireRequested = equipped && scriptedShot;
            scriptedShot = false;
            float hold = 0f;
            float raise = 0f;
            if (equipped)
            {
                hold = 1f;
                raise = Mathf.SmoothStep(0f, 1f, raiseWeight);
            }
            SetWeaponLayers(hold, raise);
        }

        // Set before the Animator evaluates this frame, so LateUpdate reads the weapon pose it produced.
        private void SetWeaponLayers(float hold, float raise)
        {
            Animator animator = walker ? walker.animator : null;
            if (!animator) return;
            if (weaponPoseLayer >= 0) animator.SetLayerWeight(weaponPoseLayer, hold);
            if (chestTurnLayer >= 0) animator.SetLayerWeight(chestTurnLayer, raise);
            animator.SetFloat(WeaponRaiseHash, raise);
        }

        private bool PointerOverControls()
        {
            if (ownsCursor || !walker || !walker.showControls) return false;
            Vector3 mouse = SampleInput.mousePosition;
            return walker.ControlsRect.Contains(new Vector2(mouse.x, Screen.height - mouse.y));
        }

        private void LateUpdate()
        {
            if (!walker || !weaponAim || !headAim || !rightArm || !leftArm || !viewCamera) return;
            float dt = Time.deltaTime;
            if (walker.grounder && walker.grounder.isActiveAndEnabled) walker.grounder.Step(dt);
            if (equipped)
            {
                PlaceGripTarget(rightArm);
                PlaceGripTarget(leftArm);
                if (ScriptedControl)
                {
                    aimTarget.position = ScriptedTarget;
                }
                else
                {
                    Ray ray = viewCamera.ViewportPointToRay(new Vector3(0.5f, 0.5f));
                    aimTarget.position = Physics.Raycast(ray, out RaycastHit hit, range, hitLayers, QueryTriggerInteraction.Ignore) ? hit.point : ray.GetPoint(range);
                }
                weaponUpTarget.position = muzzle.position + Vector3.up * 10f;
                Quaternion mount = weaponPivot.rotation;
                weaponAim.Weight = aimWeight;
                weaponAim.Step(dt);
                LimitGripReach(mount);
                // Read by GetBodyYaw next frame. Only a full-weight aim shows whether the target is out of reach.
                AimError = Vector3.Angle(muzzle.forward, aimTarget.position - muzzle.position);
                aimFallsShort = Aiming && aimWeight >= 1f && AimError > AimShortfallAngle;
                // Shots leave along the aimed barrel, so recoil moves the weapon without spreading the shots.
                aimedMuzzlePosition = muzzle.position;
                aimedMuzzleDirection = muzzle.forward;
                ApplyRecoil(dt);
                rightArm.Step(dt);
                leftArm.Step(dt);
                headUpTarget.position = headAim.AimTransform.position + Vector3.up * 10f;
                headAim.Weight = aimWeight;
                headAim.Step(dt);
                if (fireRequested && dt > 0f && Time.time >= nextShot) Fire();
            }
            else
            {
                aimFallsShort = false;
            }
            fireRequested = false;
            UpdateMuzzleFlash();
            if (tracer) tracer.enabled = equipped && Time.time < flashUntil;
            UpdateImpacts();
        }

        private void Fire()
        {
            nextShot = Time.time + shotInterval;
            flashUntil = Time.time + 0.05f;
            ShotCount++;
            // An impulse of e / recoilTime peaks the spring at 1 after recoilTime.
            recoilVelocity += Mathf.Exp(1f) / recoilTime;
            // Cast from the barrel, so nearby cover still blocks a shot at the center of the view.
            LastShotHit = Physics.Raycast(aimedMuzzlePosition, aimedMuzzleDirection, out RaycastHit hit, range, hitLayers, QueryTriggerInteraction.Ignore);
            LastShotPoint = LastShotHit ? hit.point : aimedMuzzlePosition + aimedMuzzleDirection * range;
            if (ShotFired != null)
            {
                var shot = new RobotShot
                {
                    origin = aimedMuzzlePosition,
                    direction = aimedMuzzleDirection,
                    point = LastShotPoint,
                    normal = LastShotHit ? hit.normal : -aimedMuzzleDirection,
                    collider = LastShotHit ? hit.collider : null
                };
                ShotFired(shot);
            }
            if (tracer) { tracer.SetPosition(0, muzzle.position); tracer.SetPosition(1, LastShotPoint); }
            if (muzzleFlash)
            {
                Transform flashParent = muzzleFlash.transform.parent;
                Vector3 flashPosition = flashParent ? flashParent.TransformPoint(flashLocalPosition) : flashLocalPosition;
                Quaternion flashRotation = flashParent ? flashParent.rotation * flashLocalRotation : flashLocalRotation;
                pinnedFlashPosition = transform.InverseTransformPoint(flashPosition);
                pinnedFlashRotation = Quaternion.Inverse(transform.rotation) * flashRotation;
            }
            if (LastShotHit && impact)
            {
                var dot = Instantiate(impact, hit.point + hit.normal * 0.006f, Quaternion.LookRotation(hit.normal), impact.transform.parent);
                dot.SetActive(true);
                impacts.Add((dot, dot.GetComponent<Renderer>(), Time.time + ImpactHoldTime + ImpactFadeTime));
            }
        }

        // The flash stays where the shot left the barrel while the weapon kicks. It is held in the
        // character's space, so it still moves with the walking body.
        private void UpdateMuzzleFlash()
        {
            if (!muzzleFlash)
            {
                return;
            }

            bool showFlash = equipped && Time.time < flashUntil;
            muzzleFlash.SetActive(showFlash);
            if (showFlash)
            {
                Vector3 flashPosition = transform.TransformPoint(pinnedFlashPosition);
                Quaternion flashRotation = transform.rotation * pinnedFlashRotation;
                muzzleFlash.transform.SetPositionAndRotation(flashPosition, flashRotation);
            }
        }

        // Kicks the aimed weapon back and up, and pushes the trigger-side shoulder back. The arm and head
        // solves that follow keep the hands on the grips and the head on the target. The weapon aim solver
        // resets the chest and pivot before animation, so the kick never builds up across frames.
        private void ApplyRecoil(float deltaTime)
        {
            StepRecoilSpring(deltaTime);
            if (recoil < 1e-4f)
            {
                return;
            }

            Vector3 barrel = muzzle.forward;
            Vector3 pitchAxis = Vector3.Cross(Vector3.up, barrel);
            if (pitchAxis.sqrMagnitude < 1e-6f)
            {
                return;
            }
            pitchAxis.Normalize();

            // Turn the chest so the shoulder moves back along the barrel. With the shoulder above and to the
            // side of the chest joint, this twists the upper body away from the shot and leans it back.
            Transform chest = weaponPivot.parent;
            if (chest)
            {
                Transform shoulder = rightArm.ChainJoints[0];
                Vector3 toShoulder = shoulder.position - chest.position;
                Vector3 toPushedShoulder = toShoulder - barrel * (shoulderRecoilDistance * recoil);
                Quaternion chestKick = Quaternion.FromToRotation(toShoulder, toPushedShoulder);
                chest.rotation = chestKick * chest.rotation;
            }
            // A negative angle about this axis tips the barrel up.
            Quaternion weaponKick = Quaternion.AngleAxis(-recoilAngle * recoil, pitchAxis);
            weaponPivot.rotation = weaponKick * weaponPivot.rotation;
            weaponPivot.position -= barrel * (recoilDistance * recoil);
        }

        // Critically damped spring, stepped exactly so long frames stay stable.
        private void StepRecoilSpring(float deltaTime)
        {
            float frequency = 1f / recoilTime;
            float decay = Mathf.Exp(-frequency * deltaTime);
            float carry = (recoilVelocity + frequency * recoil) * deltaTime;
            recoil = (recoil + carry) * decay;
            recoilVelocity = (recoilVelocity - frequency * carry) * decay;
        }

        // Keep both hand targets within arm reach. The barrel may stop short of the camera target.
        // mount is the pivot's world rotation before the aim solve.
        private void LimitGripReach(Quaternion mount)
        {
            float rightReach = ArmLength(rightArm), leftReach = ArmLength(leftArm);
            Quaternion solved = weaponPivot.rotation;
            if (GripsReachable(rightReach, leftReach)) return;
            float low = 0f, high = 1f;
            for (int i = 0; i < 10; i++)
            {
                float blend = (low + high) * 0.5f;
                weaponPivot.rotation = Quaternion.Slerp(mount, solved, blend);
                if (GripsReachable(rightReach, leftReach)) low = blend;
                else high = blend;
            }
            weaponPivot.rotation = Quaternion.Slerp(mount, solved, low);
        }

        private static float ArmLength(TwoBoneIKSolver arm)
        {
            var joints = arm.ChainJoints;
            return Vector3.Distance(joints[0].position, joints[1].position)
                + Vector3.Distance(joints[1].position, joints[2].position) - 0.005f;
        }

        private bool GripsReachable(float rightReach, float leftReach) =>
            Vector3.Distance(rightArm.ChainJoints[0].position, rightArm.Target.position) <= rightReach
            && Vector3.Distance(leftArm.ChainJoints[0].position, leftArm.Target.position) <= leftReach;

        private void UpdateImpacts()
        {
            for (int i = impacts.Count - 1; i >= 0; i--)
            {
                var hit = impacts[i];
                float alpha = Mathf.Clamp01((hit.until - Time.time) / ImpactFadeTime);
                if (!hit.dot || alpha <= 0f)
                {
                    if (hit.dot) { hit.dot.SetActive(false); Destroy(hit.dot); }
                    impacts.RemoveAt(i);
                    continue;
                }
                if (!hit.renderer) continue;
                impactProperties ??= new MaterialPropertyBlock();
                hit.renderer.GetPropertyBlock(impactProperties);
                Color color = hit.renderer.sharedMaterial.GetColor("_BaseColor");
                color.a *= alpha;
                impactProperties.SetColor("_BaseColor", color);
                hit.renderer.SetPropertyBlock(impactProperties);
            }
        }

        private void HideFeedback()
        {
            flashUntil = 0f;
            if (muzzleFlash)
            {
                muzzleFlash.SetActive(false);
                muzzleFlash.transform.SetLocalPositionAndRotation(flashLocalPosition, flashLocalRotation);
            }
            if (impact) impact.SetActive(false);
            if (tracer) tracer.enabled = false;
        }

        private void OnApplicationFocus(bool focus) { if (!focus) ReleaseCursor(); }
        private void ReleaseCursor()
        {
            if (!ownsCursor) return;
            Cursor.lockState = previousCursorLock; Cursor.visible = previousCursorVisible; ownsCursor = false;
        }
    }
}
