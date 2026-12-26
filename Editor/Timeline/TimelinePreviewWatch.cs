using System.Collections.Generic;
using UnityEditor;
using UnityEngine;
using UnityEngine.Playables;
using UnityEngine.Timeline;

namespace OpenIK.Editor.Timeline
{
    // Decides which changes can alter the simulated poses: the timeline and its clips, the solvers, their
    // joints, and their targets and poles. Any other change leaves the cache valid.
    internal sealed class TimelinePreviewWatch
    {
        // Each joint, target, pole, and solver with its parents, because moving a parent moves them too.
        private readonly HashSet<Transform> _transforms = new();
        private readonly HashSet<PlayableDirector> _directors = new();
        private readonly List<Object> _timelineObjects = new();
        private long _dirtyCount;

        internal TimelinePreviewWatch(PlayableDirector director, TimelinePreviewRig rig)
        {
            AddTimeline(director);

            foreach (Transform joint in rig.Joints)
            {
                AddWithParents(joint);
            }

            foreach (OpenIKSolverBase solver in rig.Solvers)
            {
                AddWithParents(solver.transform);
                RigPoseBindings bindings = RigPosingTool.GetBindings(solver);
                if (bindings == null)
                {
                    continue;
                }

                foreach (Transform target in bindings.Targets)
                {
                    AddWithParents(target);
                }

                foreach (Transform pole in bindings.Poles)
                {
                    AddWithParents(pole);
                }
            }

            _dirtyCount = ReadDirtyCount();
        }

        // Dirty counts also catch asset edits that publish no change event.
        internal bool HasTimelineChanged()
        {
            long dirtyCount = ReadDirtyCount();
            bool hasChanged = dirtyCount != _dirtyCount;
            _dirtyCount = dirtyCount;
            return hasChanged;
        }

        internal bool IsRelevant(ref ObjectChangeEventStream stream, int index)
        {
            switch (stream.GetEventType(index))
            {
                // Unity 6.4 replaced the instance IDs in change events with EntityId.
                case ObjectChangeKind.ChangeGameObjectOrComponentProperties:
                    stream.GetChangeGameObjectOrComponentPropertiesEvent(index, out ChangeGameObjectOrComponentPropertiesEventArgs properties);
#if UNITY_6000_4_OR_NEWER
                    return IsRelevant(EditorUtility.EntityIdToObject(properties.entityId));
#else
                    return IsRelevant(EditorUtility.InstanceIDToObject(properties.instanceId));
#endif

                case ObjectChangeKind.ChangeGameObjectStructure:
                    stream.GetChangeGameObjectStructureEvent(index, out ChangeGameObjectStructureEventArgs structure);
#if UNITY_6000_4_OR_NEWER
                    return IsRelevant(EditorUtility.EntityIdToObject(structure.entityId));
#else
                    return IsRelevant(EditorUtility.InstanceIDToObject(structure.instanceId));
#endif

                case ObjectChangeKind.ChangeGameObjectStructureHierarchy:
                    stream.GetChangeGameObjectStructureHierarchyEvent(index, out ChangeGameObjectStructureHierarchyEventArgs hierarchy);
#if UNITY_6000_4_OR_NEWER
                    return IsRelevant(EditorUtility.EntityIdToObject(hierarchy.entityId));
#else
                    return IsRelevant(EditorUtility.InstanceIDToObject(hierarchy.instanceId));
#endif

                case ObjectChangeKind.ChangeGameObjectParent:
                    stream.GetChangeGameObjectParentEvent(index, out ChangeGameObjectParentEventArgs parent);
#if UNITY_6000_4_OR_NEWER
                    return IsRelevant(EditorUtility.EntityIdToObject(parent.entityId));
#else
                    return IsRelevant(EditorUtility.InstanceIDToObject(parent.instanceId));
#endif

                case ObjectChangeKind.CreateGameObjectHierarchy:
                    stream.GetCreateGameObjectHierarchyEvent(index, out CreateGameObjectHierarchyEventArgs created);
#if UNITY_6000_4_OR_NEWER
                    return IsRelevant(EditorUtility.EntityIdToObject(created.entityId));
#else
                    return IsRelevant(EditorUtility.InstanceIDToObject(created.instanceId));
#endif

                case ObjectChangeKind.DestroyGameObjectHierarchy:
                    return HasDestroyedObjects();

                case ObjectChangeKind.ChangeAssetObjectProperties:
                    stream.GetChangeAssetObjectPropertiesEvent(index, out ChangeAssetObjectPropertiesEventArgs asset);
#if UNITY_6000_4_OR_NEWER
                    return _timelineObjects.Contains(EditorUtility.EntityIdToObject(asset.entityId));
#else
                    return _timelineObjects.Contains(EditorUtility.InstanceIDToObject(asset.instanceId));
#endif

                case ObjectChangeKind.UpdatePrefabInstances:
                    stream.GetUpdatePrefabInstancesEvent(index, out UpdatePrefabInstancesEventArgs prefabs);
#if UNITY_6000_4_OR_NEWER
                    foreach (EntityId entityId in prefabs.entityIds)
                    {
                        if (IsRelevant(EditorUtility.EntityIdToObject(entityId)))
                        {
                            return true;
                        }
                    }
#else
                    foreach (int instanceId in prefabs.instanceIds)
                    {
                        if (IsRelevant(EditorUtility.InstanceIDToObject(instanceId)))
                        {
                            return true;
                        }
                    }
#endif

                    return false;

                default:
                    return false;
            }
        }

        internal bool IsRelevant(Object changed)
        {
            if (changed == null)
            {
                return false;
            }

            if (changed is OpenIKSolverBase || changed is MultiFABRIKChain || changed is LegGrounder)
            {
                return true;
            }

            var director = changed as PlayableDirector;
            if (director != null)
            {
                return _directors.Contains(director);
            }

            var gameObject = changed as GameObject;
            if (gameObject != null)
            {
                bool hasSolver = gameObject.GetComponentInChildren<OpenIKSolverBase>(true) != null;
                return hasSolver || _transforms.Contains(gameObject.transform);
            }

            bool isRigComponent = changed is Transform || changed is ConstrainedJoint || changed is IKReferencePose;
            if (isRigComponent)
            {
                var component = changed as Component;
                return _transforms.Contains(component.transform);
            }

            return false;
        }

        internal bool HasDestroyedObjects()
        {
            foreach (Transform transform in _transforms)
            {
                if (transform == null)
                {
                    return true;
                }
            }

            return false;
        }

        private void AddWithParents(Transform transform)
        {
            Transform current = transform;
            while (current != null)
            {
                bool isNew = _transforms.Add(current);
                if (!isNew)
                {
                    return;
                }

                current = current.parent;
            }
        }

        // Control tracks can hold nested timelines, so their directors count as part of this one.
        private void AddTimeline(PlayableDirector director)
        {
            if (director == null || !_directors.Add(director))
            {
                return;
            }

            var timeline = director.playableAsset as TimelineAsset;
            if (timeline == null)
            {
                return;
            }

            _timelineObjects.Add(timeline);
            foreach (TrackAsset track in timeline.GetRootTracks())
            {
                _timelineObjects.Add(track);
            }

            foreach (TrackAsset track in timeline.GetOutputTracks())
            {
                _timelineObjects.Add(track);
                _timelineObjects.Add(track.curves);

                var animationTrack = track as AnimationTrack;
                if (animationTrack != null)
                {
                    _timelineObjects.Add(animationTrack.infiniteClip);
                }

                foreach (TimelineClip clip in track.GetClips())
                {
                    AddClip(director, clip);
                }
            }
        }

        private void AddClip(PlayableDirector director, TimelineClip clip)
        {
            _timelineObjects.Add(clip.asset);
            _timelineObjects.Add(clip.curves);
            _timelineObjects.Add(clip.animationClip);

            var control = clip.asset as ControlPlayableAsset;
            if (control == null)
            {
                return;
            }

            GameObject source = control.sourceGameObject.Resolve(director);
            if (source == null)
            {
                return;
            }

            foreach (PlayableDirector nested in source.GetComponentsInChildren<PlayableDirector>(true))
            {
                AddTimeline(nested);
            }
        }

        private long ReadDirtyCount()
        {
            long total = 0;
            foreach (Object timelineObject in _timelineObjects)
            {
                if (timelineObject != null)
                {
                    total += EditorUtility.GetDirtyCount(timelineObject);
                }
            }

            return total;
        }
    }
}
