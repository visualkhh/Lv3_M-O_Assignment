"""Stage edits shared by sim/project3_scene.py and the test tools (importable without starting Isaac)."""
from pxr import PhysxSchema, UsdPhysics

FINGER_COLLIDERS = ('gripper_left_palm_1', 'gripper_right_palm_1')


def set_finger_collision(stage, mode):
    """Collision shape of the two finger meshes.

    hull: what the URDF importer writes. One convex hull per finger bridges the thin finger tip and the slider
          rail behind it, so an item deep in the jaws is touched by an invisible slanted face 4-9 mm before
          the pad (measured with tools/finger_contact_test.py).
    decomposition: a fine convex decomposition that follows the pad, the tip and the rail separately.
    Returns how many colliders were set."""
    count = 0
    for prim in stage.Traverse():
        if prim.GetName() not in FINGER_COLLIDERS or not prim.HasAPI(UsdPhysics.CollisionAPI):
            continue
        UsdPhysics.MeshCollisionAPI.Apply(prim).GetApproximationAttr().Set(
            'convexDecomposition' if mode == 'decomposition' else 'convexHull')
        if mode == 'decomposition':
            api = PhysxSchema.PhysxConvexDecompositionCollisionAPI.Apply(prim)
            api.CreateMaxConvexHullsAttr(48)
            api.CreateHullVertexLimitAttr(64)
            api.CreateVoxelResolutionAttr(800000)
            api.CreateErrorPercentageAttr(.5)
            api.CreateShrinkWrapAttr(True)
        count += 1
    return count


def set_item_collision(stage, mode):
    """Convex decomposition settings of the damaged item colliders (crushed / dented cans and cartons).

    default: PhysX defaults (few hulls, coarse voxels), which fill the folds and dents, so a crushed item is
             held as if it were nearly intact.
    fine: more hulls, finer voxels and shrink-wrap so the collider follows the dents.
    Returns how many colliders were set."""
    if mode == 'default':
        return 0
    count = 0
    for prim in stage.Traverse():
        path = str(prim.GetPath())
        if '/Items/' not in path or not prim.HasAPI(UsdPhysics.CollisionAPI):
            continue
        approx = UsdPhysics.MeshCollisionAPI(prim).GetApproximationAttr().Get() if prim.HasAPI(UsdPhysics.MeshCollisionAPI) else None
        if approx != 'convexDecomposition':
            continue
        api = PhysxSchema.PhysxConvexDecompositionCollisionAPI.Apply(prim)
        api.CreateMaxConvexHullsAttr(64)
        api.CreateHullVertexLimitAttr(64)
        api.CreateVoxelResolutionAttr(1000000)
        api.CreateErrorPercentageAttr(.5)
        api.CreateShrinkWrapAttr(True)
        count += 1
    return count
