"""Generate the D435 mount in link5 coordinates (millimetres)."""
from pathlib import Path

import trimesh
from manifold3d import Manifold

here = Path(__file__).resolve().parent
mount = here.parents[1] / 'turtlebot3_manipulation_description/meshes/mount'


def box(size, origin):
    return Manifold.cube(size).translate(origin)


def cylinder(radius, height):
    return Manifold.cylinder(height, radius, circular_segments=96)


def flange_frame(shape):
    return shape.rotate((0, 30, 0)).translate((30, 0, 74))


# Rails on both sides of the gripper motor have flat upper faces at Z=37.8.
# Use the original two axes. Relieve the rest of the underside.
base = box((30, 29, 6), (16, -14.5, 38.25))
for y in (-8, 8):
    base += box((10, 7, 1), (36.5, y-3.5, 37.8))
    base -= cylinder(3.35, 4).translate((39, y, 42.25))
    base -= cylinder(1.5, 12).translate((39, y, 36))

# The two annular pads seat on the rear case. Set back the other surfaces.
plate = box((5.5, 58, 23), (-6, -29, -11.5))
for y in (-22.5, 22.5):
    plate += cylinder(4, 1).rotate((0, 90, 0)).translate((-1, y, 0))
    plate -= cylinder(1.75, 9).rotate((0, 90, 0)).translate((-7, y, 0))

# Gussets terminate behind the contact plane, including at the lower edge.
for y in (-14, 7):
    foot = box((18, 7, 5), (16.5, y, 39))
    tip = flange_frame(box((5, 7, 17), (-7, y, -8)))
    camera_clearance = flange_frame(box((40, 100, 30), (-1, -50, -15)))
    base += (foot + tip).hull() - camera_clearance
# Join the two ribs near their roots to distribute lateral cable loads.
web_foot = box((12, 27, 4), (17, -13.5, 40))
web_top = box((7, 27, 2), (19, -13.5, 52))
base += (web_foot + web_top).hull()
# Two tie eyes on the camera plate. A 2.5 mm tie wraps the cable jacket.
for side in (-1, 1):
    ear = box((6, 16, 14), (-9.25, -2, -7))
    # Rounded slot avoids sharp internal corners in the printed tie eye.
    slot = cylinder(2, 10).rotate((0, 90, 0))
    ear -= (slot.translate((-11, 6.5, 0)) + slot.translate((-11, 7.5, 0))).hull()
    if side < 0:
        ear = ear.mirror((0, 1, 0))
    plate += ear.translate((0, side * 27, 0))
# Relief behind the camera washers keeps the bit straight during installation.
for y in (-22.5, 22.5):
    plate -= cylinder(4.75, 10).rotate((0, 90, 0)).translate((-16, y, 0))
solid = base + flange_frame(plate)
assert len(solid.decompose()) == 1
data = solid.to_mesh()
mesh = trimesh.Trimesh(data.vert_properties[:, :3], data.tri_verts)
assert mesh.is_watertight and mesh.is_volume
mesh.export(mount / 'project3_wrist.stl')
print('volume mm3, centroid mm, inertia at density 1 g/cm3:', mesh.volume, mesh.center_mass, mesh.moment_inertia * 1e-12)
# Print on the side so longitudinal ribs lie in the layer plane.
# The slicer supplies brim and supports beneath the overhanging regions.
mesh.apply_transform(trimesh.transformations.rotation_matrix(
    0.5 * 3.141592653589793, (1, 0, 0)))
mesh.apply_translation((0, 0, -mesh.bounds[0, 2]))
mesh.export(here / 'D435_wrist_print_mm.stl')

# Remove only the two stock fasteners being replaced, identified by CAD bounds.
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

link = trimesh.load_mesh(mount.parent / 'open_manipulator_x/link5.stl')
edges = link.face_adjacency
graph = coo_matrix((np.ones(len(edges)), edges.T), shape=(len(link.faces),) * 2)
_, labels = connected_components(graph, directed=False)
remove = []
for label in np.unique(labels):
    t = link.triangles[labels == label]
    low, high = t.min(axis=(0, 1)), t.max(axis=(0, 1))
    center = (low + high) / 2
    if (abs(center[0]-39) < 0.1 and abs(abs(center[1])-8) < 0.1
            and np.allclose([low[2], high[2]], [32.25, 39.75], atol=0.05)):
        remove.append(label)
assert len(remove) == 2
link.submesh([~np.isin(labels, remove)], append=True).export(mount / 'project3_link5.stl')


def washer(outer, inner, height):
    return cylinder(outer, height) - cylinder(inner, height)


# Simplified fastener envelopes. Screw threads and driver sockets are omitted.
fasteners = []
for y in (-8, 8):
    screw = cylinder(1.25, 10).translate((0, 0, -10)) + cylinder(2.25, 2.5)
    fasteners.append(screw.translate((39, y, 42.75)))
    fasteners.append(washer(3, 1.35, 0.5).translate((39, y, 42.25)))
for y in (-22.5, 22.5):
    screw = cylinder(1.5, 8) + cylinder(2.75, 3).translate((0, 0, -3))
    fasteners.append(flange_frame(screw.rotate((0, 90, 0)).translate((-6.5, y, 0))))
    fasteners.append(flange_frame(washer(3.5, 1.6, .5).rotate((0, 90, 0)).translate((-6.5, y, 0))))
hardware = Manifold.compose(fasteners).to_mesh()
trimesh.Trimesh(hardware.vert_properties[:, :3], hardware.tri_verts).export(mount / 'project3_hardware.stl')
