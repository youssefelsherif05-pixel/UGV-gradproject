"""Build appearance-only meshes in metres for the tracked UGV.

Run from the project root with blender --background --python build_ugv_visual.py.
"""
from pathlib import Path
from mathutils import Vector
import bpy


OUTPUT = Path.cwd() / 'description' / 'meshes'
OUTPUT.mkdir(parents=True, exist_ok=True)
bpy.ops.object.select_all(action='SELECT')
bpy.ops.object.delete(use_global=False)
parts = {}


def record(obj, material):
    parts.setdefault(material, []).append(obj)
    return obj


def box(name, centre, size, material, bevel=0):
    bpy.ops.mesh.primitive_cube_add(size=1, location=centre)
    obj = bpy.context.object
    obj.name = name
    obj.dimensions = size
    bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
    if bevel:
        modifier = obj.modifiers.new('Soft metal edges', 'BEVEL')
        modifier.width = bevel
        modifier.segments = 2
    return record(obj, material)


def beam(name, start, end, thickness, material):
    a, b = Vector(start), Vector(end)
    obj = box(name, (a+b)*.5, (thickness, thickness, (b-a).length), material, .007)
    obj.rotation_euler = (b-a).to_track_quat('Z', 'Y').to_euler()
    return obj


def cylinder(name, centre, radius, depth, material, vertices=24):
    bpy.ops.mesh.primitive_cylinder_add(vertices=vertices, radius=radius,
                                        depth=depth, location=centre)
    obj = bpy.context.object
    obj.name = name
    bevel = obj.modifiers.new('Machined edge', 'BEVEL')
    bevel.width = .003
    bevel.segments = 2
    return record(obj, material)


# The lower shell sits above the existing wheels and between the fixed tracks.
box('lower hull', (0, 0, .174), (.96, .47, .15), 'olive', .045)
box('deck floor', (0, 0, .315), (.89, .50, .025), 'dark_olive', .009)
for side in (-1, 1):
    y = side * .277
    box('armoured deck side', (0, y, .350), (.88, .065, .155), 'olive', .017)
    box('upper rail', (0, y, .435), (.90, .035, .024), 'dark_olive', .007)
    box('lower side trim', (0, side*.235, .226), (.94, .013, .035), 'black', .004)
    # Three shallow offset patches on each side create a readable camouflage pattern.
    for x, z, length in ((-.29, .355, .14), (.07, .350, .19), (.31, .360, .095)):
        box('side camouflage', (x, side*.311, z),
            (length, .003, .058), 'camo_sand' if x < 0 else 'camo_dark', .003)
    for x in (-.32, -.05, .22):
        cylinder('recessed rail bolt', (x, side*.299, .440), .008,
                 .006, 'black', 12)

box('front armour', (.455, 0, .347), (.052, .50, .18), 'olive', .015)
box('rear bulkhead', (-.455, 0, .355), (.046, .50, .17), 'olive', .014)
for x in (-.29, -.12, .05, .22):
    box('nonslip deck rib', (x, 0, .333), (.025, .42, .006), 'black', .001)
box('front bumper', (.485, 0, .205), (.038, .53, .046), 'black', .008)
for side in (-1, 1):
    box('protective side bumper', (0, side*.32, .237), (.83, .025, .040), 'black', .008)
    box('headlamp surround', (.488, side*.176, .364), (.009, .105, .062), 'black', .005)
    box('headlamp', (.494, side*.176, .364), (.006, .065, .038), 'glass', .003)

# Two slanted A-frame uprights and a braced platform; all behind camera view.
for side in (-1, 1):
    beam('A frame upright', (-.17, side*.22, .435),
         (.21, side*.17, .812), .040, 'olive')
    beam('A frame rear brace', (-.36, side*.20, .435),
         (.21, side*.17, .812), .026, 'dark_olive')
beam('mast crossmember', (.21, -.19, .805), (.21, .19, .805), .030, 'olive')
box('sensor platform', (.27, 0, .831), (.39, .44, .025), 'black', .009)
beam('lidar support', (.40, 0, .846), (.40, 0, 1.000), .026, 'black')
cylinder('lidar base', (.40, 0, 1.006), .046, .015, 'dark_olive')

# Compact, fixed visual turret inspired by the reference.
cylinder('turret mount foot', (.245, 0, .344), .085, .034, 'black', 32)
cylinder('turret round plate', (.245, 0, .371), .135, .032, 'olive', 40)
cylinder('turret centre riser', (.245, 0, .420), .070, .070, 'dark_olive', 32)
cylinder('turret upper plate', (.245, 0, .463), .100, .026, 'olive', 40)
box('turret upright', (.245, 0, .522), (.048, .060, .105), 'olive', .009)
beam('turret solid display arm', (.245, 0, .554), (.425, 0, .554),
     .026, 'dark_olive')

# Camera optical frame is at x=.40, z=.7875; forward is +X.
beam('camera mount', (.31, 0, .815), (.35, 0, .804), .031, 'black')
box('camera swivel', (.35, 0, .810), (.045, .105, .025), 'dark_olive', .006)
for side in (-1, 1):
    box('camera side yoke', (.357, side*.083, .783),
        (.075, .012, .077), 'dark_olive', .005)
box('camera housing', (.350, 0, .7875), (.13, .145, .084), 'black', .021)
box('camera face', (.418, 0, .7875), (.011, .110, .066), 'dark_olive', .008)
cylinder('camera lens ring', (.430, 0, .7875), .033, .017, 'black')
bpy.context.object.rotation_euler[1] = 1.57079632679
cylinder('camera lens', (.443, 0, .7875), .024, .011, 'glass')
bpy.context.object.rotation_euler[1] = 1.57079632679

# Keep the decorative camera housing behind the camera optical frame.
for objects in parts.values():
    for obj in objects:
        if obj.name.startswith(('camera mount', 'camera swivel',
                                'camera side yoke', 'camera housing',
                                'camera face', 'camera lens')):
            obj.location.x -= 0.08

# Each material gets one mesh and one URDF visual colour. Keep the existing STL
# files, wheel visuals, collision geometry, and masses untouched.
for material, objects in parts.items():
    bpy.ops.object.select_all(action='DESELECT')
    for obj in objects:
        obj.select_set(True)
    bpy.context.view_layer.objects.active = objects[0]
    outfile = OUTPUT / ('ugv_' + material + '.stl')
    if bpy.app.version[0] >= 4:
        bpy.ops.wm.stl_export(filepath=str(outfile), export_selected_objects=True,
                              apply_modifiers=True)
    else:
        bpy.ops.export_mesh.stl(filepath=str(outfile), use_selection=True,
                                use_mesh_modifiers=True)
    print('EXPORTED', outfile)
