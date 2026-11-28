import bpy
import sys
import math
from mathutils import Vector

# Read arguments passed after '--'
argv = sys.argv
if "--" in argv:
    args = argv[argv.index("--") + 1:]
    input_model = args[0]
    output_png = args[1]
    title = args[2] if len(args) > 2 else "3D Scan Preview"
else:
    print("Usage: blender -b -P render_studio_preview.py -- <input_model> <output_png> [title]")
    sys.exit(1)

# 1. Reset scene
bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene

# 2. Import model (.obj, .fbx, or .ply)
if input_model.endswith(".obj"):
    bpy.ops.wm.obj_import(filepath=input_model)
elif input_model.endswith(".fbx"):
    bpy.ops.import_scene.fbx(filepath=input_model)
elif input_model.endswith(".ply"):
    bpy.ops.wm.ply_import(filepath=input_model)
else:
    print(f"Unsupported format: {input_model}")
    sys.exit(1)

# Select all imported mesh objects
mesh_objs = [o for o in bpy.context.scene.objects if o.type == 'MESH']
if not mesh_objs:
    print("No mesh objects found after import!")
    sys.exit(1)

# Center pivot and find combined bounding box
all_coords = []
for o in mesh_objs:
    bpy.context.view_layer.objects.active = o
    for b in o.bound_box:
        all_coords.append(o.matrix_world @ Vector(b))

min_corner = Vector((min(c.x for c in all_coords), min(c.y for c in all_coords), min(c.z for c in all_coords)))
max_corner = Vector((max(c.x for c in all_coords), max(c.y for c in all_coords), max(c.z for c in all_coords)))
center = (min_corner + max_corner) * 0.5
dimensions = max_corner - min_corner
max_dim = max(dimensions.x, dimensions.y, dimensions.z, 0.2)

# Move all meshes so center is at (0, 0, dimensions.z / 2) resting on ground
for o in mesh_objs:
    o.location -= Vector((center.x, center.y, min_corner.z))

# 3. Add Studio Ground Plane
bpy.ops.mesh.primitive_plane_add(size=max_dim * 6, location=(0, 0, 0))
ground = bpy.context.active_object
ground_mat = bpy.data.materials.new(name="GroundMat")
ground_mat.use_nodes = True
g_bsdf = ground_mat.node_tree.nodes.get("Principled BSDF")
if g_bsdf:
    g_bsdf.inputs["Base Color"].default_value = (0.08, 0.10, 0.13, 1.0)
    g_bsdf.inputs["Roughness"].default_value = 0.8
ground.data.materials.append(ground_mat)

# 4. Give the model a crisp studio clay/cyan material if not textured
model_mat = bpy.data.materials.new(name="ModelMat")
model_mat.use_nodes = True
m_bsdf = model_mat.node_tree.nodes.get("Principled BSDF")
if m_bsdf:
    m_bsdf.inputs["Base Color"].default_value = (0.20, 0.60, 0.85, 1.0) # Robot cyan
    m_bsdf.inputs["Roughness"].default_value = 0.35
    m_bsdf.inputs["Metallic"].default_value = 0.10

for o in mesh_objs:
    if o != ground:
        o.data.materials.clear()
        o.data.materials.append(model_mat)
        for poly in o.data.polygons:
            poly.use_smooth = True

# 5. Studio Lighting Setup
# Key Light
key_light_data = bpy.data.lights.new(name="KeyLight", type='AREA')
key_light_data.energy = 150.0 * (max_dim ** 1.5)
key_light_data.size = max_dim * 1.5
key_light_data.color = (1.0, 0.98, 0.95)
key_obj = bpy.data.objects.new("KeyLight", key_light_data)
bpy.context.collection.objects.link(key_obj)
key_obj.location = (max_dim * 1.8, -max_dim * 2.0, max_dim * 2.2)

# Fill Light
fill_light_data = bpy.data.lights.new(name="FillLight", type='AREA')
fill_light_data.energy = 50.0 * (max_dim ** 1.5)
fill_light_data.size = max_dim * 2.0
fill_light_data.color = (0.75, 0.85, 1.0)
fill_obj = bpy.data.objects.new("FillLight", fill_light_data)
bpy.context.collection.objects.link(fill_obj)
fill_obj.location = (-max_dim * 2.0, -max_dim * 1.5, max_dim * 1.5)

# Rim Light
rim_light_data = bpy.data.lights.new(name="RimLight", type='SUN')
rim_light_data.energy = 3.0
rim_light_data.color = (1.0, 0.9, 0.7)
rim_obj = bpy.data.objects.new("RimLight", rim_light_data)
bpy.context.collection.objects.link(rim_obj)
rim_obj.rotation_euler = (math.radians(135), math.radians(30), math.radians(-45))

# Aim lights at target center (0, 0, dimensions.z * 0.4)
target_point = Vector((0, 0, dimensions.z * 0.4))
for l_obj in [key_obj, fill_obj]:
    direction = target_point - l_obj.location
    rot_quat = direction.to_track_quat('-Z', 'Y')
    l_obj.rotation_euler = rot_quat.to_euler()

# 6. Camera Setup: 3/4 Isometric Perspective Framing
cam_data = bpy.data.cameras.new("StudioCam")
cam_data.lens = 50.0 # 50mm portrait lens for natural perspective
cam_obj = bpy.data.objects.new("StudioCam", cam_data)
bpy.context.collection.objects.link(cam_obj)
scene.camera = cam_obj

# Camera distance: adjust to frame bounding box tightly
cam_dist = max_dim * 2.4
cam_obj.location = (cam_dist * 0.85, -cam_dist * 1.0, cam_dist * 0.75)
cam_dir = target_point - cam_obj.location
cam_obj.rotation_euler = cam_dir.to_track_quat('-Z', 'Y').to_euler()

# 7. World Environment (Modern Deep Slate Navy)
scene.world = bpy.data.worlds.new("StudioWorld")
scene.world.use_nodes = True
bg_node = scene.world.node_tree.nodes.get("Background")
if bg_node:
    bg_node.inputs["Color"].default_value = (0.05, 0.07, 0.10, 1.0)
    bg_node.inputs["Strength"].default_value = 0.5

# 8. Render Engine & Output Configuration
scene.render.engine = 'BLENDER_EEVEE_NEXT' if hasattr(bpy.types, 'RenderSettings') and 'BLENDER_EEVEE_NEXT' in bpy.types.RenderSettings.bl_rna.properties['engine'].enum_items else 'BLENDER_EEVEE'
scene.render.resolution_x = 1280
scene.render.resolution_y = 720
scene.render.film_transparent = False
scene.render.filepath = output_png

print(f"Rendering studio preview to: {output_png}...")
bpy.ops.render.render(write_still=True)
print("Render complete!")
