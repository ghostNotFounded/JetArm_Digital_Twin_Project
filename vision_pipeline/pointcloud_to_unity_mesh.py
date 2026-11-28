#!/usr/bin/env python3
"""
Orbbec / RGB-D Depth Scan to Unity 3D Environment Converter
------------------------------------------------------------
Automates Stage 2 of the Scan-to-Unity Pipeline:
1. Ingests raw .ply point cloud data (real depth sensor scan).
2. Performs 3D surface reconstruction via Blender Geometry Nodes.
3. Rotates coordinate frames from ROS (Z-up) to Unity (Y-up).
4. Separates visual mesh (smooth render) from low-poly collision mesh.
5. Exports production-ready FBX and OBJ assets directly into Unity Assets.
"""

import os
import sys
import subprocess

def run_conversion(ply_path: str, unity_assets_dir: str, voxel_size: float = 0.04, radius: float = 0.05):
    if not os.path.exists(ply_path):
        print(f"Error: Point cloud file '{ply_path}' not found.")
        sys.exit(1)

    os.makedirs(unity_assets_dir, exist_ok=True)
    
    fbx_out = os.path.join(unity_assets_dir, "scanned_environment.fbx")
    obj_out = os.path.join(unity_assets_dir, "scanned_environment.obj")
    preview_png = os.path.join(unity_assets_dir, "scanned_environment_preview.png")

    blender_script = f"""
import bpy
import math

bpy.ops.wm.read_factory_settings(use_empty=True)

# 1. Import raw PLY point cloud
ply_file = "{ply_path}"
print(f"Ingesting point cloud: {{ply_file}}")
bpy.ops.wm.ply_import(filepath=ply_file)

point_obj = bpy.context.selected_objects[0]
point_obj.name = "ScannedEnvironment_Visual"
bpy.context.view_layer.objects.active = point_obj

# 2. Surface Reconstruction via Geometry Nodes (Points -> Volume -> Mesh)
mod = point_obj.modifiers.new(name="PointToMesh", type="NODES")
tree = bpy.data.node_groups.new("PointToMeshTree", "GeometryNodeTree")
mod.node_group = tree

tree.interface.new_socket(name="Geometry", in_out="INPUT", socket_type="NodeSocketGeometry")
tree.interface.new_socket(name="Geometry", in_out="OUTPUT", socket_type="NodeSocketGeometry")

node_in = tree.nodes.new("NodeGroupInput")
node_in.location = (-300, 0)

node_p2v = tree.nodes.new("GeometryNodePointsToVolume")
node_p2v.location = (-50, 0)
node_p2v.inputs["Voxel Size"].default_value = {voxel_size}
node_p2v.inputs["Radius"].default_value = {radius}

node_v2m = tree.nodes.new("GeometryNodeVolumeToMesh")
node_v2m.location = (200, 0)
node_v2m.inputs["Threshold"].default_value = 0.1

node_out = tree.nodes.new("NodeGroupOutput")
node_out.location = (450, 0)

tree.links.new(node_in.outputs["Geometry"], node_p2v.inputs["Points"])
tree.links.new(node_p2v.outputs["Volume"], node_v2m.inputs["Volume"])
tree.links.new(node_v2m.outputs["Mesh"], node_out.inputs["Geometry"])

print("Executing 3D surface reconstruction...")
bpy.ops.object.modifier_apply(modifier=mod.name)

# Smooth shading
for f in point_obj.data.polygons:
    f.use_smooth = True

# 3. Create Collision Mesh (Low-poly decimation for Unity PhysX)
bpy.ops.object.duplicate(linked=False)
collider_obj = bpy.context.selected_objects[0]
collider_obj.name = "ScannedEnvironment_Collider"

dec_mod = collider_obj.modifiers.new(name="DecimateCollider", type="DECIMATE")
dec_mod.ratio = 0.15
bpy.context.view_layer.objects.active = collider_obj
bpy.ops.object.modifier_apply(modifier=dec_mod.name)

# 4. Coordinate System Conversion: ROS (Z-up) to Unity (Y-up)
for o in [point_obj, collider_obj]:
    o.rotation_euler = (math.radians(-90), 0, 0)
    bpy.context.view_layer.objects.active = o
    bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)

# 5. Create default material with color
mat = bpy.data.materials.new(name="ScannedMaterial")
mat.use_nodes = True
bsdf = mat.node_tree.nodes.get("Principled BSDF")
if bsdf:
    bsdf.inputs["Base Color"].default_value = (0.28, 0.45, 0.65, 1.0)
    bsdf.inputs["Roughness"].default_value = 0.5
point_obj.data.materials.append(mat)

# 6. Export to FBX
bpy.ops.object.select_all(action='SELECT')
bpy.ops.export_scene.fbx(
    filepath="{fbx_out}",
    use_selection=True,
    axis_forward='-Z',
    axis_up='Y',
    apply_scale_options='FBX_SCALE_ALL'
)
print(f"Exported FBX to: {fbx_out}")

# 7. Export to OBJ
bpy.ops.wm.obj_export(
    filepath="{obj_out}",
    export_selected_objects=True,
    forward_axis='NEGATIVE_Z',
    up_axis='Y'
)
print(f"Exported OBJ to: {obj_out}")

# 8. Render a preview screenshot
cam_data = bpy.data.cameras.new("PreviewCam")
cam_obj = bpy.data.objects.new("PreviewCam", cam_data)
bpy.context.collection.objects.link(cam_obj)
bpy.context.scene.camera = cam_obj

cam_obj.location = (2.5, -2.5, 2.0)
cam_obj.rotation_euler = (math.radians(60), 0, math.radians(45))

light_data = bpy.data.lights.new(name="KeyLight", type='SUN')
light_data.energy = 3.0
light_obj = bpy.data.objects.new(name="KeyLight", object_data=light_data)
bpy.context.collection.objects.link(light_obj)
light_obj.rotation_euler = (math.radians(45), math.radians(30), 0)

bpy.context.scene.render.filepath = "{preview_png}"
bpy.context.scene.render.resolution_x = 960
bpy.context.scene.render.resolution_y = 540
bpy.ops.render.render(write_still=True)
print(f"Rendered preview image to: {preview_png}")
"""

    print("Launching Blender headless processing engine...")
    res = subprocess.run(
        ["blender", "--background", "--python-expr", blender_script],
        capture_output=True,
        text=True
    )
    if res.returncode != 0:
        print("Blender processing error:")
        print(res.stderr)
        print(res.stdout[-1000:])
        sys.exit(res.returncode)

    print("\n--- Pipeline Successfully Completed ---")
    print(f"Unity FBX Asset: {fbx_out}")
    print(f"Unity OBJ Asset: {obj_out}")
    print(f"Preview Image  : {preview_png}")


if __name__ == "__main__":
    default_ply = "/home/beebadoobee/academics/SOP: Madhurjya/guide/1. Depth Camera-20261111T050436Z-1-001/scans/fragment.ply"
    default_unity = "/home/beebadoobee/jetarm-reach/Assets/ScannedEnvironment"
    
    ply_arg = sys.argv[1] if len(sys.argv) > 1 else default_ply
    unity_arg = sys.argv[2] if len(sys.argv) > 2 else default_unity
    
    run_conversion(ply_arg, unity_arg)
