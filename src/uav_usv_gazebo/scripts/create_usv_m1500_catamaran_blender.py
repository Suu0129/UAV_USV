#!/usr/bin/env python3
"""Generate the reference-matched USV-M1500 catamaran Collada visual.

Run from the repository root:
  blender --background --python \
    src/uav_usv_gazebo/scripts/create_usv_m1500_catamaran_blender.py
"""

from datetime import datetime, timezone
from pathlib import Path
import math
import xml.etree.ElementTree as ET

import bpy
from mathutils import Vector


SCRIPT_DIR = Path(__file__).resolve().parent
PACKAGE_DIR = SCRIPT_DIR.parent
REFERENCE = PACKAGE_DIR.parent.parent / "references" / "usv_m1500_datasheet.jpg"
OUTPUT = (PACKAGE_DIR / "models" / "usv_m1500_sensor_boat" /
          "meshes" / "usv_m1500_catamaran_hull.dae")


def make_material(name, color, metallic, roughness, noise_strength=0.0):
    mat = bpy.data.materials.new(name)
    mat.diffuse_color = (*color, 1.0)
    mat.use_nodes = True
    nodes = mat.node_tree.nodes
    links = mat.node_tree.links
    bsdf = nodes.get("Principled BSDF")
    bsdf.inputs["Base Color"].default_value = (*color, 1.0)
    bsdf.inputs["Metallic"].default_value = metallic
    bsdf.inputs["Roughness"].default_value = roughness
    # The deterministic Collada writer below cannot export Blender node graphs,
    # so retain the engineering-material values as custom properties and map
    # them to a Phong fallback during export.
    mat["gazebo_metallic"] = metallic
    mat["gazebo_roughness"] = roughness
    if noise_strength:
        noise = nodes.new("ShaderNodeTexNoise")
        noise.inputs["Scale"].default_value = 34.0
        noise.inputs["Detail"].default_value = 2.0
        noise.inputs["Roughness"].default_value = 0.58
        ramp = nodes.new("ShaderNodeValToRGB")
        lo = tuple(max(0.0, channel - noise_strength) for channel in color)
        hi = tuple(min(1.0, channel + noise_strength) for channel in color)
        ramp.color_ramp.elements[0].color = (*lo, 1.0)
        ramp.color_ramp.elements[1].color = (*hi, 1.0)
        links.new(noise.outputs["Fac"], ramp.inputs["Fac"])
        links.new(ramp.outputs["Color"], bsdf.inputs["Base Color"])
    return mat


def mesh_object(name, vertices, faces, mat, bevel=0.0):
    mesh = bpy.data.meshes.new(f"{name}_mesh")
    mesh.from_pydata(vertices, [], faces)
    mesh.update()
    for polygon in mesh.polygons:
        polygon.use_smooth = True
    obj = bpy.data.objects.new(name, mesh)
    bpy.context.collection.objects.link(obj)
    obj.data.materials.append(mat)
    obj.data.use_auto_smooth = True
    obj.data.auto_smooth_angle = math.radians(58.0)
    if bevel:
        modifier = obj.modifiers.new(f"{name}_bevel", "BEVEL")
        modifier.width = bevel
        modifier.segments = 2
        modifier.limit_method = "ANGLE"
        modifier.affect = "EDGES"
        normal = obj.modifiers.new(f"{name}_weighted_normal", "WEIGHTED_NORMAL")
        normal.keep_sharp = True
    return obj


def prism(name, outline, z_bottom, z_top, mat, bevel=0.0):
    vertices = [(x, y, z_top) for x, y in outline]
    vertices += [(x, y, z_bottom) for x, y in outline]
    n = len(outline)
    faces = [tuple(range(n)), tuple(reversed(range(n, 2 * n)))]
    for i in range(n):
        j = (i + 1) % n
        faces.append((i, j, n + j, n + i))
    return mesh_object(name, vertices, faces, mat, bevel)


def box(name, location, size, mat, bevel=0.0):
    bpy.ops.mesh.primitive_cube_add(size=1.0, location=location)
    obj = bpy.context.object
    obj.name = name
    obj.dimensions = size
    bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
    obj.data.materials.append(mat)
    obj.data.use_auto_smooth = True
    obj.data.auto_smooth_angle = math.radians(58.0)
    for polygon in obj.data.polygons:
        polygon.use_smooth = True
    if bevel:
        modifier = obj.modifiers.new(f"{name}_bevel", "BEVEL")
        modifier.width = bevel
        modifier.segments = 2
        modifier.affect = "EDGES"
        normal = obj.modifiers.new(f"{name}_weighted_normal", "WEIGHTED_NORMAL")
        normal.keep_sharp = True
    return obj


def cylinder(name, location, radius, depth, mat, vertices=12, direction=None):
    bpy.ops.mesh.primitive_cylinder_add(vertices=vertices, radius=radius,
                                       depth=depth, location=location)
    obj = bpy.context.object
    obj.name = name
    obj.data.materials.append(mat)
    for polygon in obj.data.polygons:
        polygon.use_smooth = True
    if direction is not None:
        obj.rotation_mode = "QUATERNION"
        obj.rotation_quaternion = Vector((0, 0, 1)).rotation_difference(
            Vector(direction).normalized())
    return obj


def create_hull(name, center_y, aluminum):
    # Nine-station deck outline: a long parallel working body, a hard shoulder,
    # a low acute bow and a flat transom. Four rings create chamfered topsides
    # and a narrow V-like keel instead of a rectangular pontoon.
    outline = [
        (0.720, 0.000), (0.600, 0.076), (0.390, 0.128),
        (0.120, 0.140), (-0.570, 0.140), (-0.745, 0.130),
        (-0.745, -0.130), (-0.570, -0.140), (0.120, -0.140),
        (0.390, -0.128), (0.610, -0.076),
    ]

    def top_height(x):
        if x >= 0.70:
            return 0.045
        if x >= 0.55:
            return 0.105
        if x >= 0.34:
            return 0.148
        return 0.158

    top = [(x, center_y + y, top_height(x)) for x, y in outline]
    upper_chine = [
        (x, center_y + y * 0.93, top_height(x) - 0.145)
        for x, y in outline
    ]
    lower_chine = [
        (x, center_y + y * 0.68,
         -0.105 if x < 0.55 else -0.075)
        for x, y in outline
    ]
    keel = [
        (x, center_y + y * 0.20,
         -0.150 if x < 0.52 else -0.090)
        for x, y in outline
    ]
    vertices = top + upper_chine + lower_chine + keel
    n = len(outline)
    faces = [tuple(range(n))]
    for ring in range(3):
        start, lower = ring * n, (ring + 1) * n
        for i in range(n):
            j = (i + 1) % n
            faces.append((start + i, start + j, lower + j, lower + i))
    faces.append(tuple(reversed(range(3 * n, 4 * n))))
    # A 4 mm bevel creates the folded-aluminium highlight without rounding away
    # the reference boat's intentionally hard, angular character.
    return mesh_object(name, vertices, faces, aluminum, bevel=0.004)


def create_handle(name, center, along_x, black, span=0.15, height=0.042):
    objects = []
    if along_x:
        a = (center[0] - span / 2, center[1], center[2])
        b = (center[0] + span / 2, center[1], center[2])
        top_a = (a[0], a[1], a[2] + height)
        top_b = (b[0], b[1], b[2] + height)
        objects += [
            cylinder(f"{name}_leg_a", tuple((Vector(a) + Vector(top_a)) / 2),
                     0.008, height, black, 10, Vector(top_a) - Vector(a)),
            cylinder(f"{name}_leg_b", tuple((Vector(b) + Vector(top_b)) / 2),
                     0.008, height, black, 10, Vector(top_b) - Vector(b)),
            cylinder(f"{name}_grip", tuple((Vector(top_a) + Vector(top_b)) / 2),
                     0.009, span, black, 10, Vector(top_b) - Vector(top_a)),
        ]
    return objects


def create_fasteners(dark_screw):
    objects = []
    xs = (-0.64, -0.50, -0.35, -0.20, -0.05,
          0.10, 0.25, 0.39, 0.51)
    index = 0
    for center_y in (0.405, -0.405):
        for side in (-1, 1):
            for x in xs:
                half_width = 0.128 if x < 0.46 else max(0.045, (0.745 - x) * 0.43)
                y = center_y + side * half_width
                z = 0.164 if x < 0.46 else 0.151 - max(0.0, x - 0.50) * 0.42
                objects.append(cylinder(f"hull_screw_{index}", (x, y, z),
                                        0.0065, 0.0035, dark_screw, 8))
                index += 1

    # Fasteners around the central equipment plate.
    for x in (-0.34, -0.18, -0.02, 0.14, 0.30):
        for y in (-0.285, 0.285):
            objects.append(cylinder(f"platform_screw_{index}", (x, y, 0.238),
                                    0.006, 0.0035, dark_screw, 8))
            index += 1

    # Four corner screws on each independent pontoon hatch.
    for center_y in (0.405, -0.405):
        for x in (-0.34, -0.08):
            for y_offset in (-0.078, 0.078):
                objects.append(cylinder(
                    f"hatch_screw_{index}", (x, center_y + y_offset, 0.184),
                    0.0055, 0.003, dark_screw, 8))
                index += 1
    return objects


def scene_bounds(objects):
    depsgraph = bpy.context.evaluated_depsgraph_get()
    points = []
    for obj in objects:
        evaluated = obj.evaluated_get(depsgraph)
        points.extend(evaluated.matrix_world @ Vector(corner)
                      for corner in evaluated.bound_box)
    low = Vector(tuple(min(p[i] for p in points) for i in range(3)))
    high = Vector(tuple(max(p[i] for p in points) for i in range(3)))
    return low, high


def export_collada(objects, path):
    """Deterministic Collada 1.4 writer using evaluated Blender meshes."""
    namespace = "http://www.collada.org/2005/11/COLLADASchema"
    ET.register_namespace("", namespace)
    tag = lambda name: f"{{{namespace}}}{name}"
    root = ET.Element(tag("COLLADA"), {"version": "1.4.1"})
    asset = ET.SubElement(root, tag("asset"))
    contributor = ET.SubElement(asset, tag("contributor"))
    ET.SubElement(contributor, tag("authoring_tool")).text = (
        f"Blender {bpy.app.version_string} USV-M1500 reference generator")
    now = datetime.now(timezone.utc).replace(microsecond=0).isoformat()
    ET.SubElement(asset, tag("created")).text = now
    ET.SubElement(asset, tag("modified")).text = now
    ET.SubElement(asset, tag("unit"), {"name": "meter", "meter": "1"})
    ET.SubElement(asset, tag("up_axis")).text = "Z_UP"
    effects = ET.SubElement(root, tag("library_effects"))
    materials = ET.SubElement(root, tag("library_materials"))
    geometries = ET.SubElement(root, tag("library_geometries"))
    visual_scenes = ET.SubElement(root, tag("library_visual_scenes"))
    scene = ET.SubElement(visual_scenes, tag("visual_scene"),
                          {"id": "USV_M1500_Scene", "name": "USV_M1500_Scene"})
    depsgraph = bpy.context.evaluated_depsgraph_get()

    for index, obj in enumerate(objects):
        safe = f"part_{index}_{obj.name.replace(' ', '_')}"
        mat = obj.data.materials[0] if obj.data.materials else None
        color = mat.diffuse_color if mat else (0.42, 0.45, 0.48, 1)
        metallic = float(mat.get("gazebo_metallic", 0.0)) if mat else 0.0
        roughness = float(mat.get("gazebo_roughness", 0.6)) if mat else 0.6
        effect_id, material_id = f"{safe}_effect", f"{safe}_material"
        effect = ET.SubElement(effects, tag("effect"), {"id": effect_id})
        profile = ET.SubElement(effect, tag("profile_COMMON"))
        technique = ET.SubElement(profile, tag("technique"), {"sid": "common"})
        phong = ET.SubElement(technique, tag("phong"))
        for channel, factor in (("ambient", 0.35), ("diffuse", 1.0)):
            element = ET.SubElement(phong, tag(channel))
            ET.SubElement(element, tag("color")).text = " ".join(
                f"{value * factor:.6g}" for value in color)
        specular = ET.SubElement(phong, tag("specular"))
        specular_level = 0.10 + 0.58 * metallic
        ET.SubElement(specular, tag("color")).text = (
            f"{specular_level:.6g} {specular_level:.6g} "
            f"{specular_level:.6g} 1")
        shininess = ET.SubElement(phong, tag("shininess"))
        ET.SubElement(shininess, tag("float")).text = (
            f"{10.0 + 90.0 * (1.0 - roughness):.6g}")
        material = ET.SubElement(materials, tag("material"),
                                 {"id": material_id, "name": mat.name if mat else obj.name})
        ET.SubElement(material, tag("instance_effect"), {"url": f"#{effect_id}"})

        evaluated = obj.evaluated_get(depsgraph)
        mesh = evaluated.to_mesh()
        mesh.calc_loop_triangles()
        positions = [evaluated.matrix_world @ vertex.co for vertex in mesh.vertices]
        normal_matrix = evaluated.matrix_world.to_3x3().inverted().transposed()
        # Export evaluated split-loop normals so Blender's bevel, smooth shade
        # and weighted-normal work survives Collada. Polygon normals made the
        # former model look like a stack of flat wooden blocks in Gazebo.
        normals = [(normal_matrix @ loop.normal).normalized()
                   for loop in mesh.loops]
        geometry = ET.SubElement(geometries, tag("geometry"),
                                 {"id": f"{safe}_geometry", "name": obj.name})
        mesh_element = ET.SubElement(geometry, tag("mesh"))
        pos_source = ET.SubElement(mesh_element, tag("source"), {"id": f"{safe}_positions"})
        pos_array = ET.SubElement(pos_source, tag("float_array"),
                                  {"id": f"{safe}_positions_array",
                                   "count": str(len(positions) * 3)})
        pos_array.text = " ".join(f"{axis:.8g}" for point in positions for axis in point)
        accessor = ET.SubElement(ET.SubElement(pos_source, tag("technique_common")),
                                 tag("accessor"),
                                 {"source": f"#{safe}_positions_array",
                                  "count": str(len(positions)), "stride": "3"})
        for axis in "XYZ":
            ET.SubElement(accessor, tag("param"), {"name": axis, "type": "float"})
        norm_source = ET.SubElement(mesh_element, tag("source"), {"id": f"{safe}_normals"})
        norm_array = ET.SubElement(norm_source, tag("float_array"),
                                   {"id": f"{safe}_normals_array",
                                    "count": str(len(normals) * 3)})
        norm_array.text = " ".join(f"{axis:.8g}" for normal in normals for axis in normal)
        norm_accessor = ET.SubElement(ET.SubElement(norm_source, tag("technique_common")),
                                      tag("accessor"),
                                      {"source": f"#{safe}_normals_array",
                                       "count": str(len(normals)), "stride": "3"})
        for axis in "XYZ":
            ET.SubElement(norm_accessor, tag("param"), {"name": axis, "type": "float"})
        vertices = ET.SubElement(mesh_element, tag("vertices"), {"id": f"{safe}_vertices"})
        ET.SubElement(vertices, tag("input"),
                      {"semantic": "POSITION", "source": f"#{safe}_positions"})
        triangles = ET.SubElement(mesh_element, tag("triangles"),
                                  {"count": str(len(mesh.loop_triangles)), "material": "material"})
        ET.SubElement(triangles, tag("input"),
                      {"semantic": "VERTEX", "source": f"#{safe}_vertices", "offset": "0"})
        ET.SubElement(triangles, tag("input"),
                      {"semantic": "NORMAL", "source": f"#{safe}_normals", "offset": "1"})
        ET.SubElement(triangles, tag("p")).text = " ".join(
            f"{vertex} {loop_index}"
            for triangle in mesh.loop_triangles
            for vertex, loop_index in zip(triangle.vertices, triangle.loops))
        evaluated.to_mesh_clear()
        node = ET.SubElement(scene, tag("node"),
                             {"id": safe, "name": obj.name, "type": "NODE"})
        instance = ET.SubElement(node, tag("instance_geometry"),
                                 {"url": f"#{safe}_geometry"})
        bind = ET.SubElement(ET.SubElement(instance, tag("bind_material")),
                             tag("technique_common"))
        ET.SubElement(bind, tag("instance_material"),
                      {"symbol": "material", "target": f"#{material_id}"})

    root_scene = ET.SubElement(root, tag("scene"))
    ET.SubElement(root_scene, tag("instance_visual_scene"),
                  {"url": "#USV_M1500_Scene"})
    ET.indent(root, space="  ")
    path.parent.mkdir(parents=True, exist_ok=True)
    ET.ElementTree(root).write(path, encoding="utf-8", xml_declaration=True)


def main():
    if not REFERENCE.is_file():
        raise FileNotFoundError(f"Required USV-M1500 reference is missing: {REFERENCE}")
    bpy.ops.object.select_all(action="SELECT")
    bpy.ops.object.delete(use_global=False)

    aluminum = make_material(
        "mat_aluminum_hull", (0.27, 0.30, 0.33), 0.52, 0.43, 0.022)
    deck = make_material(
        "mat_deck_gray", (0.34, 0.37, 0.40), 0.34, 0.58, 0.014)
    cabin = make_material(
        "mat_cabin_light_gray", (0.38, 0.41, 0.44), 0.40, 0.50, 0.014)
    hatch = make_material(
        "mat_hatch_gray", (0.29, 0.32, 0.35), 0.38, 0.55, 0.012)
    dark_trim = make_material(
        "mat_dark_hatch_trim", (0.055, 0.062, 0.070), 0.18, 0.72)
    screw = make_material(
        "mat_metal_screw", (0.075, 0.080, 0.085), 0.66, 0.32)
    black = make_material(
        "mat_black_parts", (0.010, 0.013, 0.017), 0.12, 0.68)

    objects = [create_hull("port_aluminum_hull", 0.405, aluminum),
               create_hull("starboard_aluminum_hull", -0.405, aluminum)]

    # The reference has an open center channel and aluminium transverse rails.
    # A compact framed platform preserves that silhouette instead of covering
    # both pontoons with the previous full-width slab.
    objects += [
        box("forward_crossbeam", (0.33, 0, 0.188),
            (0.065, 0.72, 0.055), aluminum, 0.008),
        box("aft_crossbeam", (-0.40, 0, 0.188),
            (0.065, 0.72, 0.055), aluminum, 0.008),
        box("port_platform_rail", (-0.035, 0.265, 0.202),
            (0.80, 0.055, 0.055), deck, 0.007),
        box("starboard_platform_rail", (-0.035, -0.265, 0.202),
            (0.80, 0.055, 0.055), deck, 0.007),
        box("equipment_mounting_plate", (-0.06, 0, 0.221),
            (0.52, 0.43, 0.035), deck, 0.009),
    ]

    # A low tapered enclosure, sized so it reads as equipment rather than the
    # main hull. Its chamfered front echoes the folded aluminium reference.
    cabin_outline = [(-0.27, -0.145), (0.10, -0.145), (0.16, -0.095),
                     (0.16, 0.095), (0.10, 0.145), (-0.27, 0.145)]
    objects.append(prism("electronics_cabin", cabin_outline, 0.238, 0.342,
                         cabin, bevel=0.009))

    # Each demi-hull receives its own inset battery hatch, as seen on the
    # sample boat. Dark under-frames create an actual seam instead of a painted
    # rectangle. A smaller payload cover sits on the central enclosure.
    for side_name, center_y in (("port", 0.405), ("starboard", -0.405)):
        objects.append(box(f"{side_name}_battery_hatch_frame",
                           (-0.21, center_y, 0.166),
                           (0.36, 0.205, 0.010), dark_trim, 0.008))
        objects.append(box(f"{side_name}_battery_hatch",
                           (-0.21, center_y, 0.175),
                           (0.335, 0.180, 0.016), hatch, 0.007))
    objects += [
        box("payload_hatch_frame", (-0.055, 0, 0.347),
            (0.215, 0.175, 0.010), dark_trim, 0.006),
        box("payload_hatch", (-0.055, 0, 0.355),
            (0.195, 0.155, 0.014), hatch, 0.006),
        box("port_deck_non_slip", (0.235, 0.405, 0.163),
            (0.30, 0.17, 0.008), deck, 0.006),
        box("starboard_deck_non_slip", (0.235, -0.405, 0.163),
            (0.30, 0.17, 0.008), deck, 0.006),
    ]
    objects += create_fasteners(screw)
    objects += create_handle(
        "port_bow_handle", (0.28, 0.528, 0.164), True, black)
    objects += create_handle(
        "starboard_bow_handle", (0.28, -0.528, 0.164), True, black)
    objects += create_handle(
        "port_stern_handle", (-0.53, 0.528, 0.164), True, black)
    objects += create_handle(
        "starboard_stern_handle", (-0.53, -0.528, 0.164), True, black)
    objects += create_handle(
        "port_hatch_handle", (-0.21, 0.405, 0.188), True,
        black, span=0.085, height=0.028)
    objects += create_handle(
        "starboard_hatch_handle", (-0.21, -0.405, 0.188), True,
        black, span=0.085, height=0.028)

    low, high = scene_bounds(objects)
    size = high - low
    print(f"Reference image: {REFERENCE}")
    print(f"USV-M1500 bounds min={tuple(round(v, 4) for v in low)}")
    print(f"USV-M1500 bounds max={tuple(round(v, 4) for v in high)}")
    print(f"USV-M1500 mesh size={tuple(round(v, 4) for v in size)} metres")
    if size.x > 1.52 or size.y > 1.11 or high.z > 0.60:
        raise RuntimeError("USV-M1500 visual exceeds the 1.5 x 1.1 x 0.6 m envelope")
    export_collada(objects, OUTPUT)
    print(f"Exported Blender catamaran visual: {OUTPUT}")


if __name__ == "__main__":
    main()
