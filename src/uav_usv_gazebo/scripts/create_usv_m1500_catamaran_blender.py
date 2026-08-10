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


HULL_STATIONS = (
    # x, half width, deck height, keel height.  The broad, flat transom and
    # nearly parallel working body taper through four progressively narrower
    # bow stations to the acute nose visible in the reference photograph.
    (-0.745, 0.128, 0.152, -0.152),
    (-0.620, 0.137, 0.158, -0.158),
    (-0.360, 0.140, 0.160, -0.160),
    (-0.080, 0.140, 0.160, -0.160),
    (0.180, 0.137, 0.157, -0.154),
    (0.380, 0.126, 0.146, -0.140),
    (0.545, 0.101, 0.121, -0.112),
    (0.665, 0.060, 0.082, -0.075),
    (0.745, 0.014, 0.036, -0.030),
)


def hull_profile(x):
    """Linearly interpolate demi-hull width and heights at longitudinal x."""
    if x <= HULL_STATIONS[0][0]:
        return HULL_STATIONS[0][1:]
    if x >= HULL_STATIONS[-1][0]:
        return HULL_STATIONS[-1][1:]
    for left, right in zip(HULL_STATIONS, HULL_STATIONS[1:]):
        if left[0] <= x <= right[0]:
            ratio = (x - left[0]) / (right[0] - left[0])
            return tuple(left[i] + ratio * (right[i] - left[i])
                         for i in range(1, 4))
    raise ValueError(f"x={x} is outside the USV-M1500 hull profile")


def create_hull(name, center_y, aluminum):
    # Each station is a closed eight-point section.  Connecting those sections
    # produces one continuous, manifold shell per pontoon: a broad deck flange,
    # folded upper shoulder, sloping topside, hard lower chine and narrow V keel.
    # This is deliberately a low-poly loft, not a stack of overlapping boxes.
    sections = []
    for x, half_width, deck_z, keel_z in HULL_STATIONS:
        shoulder_z = deck_z - max(0.024, 0.12 * (deck_z - keel_z))
        chine_z = keel_z + max(0.038, 0.22 * (deck_z - keel_z))
        sections.append([
            (x, center_y - 0.76 * half_width, deck_z),
            (x, center_y + 0.76 * half_width, deck_z),
            (x, center_y + half_width, shoulder_z),
            (x, center_y + 0.72 * half_width, chine_z),
            (x, center_y + 0.13 * half_width, keel_z),
            (x, center_y - 0.13 * half_width, keel_z),
            (x, center_y - 0.72 * half_width, chine_z),
            (x, center_y - half_width, shoulder_z),
        ])

    section_size = len(sections[0])
    vertices = [vertex for section in sections for vertex in section]
    faces = []
    for station_index in range(len(sections) - 1):
        current = station_index * section_size
        following = (station_index + 1) * section_size
        for section_index in range(section_size):
            next_index = (section_index + 1) % section_size
            faces.append((current + section_index,
                          current + next_index,
                          following + next_index,
                          following + section_index))
    # Flat transom and tiny bow cap close the two ends of the manifold loft.
    faces.append(tuple(reversed(range(section_size))))
    bow_start = (len(sections) - 1) * section_size
    faces.append(tuple(bow_start + i for i in range(section_size)))

    # A 5 mm, two-segment bevel is enough to catch highlights on folded
    # aluminium while retaining the reference boat's hard-chined silhouette.
    return mesh_object(name, vertices, faces, aluminum, bevel=0.005)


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
    xs = (-0.66, -0.53, -0.40, -0.27, -0.14,
          -0.01, 0.12, 0.25, 0.38, 0.50)
    index = 0
    for center_y in (0.405, -0.405):
        for side in (-1, 1):
            for x in xs:
                half_width, deck_z, _ = hull_profile(x)
                # Stay on the integrated deck flange, just inside the bevel.
                y = center_y + side * half_width * 0.70
                z = deck_z + 0.0025
                objects.append(cylinder(f"hull_screw_{index}", (x, y, z),
                                        0.0065, 0.0035, dark_screw, 8))
                index += 1

    # Fasteners around the central equipment plate.
    for x in (-0.34, -0.18, -0.02, 0.14, 0.30):
        for y in (-0.225, 0.225):
            objects.append(cylinder(f"platform_screw_{index}", (x, y, 0.240),
                                    0.006, 0.0035, dark_screw, 8))
            index += 1

    # Four corner screws on each independent pontoon hatch.
    for center_y in (0.405, -0.405):
        for x in (-0.34, -0.08):
            for y_offset in (-0.078, 0.078):
                objects.append(cylinder(
                    f"hatch_screw_{index}", (x, center_y + y_offset, 0.188),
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
        "mat_aluminum_hull", (0.45, 0.48, 0.48), 0.52, 0.43, 0.022)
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

    # The reference has an open center channel with a narrow equipment bridge,
    # not a full-width slab.  The chamfered plate nests between the inner deck
    # flanges while two transverse beams visibly tie it into both pontoons.
    platform_outline = [
        (-0.430, -0.245), (0.300, -0.245), (0.365, -0.190),
        (0.365, 0.190), (0.300, 0.245), (-0.430, 0.245),
    ]
    objects += [
        box("forward_crossbeam", (0.335, 0, 0.188),
            (0.060, 0.755, 0.055), aluminum, 0.007),
        box("aft_crossbeam", (-0.405, 0, 0.188),
            (0.060, 0.755, 0.055), aluminum, 0.007),
        prism("embedded_equipment_bridge", platform_outline,
              0.205, 0.237, deck, bevel=0.007),
        box("port_platform_rail", (-0.030, 0.245, 0.216),
            (0.775, 0.036, 0.040), aluminum, 0.005),
        box("starboard_platform_rail", (-0.030, -0.245, 0.216),
            (0.775, 0.036, 0.040), aluminum, 0.005),
    ]

    # Low tapered electronics cover: it rises only 82 mm above the bridge and
    # keeps the long, low reference silhouette rather than reading as a cabin.
    cabin_outline = [(-0.260, -0.135), (0.090, -0.135), (0.145, -0.082),
                     (0.145, 0.082), (0.090, 0.135), (-0.260, 0.135)]
    objects.append(prism("electronics_hatch", cabin_outline, 0.238, 0.320,
                         cabin, bevel=0.008))

    # Each demi-hull receives its own inset battery hatch, as seen on the
    # sample boat. Dark under-frames create an actual seam instead of a painted
    # rectangle. A smaller payload cover sits on the central enclosure.
    for side_name, center_y in (("left", 0.405), ("right", -0.405)):
        objects.append(box(f"battery_hatch_{side_name}_frame",
                           (-0.21, center_y, 0.166),
                           (0.36, 0.205, 0.010), dark_trim, 0.008))
        objects.append(box(f"battery_hatch_{side_name}",
                           (-0.21, center_y, 0.178),
                           (0.335, 0.180, 0.016), hatch, 0.007))
    objects += [
        box("payload_hatch_frame", (-0.055, 0, 0.324),
            (0.215, 0.175, 0.010), dark_trim, 0.006),
        box("payload_hatch", (-0.055, 0, 0.332),
            (0.195, 0.155, 0.014), hatch, 0.006),
        box("port_deck_non_slip", (0.235, 0.405, 0.166),
            (0.30, 0.17, 0.008), deck, 0.006),
        box("starboard_deck_non_slip", (0.235, -0.405, 0.166),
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
    screw_count = sum("screw" in obj.name for obj in objects)
    handle_count = sum(obj.name.endswith("_grip") for obj in objects)
    print(f"Reference image: {REFERENCE}")
    print(f"USV-M1500 bounds min={tuple(round(v, 4) for v in low)}")
    print(f"USV-M1500 bounds max={tuple(round(v, 4) for v in high)}")
    print(f"USV-M1500 mesh size={tuple(round(v, 4) for v in size)} metres")
    print(f"USV-M1500 details: {handle_count} handles, {screw_count} fasteners")
    if not (1.47 <= size.x <= 1.52 and
            1.05 <= size.y <= 1.11 and
            0.46 <= size.z <= 0.60 and high.z <= 0.60):
        raise RuntimeError(
            "USV-M1500 visual is outside the 1.5 x 1.1 x 0.6 m design envelope")
    if not (4 <= handle_count <= 6 and 40 <= screw_count <= 80):
        raise RuntimeError("USV-M1500 reference detail count is outside its target range")
    export_collada(objects, OUTPUT)
    print(f"Exported Blender catamaran visual: {OUTPUT}")


if __name__ == "__main__":
    main()
