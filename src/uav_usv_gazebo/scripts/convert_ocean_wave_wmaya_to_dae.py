#!/usr/bin/env python3
"""Convert the locally downloaded Sketchfab Ocean Wave - w/Maya asset.

This script never creates procedural wave geometry and never downloads data.
It reads the real asset below ``external_assets/ocean_wave_wmaya_sketchfab``.

The Sketchfab glTF is an unusual frame cache: 98 independent full water
meshes are enabled cumulatively by scale animation.  Exporting the complete
scene as a static DAE would overlap all 98 surfaces and create dark hills,
overdraw, and z-fighting.  We therefore select exactly the real ``frame_49``
snapshot, retain its source topology / UVs / material textures, centre it,
and compress only its vertical range to 0.40 m.  A second file is produced by
decimating that same source snapshot to 40 percent of its triangles.

Source attribution:
  Ocean Wave - w/Maya by Twin Dragon Studios / RHALL, CC-BY-4.0
  https://sketchfab.com/3d-models/ocean-wave-wmaya-03f0559f6b7646ea9014e2e72f71b198

Run with:
  blender --background --python \
    src/uav_usv_gazebo/scripts/convert_ocean_wave_wmaya_to_dae.py
"""

from array import array
import base64
import hashlib
import json
import math
from pathlib import Path
import re
import shutil
import struct
from urllib.parse import unquote
import xml.etree.ElementTree as ET

import bmesh
import bpy
from mathutils import Matrix, Vector
import numpy as np


TITLE = "Ocean Wave - w/Maya"
AUTHOR = "Twin Dragon Studios"
AUTHOR_URL = "https://sketchfab.com/RHALL"
SOURCE_URL = (
    "https://sketchfab.com/3d-models/"
    "ocean-wave-wmaya-03f0559f6b7646ea9014e2e72f71b198"
)
LICENSE = "CC-BY-4.0"

PACKAGE_DIR = Path(__file__).resolve().parent.parent
WORKSPACE_ROOT = PACKAGE_DIR.parent.parent
ASSET_DIR = WORKSPACE_ROOT / "external_assets" / "ocean_wave_wmaya_sketchfab"
MODEL_DIR = PACKAGE_DIR / "models" / "sketchfab_ocean_wave_wmaya"
MESH_DIR = MODEL_DIR / "meshes"
TEXTURE_DIR = MODEL_DIR / "materials" / "textures"
HIGH_DAE = MESH_DIR / "ocean_wave_wmaya.dae"
LOW_DAE = MESH_DIR / "ocean_wave_wmaya_lowpoly.dae"
PROVENANCE_PATH = MODEL_DIR / "SOURCE_PROVENANCE.json"

# The page mentions OBJ, so OBJ remains first priority.  The user's legal
# download currently provides a glTF package, which is the next usable input.
SOURCE_SUFFIX_PRIORITY = (".obj", ".glb", ".gltf", ".fbx", ".dae")
SOURCE_FRAME_NAME = "frame_49"
TARGET_WAVE_HEIGHT_M = 0.40
LOWPOLY_RATIO = 0.40


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def safe_id(value: str) -> str:
    cleaned = re.sub(r"[^A-Za-z0-9_.-]", "_", value or "source")
    if not cleaned[0].isalpha() and cleaned[0] != "_":
        cleaned = "id_" + cleaned
    return cleaned


def find_source() -> Path:
    if not ASSET_DIR.is_dir():
        raise FileNotFoundError(
            f"Downloaded Sketchfab directory is missing: {ASSET_DIR}")
    files = [path for path in ASSET_DIR.rglob("*") if path.is_file()]
    for suffix in SOURCE_SUFFIX_PRIORITY:
        matches = sorted(path for path in files if path.suffix.lower() == suffix)
        if matches:
            return matches[0]
    raise FileNotFoundError(
        "No OBJ, GLB, glTF, FBX, or DAE source exists below "
        f"{ASSET_DIR}; refusing to generate a replacement mesh")


def read_glb_json(path: Path):
    with path.open("rb") as stream:
        header = stream.read(12)
        if len(header) != 12:
            raise ValueError(f"Invalid GLB header: {path}")
        magic, version, _length = struct.unpack("<4sII", header)
        if magic != b"glTF" or version != 2:
            raise ValueError(f"Expected glTF 2.0 GLB: {path}")
        chunk_length, chunk_type = struct.unpack("<II", stream.read(8))
        if chunk_type != 0x4E4F534A:
            raise ValueError(f"First GLB chunk is not JSON: {path}")
        return json.loads(stream.read(chunk_length).decode("utf-8").rstrip("\0 "))


def read_source_document(path: Path):
    if path.suffix.lower() == ".gltf":
        return json.loads(path.read_text(encoding="utf-8"))
    if path.suffix.lower() == ".glb":
        return read_glb_json(path)
    return {}


def local_uri_path(source: Path, uri: str) -> Path:
    if uri.startswith(("http://", "https://")):
        raise ValueError(f"Remote dependency is forbidden: {uri}")
    return (source.parent / unquote(uri)).resolve()


def validate_source(source: Path, document):
    license_path = ASSET_DIR / "license.txt"
    if not license_path.is_file():
        raise FileNotFoundError(f"Sketchfab attribution file missing: {license_path}")
    license_text = license_path.read_text(encoding="utf-8", errors="replace")
    if SOURCE_URL not in license_text or LICENSE not in license_text:
        raise ValueError("license.txt does not identify the requested CC-BY-4.0 model")

    companions = [source.resolve(), license_path.resolve()]
    if document:
        extras = document.get("asset", {}).get("extras", {})
        embedded_source = extras.get("source")
        if embedded_source and embedded_source != SOURCE_URL:
            raise ValueError(
                "Downloaded glTF metadata identifies a different Sketchfab model: "
                f"{embedded_source}")
        embedded_author = extras.get("author", "")
        if embedded_author and "Twin Dragon Studios" not in embedded_author:
            raise ValueError(f"Unexpected source author: {embedded_author}")

        for buffer_doc in document.get("buffers", []):
            uri = buffer_doc.get("uri")
            if not uri or uri.startswith("data:"):
                continue
            path = local_uri_path(source, uri)
            if not path.is_file():
                raise FileNotFoundError(f"Missing glTF buffer: {path}")
            declared = buffer_doc.get("byteLength")
            if declared is not None and path.stat().st_size != int(declared):
                raise ValueError(
                    f"glTF buffer size mismatch for {path}: "
                    f"expected {declared}, got {path.stat().st_size}")
            companions.append(path)

        for image_doc in document.get("images", []):
            uri = image_doc.get("uri")
            if not uri or uri.startswith("data:"):
                continue
            path = local_uri_path(source, uri)
            if not path.is_file():
                raise FileNotFoundError(f"Missing glTF texture: {path}")
            companions.append(path)

    unique = []
    for item in companions:
        resolved = item.resolve()
        if resolved not in unique:
            unique.append(resolved)
    return license_path, unique


def import_source(path: Path) -> None:
    suffix = path.suffix.lower()
    if suffix in (".glb", ".gltf"):
        bpy.ops.import_scene.gltf(
            filepath=str(path), import_pack_images=False, import_shading="NORMALS")
    elif suffix == ".obj":
        bpy.ops.wm.obj_import(filepath=str(path))
    elif suffix == ".fbx":
        bpy.ops.import_scene.fbx(filepath=str(path), automatic_bone_orientation=True)
    elif suffix == ".dae":
        if not bpy.app.build_options.collada:
            raise RuntimeError(
                "This Blender build has no Collada importer; provide OBJ, GLB, "
                "glTF, or FBX")
        bpy.ops.wm.collada_import(filepath=str(path))
    else:
        raise ValueError(f"Unsupported source format: {path}")


def find_snapshot_object(document):
    meshes = [obj for obj in bpy.context.scene.objects if obj.type == "MESH"]
    if not meshes:
        raise RuntimeError("The downloaded model imported no mesh objects")

    if document.get("nodes") and document.get("meshes"):
        nodes = document["nodes"]
        parent_index = next(
            (index for index, node in enumerate(nodes)
             if node.get("name") == SOURCE_FRAME_NAME), None)
        if parent_index is not None:
            mesh_nodes = []
            stack = list(nodes[parent_index].get("children", []))
            while stack:
                index = stack.pop()
                node = nodes[index]
                if "mesh" in node:
                    mesh_nodes.append((index, int(node["mesh"]), node.get("name")))
                stack.extend(node.get("children", []))
            if len(mesh_nodes) != 1:
                raise RuntimeError(
                    f"Expected one mesh below {SOURCE_FRAME_NAME}, found "
                    f"{len(mesh_nodes)}")
            node_index, mesh_index, object_name = mesh_nodes[0]
            selected = bpy.data.objects.get(object_name)
            if selected is None or selected.type != "MESH":
                selected = next(
                    (obj for obj in meshes
                     if obj.data.name == document["meshes"][mesh_index].get("name")),
                    None)
            if selected is None:
                raise RuntimeError(
                    f"Could not map glTF node {node_index} to a Blender mesh")
            return selected, {
                "frame_name": SOURCE_FRAME_NAME,
                "node_index": node_index,
                "mesh_index": mesh_index,
                "imported_mesh_count": len(meshes),
            }

    # Non-glTF fallback: preserve the largest imported real mesh.
    selected = max(meshes, key=lambda obj: len(obj.data.polygons))
    return selected, {
        "frame_name": None,
        "node_index": None,
        "mesh_index": None,
        "imported_mesh_count": len(meshes),
    }


def make_static_source_copy(source_obj):
    # Copy only the selected source mesh data.  Do not evaluate the cumulative
    # scale animation and do not join the other 97 snapshots.
    mesh = source_obj.data.copy()
    output = bpy.data.objects.new("ocean_wave_wmaya_frame_49", mesh)
    bpy.context.scene.collection.objects.link(output)
    output.matrix_world = Matrix.Identity(4)
    for candidate in list(bpy.data.objects):
        if candidate != output:
            bpy.data.objects.remove(candidate, do_unlink=True)
    return output


def bounds(obj):
    points = [vertex.co for vertex in obj.data.vertices]
    low = Vector(tuple(min(point[axis] for point in points) for axis in range(3)))
    high = Vector(tuple(max(point[axis] for point in points) for axis in range(3)))
    return low, high


def orient_and_compress(obj):
    original_low, original_high = bounds(obj)
    sizes = original_high - original_low
    thinnest_axis = min(range(3), key=lambda axis: sizes[axis])
    orientation = "source-local Z already up"
    transform = Matrix.Identity(4)
    if thinnest_axis == 1:
        transform = Matrix.Rotation(math.radians(90.0), 4, "X")
        orientation = "rotated +90 degrees around X to make thin Y axis vertical"
    elif thinnest_axis == 0:
        transform = Matrix.Rotation(math.radians(-90.0), 4, "Y")
        orientation = "rotated -90 degrees around Y to make thin X axis vertical"
    if thinnest_axis != 2:
        for vertex in obj.data.vertices:
            vertex.co = transform @ vertex.co

    oriented_low, oriented_high = bounds(obj)
    centre_x = 0.5 * (oriented_low.x + oriented_high.x)
    centre_y = 0.5 * (oriented_low.y + oriented_high.y)
    centre_z = 0.5 * (oriented_low.z + oriented_high.z)
    source_height = oriented_high.z - oriented_low.z
    if source_height <= 0:
        raise RuntimeError("Selected source snapshot has zero vertical extent")
    vertical_scale = TARGET_WAVE_HEIGHT_M / source_height
    for vertex in obj.data.vertices:
        vertex.co.x -= centre_x
        vertex.co.y -= centre_y
        vertex.co.z = (vertex.co.z - centre_z) * vertical_scale

    bm = bmesh.new()
    bm.from_mesh(obj.data)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.to_mesh(obj.data)
    bm.free()
    for polygon in obj.data.polygons:
        polygon.use_smooth = True
    obj.data.validate(clean_customdata=False)
    obj.data.update(calc_edges=True)
    final_low, final_high = bounds(obj)
    return {
        "original_min": list(original_low),
        "original_max": list(original_high),
        "orientation": orientation,
        "oriented_size": list(oriented_high - oriented_low),
        "vertical_scale": vertical_scale,
        "final_min": list(final_low),
        "final_max": list(final_high),
    }


def triangle_count(obj):
    obj.data.calc_loop_triangles()
    return len(obj.data.loop_triangles)


def make_lowpoly(high_obj):
    low = high_obj.copy()
    low.data = high_obj.data.copy()
    low.name = "ocean_wave_wmaya_frame_49_lowpoly"
    bpy.context.scene.collection.objects.link(low)
    modifier = low.modifiers.new(name="source_mesh_decimate_40pct", type="DECIMATE")
    modifier.decimate_type = "COLLAPSE"
    modifier.ratio = LOWPOLY_RATIO
    modifier.use_collapse_triangulate = True
    bpy.context.view_layer.objects.active = low
    low.select_set(True)
    bpy.ops.object.modifier_apply(modifier=modifier.name)
    low.select_set(False)
    for polygon in low.data.polygons:
        polygon.use_smooth = True
    low.data.update(calc_edges=True)
    return low


def source_texture_slots(source: Path, document, mesh_index):
    if not document.get("materials") or not document.get("textures"):
        return {}, None
    material_index = 0
    if mesh_index is not None:
        primitive = document["meshes"][mesh_index].get("primitives", [{}])[0]
        material_index = int(primitive.get("material", 0))
    material = document["materials"][material_index]
    textures = document.get("textures", [])
    images = document.get("images", [])

    def resolve(info):
        if not info or "index" not in info:
            return None
        texture_index = int(info["index"])
        image_index = int(textures[texture_index].get("source", -1))
        if image_index < 0 or image_index >= len(images):
            raise ValueError(f"Invalid image for glTF texture {texture_index}")
        uri = images[image_index].get("uri")
        if not uri or uri.startswith("data:"):
            return None
        return local_uri_path(source, uri)

    pbr = material.get("pbrMetallicRoughness", {})
    extension = material.get("extensions", {}).get("KHR_materials_transmission", {})
    return {
        "base_color": resolve(pbr.get("baseColorTexture")),
        "metallic_roughness": resolve(pbr.get("metallicRoughnessTexture")),
        "normal": resolve(material.get("normalTexture")),
        "occlusion": resolve(material.get("occlusionTexture")),
        "emissive": resolve(material.get("emissiveTexture")),
        "transmission": resolve(extension.get("transmissionTexture")),
    }, material


def copy_source_textures(source: Path, document):
    if TEXTURE_DIR.exists():
        shutil.rmtree(TEXTURE_DIR)
    TEXTURE_DIR.mkdir(parents=True, exist_ok=True)
    copied = []
    for index, image_doc in enumerate(document.get("images", [])):
        uri = image_doc.get("uri")
        name = image_doc.get("name") or f"image_{index}"
        if uri and uri.startswith("data:"):
            header, payload = uri.split(",", 1)
            extension = ".png" if "png" in header else ".jpg"
            output = TEXTURE_DIR / f"{safe_id(name)}{extension}"
            output.write_bytes(base64.b64decode(payload))
        elif uri:
            original = local_uri_path(source, uri)
            output = TEXTURE_DIR / original.name
            shutil.copy2(original, output)
        else:
            raise RuntimeError(
                "Embedded image without URI is unsupported by this auditable converter")
        copied.append(output)
    return copied


def load_pixels(path: Path, non_color=False):
    image = bpy.data.images.load(str(path), check_existing=False)
    if non_color:
        image.colorspace_settings.name = "Non-Color"
    width, height = image.size
    pixels = np.empty(width * height * 4, dtype=np.float32)
    image.pixels.foreach_get(pixels)
    bpy.data.images.remove(image)
    return width, height, pixels.reshape((-1, 4))


def save_pixels(path: Path, width, height, pixels, colorspace):
    image = bpy.data.images.new(
        path.stem, width=width, height=height, alpha=True, float_buffer=False)
    image.colorspace_settings.name = colorspace
    image.pixels.foreach_set(np.asarray(pixels, dtype=np.float32).reshape(-1))
    image.filepath_raw = str(path)
    image.file_format = "PNG"
    image.save()
    bpy.data.images.remove(image)


def make_gazebo_maps(texture_slots):
    generated = {}
    base = texture_slots.get("base_color")
    if base:
        width, height, pixels = load_pixels(base, non_color=False)
        opaque = pixels.copy()
        opaque[:, 3] = 1.0
        output = TEXTURE_DIR / "blinn1SG_baseColor_gazebo_opaque.png"
        save_pixels(output, width, height, opaque, "sRGB")
        generated["albedo"] = output

    packed = texture_slots.get("metallic_roughness")
    if packed:
        width, height, pixels = load_pixels(packed, non_color=True)
        for semantic, channel in (("roughness", 1), ("metalness", 2)):
            values = pixels[:, channel]
            output_pixels = np.empty_like(pixels)
            output_pixels[:, 0] = values
            output_pixels[:, 1] = values
            output_pixels[:, 2] = values
            output_pixels[:, 3] = 1.0
            output = TEXTURE_DIR / f"blinn1SG_{semantic}_gazebo.png"
            save_pixels(output, width, height, output_pixels, "Non-Color")
            generated[semantic] = output
    return generated


def material_values(material):
    pbr = (material or {}).get("pbrMetallicRoughness", {})
    return {
        "name": (material or {}).get("name", "blinn1SG"),
        "base_color": pbr.get("baseColorFactor", [1, 1, 1, 1]),
        "metallic": float(pbr.get("metallicFactor", 1.0)),
        "roughness": float(pbr.get("roughnessFactor", 1.0)),
    }


def export_collada(obj, output: Path, material, albedo_path: Path,
                   source: Path, snapshot):
    """Write a compact Collada 1.4.1 file from the imported source mesh."""
    namespace = "http://www.collada.org/2005/11/COLLADASchema"
    ET.register_namespace("", namespace)
    tag = lambda name: f"{{{namespace}}}{name}"
    root = ET.Element(tag("COLLADA"), {"version": "1.4.1"})
    root.append(ET.Comment(
        "Real Sketchfab frame_49 snapshot; no procedural geometry. "
        "Z-only compression and optional source-mesh decimation are recorded "
        "in SOURCE_PROVENANCE.json."))

    asset = ET.SubElement(root, tag("asset"))
    contributor = ET.SubElement(asset, tag("contributor"))
    ET.SubElement(contributor, tag("author")).text = AUTHOR
    ET.SubElement(contributor, tag("author_website")).text = AUTHOR_URL
    ET.SubElement(contributor, tag("authoring_tool")).text = (
        f"Blender {bpy.app.version_string}; source-mesh Collada serializer")
    ET.SubElement(contributor, tag("source_data")).text = SOURCE_URL
    ET.SubElement(asset, tag("copyright")).text = (
        f"{TITLE} by {AUTHOR}, licensed {LICENSE}")
    ET.SubElement(asset, tag("unit"), {"name": "meter", "meter": "1"})
    ET.SubElement(asset, tag("up_axis")).text = "Z_UP"

    values = material_values(material)
    base = [float(item) for item in values["base_color"]]
    image_uri = f"../materials/textures/{albedo_path.name}"
    library_images = ET.SubElement(root, tag("library_images"))
    image = ET.SubElement(library_images, tag("image"), {"id": "source_albedo"})
    ET.SubElement(image, tag("init_from")).text = image_uri

    effects = ET.SubElement(root, tag("library_effects"))
    effect = ET.SubElement(effects, tag("effect"), {"id": "source_effect"})
    profile = ET.SubElement(effect, tag("profile_COMMON"))
    surface_param = ET.SubElement(profile, tag("newparam"), {"sid": "albedo_surface"})
    surface = ET.SubElement(surface_param, tag("surface"), {"type": "2D"})
    ET.SubElement(surface, tag("init_from")).text = "source_albedo"
    sampler_param = ET.SubElement(profile, tag("newparam"), {"sid": "albedo_sampler"})
    sampler = ET.SubElement(sampler_param, tag("sampler2D"))
    ET.SubElement(sampler, tag("source")).text = "albedo_surface"
    technique = ET.SubElement(profile, tag("technique"), {"sid": "common"})
    phong = ET.SubElement(technique, tag("phong"))
    ambient = ET.SubElement(phong, tag("ambient"))
    ET.SubElement(ambient, tag("color")).text = "0.018 0.12 0.16 1"
    diffuse = ET.SubElement(phong, tag("diffuse"))
    ET.SubElement(diffuse, tag("texture"), {
        "texture": "albedo_sampler", "texcoord": "TEXCOORD0"})
    specular = ET.SubElement(phong, tag("specular"))
    ET.SubElement(specular, tag("color")).text = "0.28 0.36 0.40 1"
    shininess = ET.SubElement(phong, tag("shininess"))
    ET.SubElement(shininess, tag("float")).text = "36"

    materials = ET.SubElement(root, tag("library_materials"))
    material_element = ET.SubElement(
        materials, tag("material"), {"id": "source_material", "name": values["name"]})
    ET.SubElement(material_element, tag("instance_effect"), {"url": "#source_effect"})

    mesh = obj.data
    mesh.calc_loop_triangles()
    if mesh.uv_layers.active is None:
        raise RuntimeError("Selected real source frame lost its UV map")
    positions = [vertex.co for vertex in mesh.vertices]
    normals = [loop.normal.normalized() for loop in mesh.loops]
    uvs = [tuple(entry.uv) for entry in mesh.uv_layers.active.data]

    geometries = ET.SubElement(root, tag("library_geometries"))
    geometry = ET.SubElement(
        geometries, tag("geometry"), {"id": "wave_geometry", "name": obj.name})
    mesh_xml = ET.SubElement(geometry, tag("mesh"))

    def float_source(source_id, rows, params):
        source_xml = ET.SubElement(mesh_xml, tag("source"), {"id": source_id})
        flat = [float(value) for row in rows for value in row]
        values_xml = ET.SubElement(source_xml, tag("float_array"), {
            "id": f"{source_id}_array", "count": str(len(flat))})
        values_xml.text = " ".join(f"{value:.9g}" for value in flat)
        accessor = ET.SubElement(
            ET.SubElement(source_xml, tag("technique_common")), tag("accessor"), {
                "source": f"#{source_id}_array", "count": str(len(rows)),
                "stride": str(len(params))})
        for param in params:
            ET.SubElement(accessor, tag("param"), {"name": param, "type": "float"})

    float_source("wave_positions", positions, "XYZ")
    float_source("wave_normals", normals, "XYZ")
    float_source("wave_uv", uvs, "ST")
    vertices = ET.SubElement(mesh_xml, tag("vertices"), {"id": "wave_vertices"})
    ET.SubElement(vertices, tag("input"), {
        "semantic": "POSITION", "source": "#wave_positions"})
    triangles = ET.SubElement(mesh_xml, tag("triangles"), {
        "count": str(len(mesh.loop_triangles)), "material": "source_symbol"})
    ET.SubElement(triangles, tag("input"), {
        "semantic": "VERTEX", "source": "#wave_vertices", "offset": "0"})
    ET.SubElement(triangles, tag("input"), {
        "semantic": "NORMAL", "source": "#wave_normals", "offset": "1"})
    ET.SubElement(triangles, tag("input"), {
        "semantic": "TEXCOORD", "source": "#wave_uv", "offset": "2", "set": "0"})
    indices = array("I")
    for triangle in mesh.loop_triangles:
        for vertex_index, loop_index in zip(triangle.vertices, triangle.loops):
            indices.extend((vertex_index, loop_index, loop_index))
    ET.SubElement(triangles, tag("p")).text = " ".join(str(item) for item in indices)

    scenes = ET.SubElement(root, tag("library_visual_scenes"))
    visual_scene = ET.SubElement(
        scenes, tag("visual_scene"), {"id": "OceanWaveScene", "name": "OceanWaveScene"})
    node = ET.SubElement(visual_scene, tag("node"), {
        "id": "ocean_wave_node", "name": obj.name, "type": "NODE"})
    instance = ET.SubElement(node, tag("instance_geometry"), {"url": "#wave_geometry"})
    common = ET.SubElement(
        ET.SubElement(instance, tag("bind_material")), tag("technique_common"))
    bound = ET.SubElement(common, tag("instance_material"), {
        "symbol": "source_symbol", "target": "#source_material"})
    ET.SubElement(bound, tag("bind_vertex_input"), {
        "semantic": "TEXCOORD0", "input_semantic": "TEXCOORD", "input_set": "0"})
    scene = ET.SubElement(root, tag("scene"))
    ET.SubElement(scene, tag("instance_visual_scene"), {"url": "#OceanWaveScene"})

    extra = ET.SubElement(root, tag("extra"))
    provenance = ET.SubElement(extra, tag("technique"), {"profile": "SOURCE_PROVENANCE"})
    ET.SubElement(provenance, tag("source_url")).text = SOURCE_URL
    ET.SubElement(provenance, tag("source_file")).text = source.name
    ET.SubElement(provenance, tag("source_sha256")).text = sha256(source)
    ET.SubElement(provenance, tag("source_frame")).text = str(snapshot["frame_name"])
    ET.SubElement(provenance, tag("source_mesh_index")).text = str(snapshot["mesh_index"])
    ET.SubElement(provenance, tag("license")).text = LICENSE

    ET.indent(root, space="  ")
    output.parent.mkdir(parents=True, exist_ok=True)
    ET.ElementTree(root).write(output, encoding="utf-8", xml_declaration=True)


def mesh_summary(document):
    accessors = document.get("accessors", [])
    result = []
    for mesh_index, mesh in enumerate(document.get("meshes", [])):
        for primitive in mesh.get("primitives", []):
            position = primitive.get("attributes", {}).get("POSITION")
            indices = primitive.get("indices")
            result.append({
                "mesh_index": mesh_index,
                "vertices": int(accessors[position]["count"]) if position is not None else None,
                "triangles": int(accessors[indices]["count"]) // 3 if indices is not None else None,
                "attributes": sorted(primitive.get("attributes", {}).keys()),
                "material": primitive.get("material"),
            })
    return result


def write_provenance(source, document, companions, snapshot, transform,
                     source_material, copied, generated, high, low):
    summaries = mesh_summary(document)
    manifest = {
        "source": {
            "title": TITLE,
            "author": AUTHOR,
            "author_url": AUTHOR_URL,
            "url": SOURCE_URL,
            "license": LICENSE,
            "path": str(source.relative_to(WORKSPACE_ROOT)),
            "sha256": sha256(source),
            "asset_metadata": document.get("asset", {}),
            "mesh_frames": len(document.get("meshes", [])),
            "animations": len(document.get("animations", [])),
            "total_triangles_all_frames": sum(
                item["triangles"] or 0 for item in summaries),
            "mesh_summaries": summaries,
            "material": source_material,
            "companions": [
                {
                    "path": str(path.relative_to(WORKSPACE_ROOT)),
                    "bytes": path.stat().st_size,
                    "sha256": sha256(path),
                }
                for path in companions
            ],
        },
        "conversion": {
            "blender_version": bpy.app.version_string,
            "native_collada_available": bool(bpy.app.build_options.collada),
            "selected_snapshot": snapshot,
            "reason_for_single_snapshot": (
                "The source is a 98-mesh cumulative scale-animation frame cache; "
                "exporting all frames would overlap complete water surfaces."),
            "geometry_operations": [
                "copy exactly one downloaded source-frame mesh",
                transform["orientation"],
                "translate XY centre and Z mid-height to the origin",
                f"compress source Z range only to {TARGET_WAVE_HEIGHT_M:.2f} m",
                "recalculate normals after non-uniform Z transform",
                f"derive lowpoly from the same source mesh at ratio {LOWPOLY_RATIO:.2f}",
            ],
            "not_used": [
                "procedural geometry", "generated wave displacement",
                "web download", "complex mesh collision", "multi-frame overlap",
            ],
            "transform": transform,
            "highpoly": {
                "vertices": len(high.data.vertices),
                "triangles": triangle_count(high),
            },
            "lowpoly": {
                "vertices": len(low.data.vertices),
                "triangles": triangle_count(low),
                "ratio_requested": LOWPOLY_RATIO,
            },
            "copied_source_textures": [
                str(path.relative_to(WORKSPACE_ROOT)) for path in copied],
            "derived_gazebo_maps": {
                key: str(path.relative_to(WORKSPACE_ROOT))
                for key, path in generated.items()
            },
        },
        "outputs": {},
    }
    for label, path in (("high_dae", HIGH_DAE), ("lowpoly_dae", LOW_DAE)):
        manifest["outputs"][label] = {
            "path": str(path.relative_to(WORKSPACE_ROOT)),
            "bytes": path.stat().st_size,
            "sha256": sha256(path),
        }
    MODEL_DIR.mkdir(parents=True, exist_ok=True)
    PROVENANCE_PATH.write_text(
        json.dumps(manifest, indent=2, ensure_ascii=False) + "\n",
        encoding="utf-8")


def main():
    source = find_source()
    document = read_source_document(source)
    license_path, companions = validate_source(source, document)
    print(f"Verified local Sketchfab source: {source}")
    print(f"Source SHA-256: {sha256(source)}")
    print(
        f"Source: {len(document.get('meshes', []))} mesh frames, "
        f"{len(document.get('animations', []))} animation, "
        f"{len(document.get('images', []))} images")

    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.context.scene.unit_settings.system = "METRIC"
    bpy.context.scene.unit_settings.scale_length = 1.0
    import_source(source)
    selected, snapshot = find_snapshot_object(document)
    print(
        f"Selected only {snapshot['frame_name']} / mesh {snapshot['mesh_index']} "
        f"from {snapshot['imported_mesh_count']} imported frame meshes")
    high = make_static_source_copy(selected)
    transform = orient_and_compress(high)
    high_triangles = triangle_count(high)
    print(
        f"Source-derived high mesh: {len(high.data.vertices)} vertices, "
        f"{high_triangles} triangles, height {TARGET_WAVE_HEIGHT_M:.2f} m")
    low = make_lowpoly(high)
    print(
        f"Source-derived low mesh: {len(low.data.vertices)} vertices, "
        f"{triangle_count(low)} triangles")

    texture_slots, source_material = source_texture_slots(
        source, document, snapshot["mesh_index"])
    copied = copy_source_textures(source, document)
    # Resolve texture slots to their copied model paths before making derived maps.
    copied_by_name = {path.name: path for path in copied}
    copied_slots = {
        key: copied_by_name.get(path.name) if path else None
        for key, path in texture_slots.items()
    }
    generated = make_gazebo_maps(copied_slots)
    if "albedo" not in generated:
        raise RuntimeError("Source base-color texture was not preserved")

    MESH_DIR.mkdir(parents=True, exist_ok=True)
    export_collada(
        high, HIGH_DAE, source_material, generated["albedo"], source, snapshot)
    export_collada(
        low, LOW_DAE, source_material, generated["albedo"], source, snapshot)
    shutil.copy2(license_path, MODEL_DIR / "LICENSE.txt")
    write_provenance(
        source, document, companions, snapshot, transform, source_material,
        copied, generated, high, low)

    print(f"High source-derived DAE: {HIGH_DAE}")
    print(f"Low source-derived DAE:  {LOW_DAE}")
    print(f"Provenance manifest:     {PROVENANCE_PATH}")
    print("No procedural mesh, web download, or mesh collision was created")


if __name__ == "__main__":
    main()
