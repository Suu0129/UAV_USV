#!/usr/bin/env python3
"""Generate uniformly scaled USV-M1500 demo-scene SDF variants.

The real-scale reference models remain unchanged. Geometry and translational
poses use S, mass uses S^3, and inertia uses S^5 (constant-density scaling).

The heterogeneous_332 world already used a 4x demonstration model. The
user-facing USV_SCENE_SCALE below is therefore an additional scale relative to
that existing scene asset, not a replacement that would accidentally shrink
the boats back toward their 1:1 engineering dimensions.
"""

from pathlib import Path
import xml.etree.ElementTree as ET


# Existing scene baseline and the requested enlargement of the currently
# visible fleet. Keep USV_SCENE_SCALE in the requested 1.0 .. 2.5 range.
EXISTING_SCENE_SCALE = 4.0
USV_SCENE_SCALE = 1.5
EFFECTIVE_SCENE_SCALE = EXISTING_SCENE_SCALE * USV_SCENE_SCALE
PACKAGE_DIR = Path(__file__).resolve().parent.parent
MODELS_DIR = PACKAGE_DIR / "models"
VARIANTS = {
    "usv_m1500_sensor_boat": "usv_m1500_demo_sensor_boat",
    "usv_m1500_blue": "usv_m1500_demo_blue",
    "usv_m1500_red": "usv_m1500_demo_red",
    "usv_m1500_green": "usv_m1500_demo_green",
}


def number(value):
    return f"{value:.10g}"


def scale_values(text, count, factor):
    values = text.split()
    if len(values) < count:
        raise ValueError(f"Expected at least {count} values, got: {text!r}")
    for index in range(count):
        values[index] = number(float(values[index]) * factor)
    return " ".join(values)


def parse_xml(path):
    parser = ET.XMLParser(target=ET.TreeBuilder(insert_comments=True))
    return ET.parse(path, parser=parser)


def generate_model(source_name, target_name):
    source = MODELS_DIR / source_name / "model.sdf"
    target_dir = MODELS_DIR / target_name
    target_dir.mkdir(parents=True, exist_ok=True)
    tree = parse_xml(source)
    root = tree.getroot()
    model = root.find("model")
    model.set("name", target_name)
    model.insert(0, ET.Comment(
        f" Uniform {number(EFFECTIVE_SCENE_SCALE)}x scale generated from "
        f"{source_name} ({number(EXISTING_SCENE_SCALE)}x existing scene "
        f"baseline x {number(USV_SCENE_SCALE)} requested enlargement); "
        "do not edit by hand. "))

    for pose in model.findall(".//pose"):
        if pose.text and pose.text.strip():
            pose.text = scale_values(pose.text, 3, EFFECTIVE_SCENE_SCALE)
    for size in model.findall(".//box/size"):
        size.text = scale_values(size.text, 3, EFFECTIVE_SCENE_SCALE)
    for radius in model.findall(".//cylinder/radius"):
        radius.text = number(float(radius.text) * EFFECTIVE_SCENE_SCALE)
    for length in model.findall(".//cylinder/length"):
        length.text = number(float(length.text) * EFFECTIVE_SCENE_SCALE)
    for radius in model.findall(".//sphere/radius"):
        radius.text = number(float(radius.text) * EFFECTIVE_SCENE_SCALE)
    for mesh_scale in model.findall(".//mesh/scale"):
        mesh_scale.text = scale_values(
            mesh_scale.text, 3, EFFECTIVE_SCENE_SCALE)

    mass_factor = EFFECTIVE_SCENE_SCALE ** 3
    inertia_factor = EFFECTIVE_SCENE_SCALE ** 5
    for mass in model.findall(".//inertial/mass"):
        mass.text = number(float(mass.text) * mass_factor)
    for component in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz"):
        for inertia in model.findall(f".//inertial/inertia/{component}"):
            inertia.text = number(float(inertia.text) * inertia_factor)

    ET.indent(tree, space="  ")
    tree.write(target_dir / "model.sdf", encoding="utf-8", xml_declaration=True)

    config_tree = parse_xml(MODELS_DIR / source_name / "model.config")
    config_name = config_tree.getroot().find("name")
    config_name.text = (
        f"{config_name.text} - {number(EFFECTIVE_SCENE_SCALE)}x Demo")
    description = config_tree.getroot().find("description")
    description.text = (
        f"{description.text} Uniformly scaled "
        f"{number(EFFECTIVE_SCENE_SCALE)}x for the large heterogeneous_332 "
        f"demonstration world; this is a {number(USV_SCENE_SCALE)}x increase "
        f"over its previous {number(EXISTING_SCENE_SCALE)}x scene size."
    )
    ET.indent(config_tree, space="  ")
    config_tree.write(target_dir / "model.config", encoding="utf-8",
                      xml_declaration=True)


def main():
    for source_name, target_name in VARIANTS.items():
        generate_model(source_name, target_name)
        print(
            f"Generated {target_name}: existing "
            f"{EXISTING_SCENE_SCALE}x x requested {USV_SCENE_SCALE}x = "
            f"effective {EFFECTIVE_SCENE_SCALE}x")


if __name__ == "__main__":
    main()
