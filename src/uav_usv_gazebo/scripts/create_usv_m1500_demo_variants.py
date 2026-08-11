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
SOURCE_VARIANTS = {
    "usv_m1500_blue": {
        "namespace": "USV_M15001",
        "number": "01",
        "config_name": "USV-M1500 Blue Catamaran",
        "ambient": "0.02 0.10 0.42 1",
        "diffuse": "0.04 0.28 0.92 1",
    },
    "usv_m1500_red": {
        "namespace": "USV_M15002",
        "number": "02",
        "config_name": "USV-M1500 Red Catamaran",
        "ambient": "0.42 0.035 0.025 1",
        "diffuse": "0.92 0.07 0.045 1",
    },
    "usv_m1500_green": {
        "namespace": "USV_M15003",
        "number": "03",
        "config_name": "USV-M1500 Green Catamaran",
        "ambient": "0.025 0.32 0.12 1",
        "diffuse": "0.05 0.78 0.25 1",
    },
}
VARIANTS = {
    "usv_m1500_sensor_boat": "usv_m1500_demo_sensor_boat",
    "usv_m1500_blue": "usv_m1500_demo_blue",
    "usv_m1500_red": "usv_m1500_demo_red",
    "usv_m1500_green": "usv_m1500_demo_green",
}

NEUTRAL_AMBIENT = "0.18 0.20 0.22 1"
NEUTRAL_DIFFUSE = "0.34 0.37 0.40 1"
NUMBER_AMBIENT = "0.55 0.58 0.60 1"
NUMBER_DIFFUSE = "0.92 0.94 0.95 1"

# Seven-segment glyphs keep the fleet number legible without introducing a
# font, texture or a second hull mesh.  Coordinates are in the 1:1 engineering
# model and are scaled together with every other demo visual below.
DIGIT_SEGMENTS = {
    "0": "abcdef",
    "1": "bc",
    "2": "abdeg",
    "3": "abcdg",
}
SEGMENT_POSES = {
    # x is fore / aft and y is port / starboard on the upward-facing ID plate.
    "a": (0.021, 0.000, 0.006, 0.026),
    "b": (0.0105, -0.013, 0.021, 0.006),
    "c": (-0.0105, -0.013, 0.021, 0.006),
    "d": (-0.021, 0.000, 0.006, 0.026),
    "e": (-0.0105, 0.013, 0.021, 0.006),
    "f": (0.0105, 0.013, 0.021, 0.006),
    "g": (0.000, 0.000, 0.006, 0.026),
}


def generate_source_variants():
    """Regenerate fleet colours from the canonical engineering model.

    Keeping one structural source prevents links, joints, collisions and
    thruster plugins from silently drifting between the three boats.
    """
    canonical_dir = MODELS_DIR / "usv_m1500_sensor_boat"
    canonical_sdf = (canonical_dir / "model.sdf").read_text(encoding="utf-8")
    canonical_config = (canonical_dir / "model.config").read_text(
        encoding="utf-8")

    for target_name, settings in SOURCE_VARIANTS.items():
        target_dir = MODELS_DIR / target_name
        target_dir.mkdir(parents=True, exist_ok=True)

        sdf_text = canonical_sdf.replace(
            'name="usv_m1500_sensor_boat"', f'name="{target_name}"', 1)
        if sdf_text == canonical_sdf:
            raise ValueError("Canonical M1500 model name was not found")

        # Only the two side stripes and the small ID plate use this neutral
        # material in the canonical model.
        ambient_tag = f"<ambient>{NEUTRAL_AMBIENT}</ambient>"
        diffuse_tag = f"<diffuse>{NEUTRAL_DIFFUSE}</diffuse>"
        if sdf_text.count(ambient_tag) != 3 or sdf_text.count(diffuse_tag) != 3:
            raise ValueError("Unexpected canonical fleet-marker material count")
        sdf_text = sdf_text.replace(
            ambient_tag, f"<ambient>{settings['ambient']}</ambient>")
        sdf_text = sdf_text.replace(
            diffuse_tag, f"<diffuse>{settings['diffuse']}</diffuse>")

        namespace = settings["namespace"]
        sdf_text = sdf_text.replace("/usv_m1500/", f"/{namespace}/")
        sdf_text = sdf_text.replace(
            "<namespace>usv_m1500</namespace>",
            f"<namespace>{namespace}</namespace>")
        (target_dir / "model.sdf").write_text(sdf_text, encoding="utf-8")

        config_text = canonical_config.replace(
            "<name>USV-M1500 Sensor Catamaran</name>",
            f"<name>{settings['config_name']}</name>", 1)
        (target_dir / "model.config").write_text(
            config_text, encoding="utf-8")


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


def _set_box_visual(visual, pose, size):
    """Set one marker visual without touching any collision geometry."""
    pose_element = visual.find("pose")
    size_element = visual.find("./geometry/box/size")
    if pose_element is None or size_element is None:
        raise ValueError(
            f"Fleet marker {visual.get('name')!r} is not a box visual")
    pose_element.text = " ".join(number(value) for value in (*pose, 0, 0, 0))
    size_element.text = " ".join(number(value) for value in size)


def _number_segment_visual(name, pose, size):
    """Create one light-coloured seven-segment bar for a fleet number."""
    visual = ET.Element("visual", {"name": name})
    ET.SubElement(visual, "pose").text = " ".join(
        number(value) for value in (*pose, 0, 0, 0))
    geometry = ET.SubElement(visual, "geometry")
    box = ET.SubElement(geometry, "box")
    ET.SubElement(box, "size").text = " ".join(
        number(value) for value in size)
    material = ET.SubElement(visual, "material")
    ET.SubElement(material, "ambient").text = NUMBER_AMBIENT
    ET.SubElement(material, "diffuse").text = NUMBER_DIFFUSE
    ET.SubElement(material, "specular").text = "0.18 0.20 0.22 1"
    return visual


def style_demo_fleet_markers(model, fleet_number):
    """Keep demo markings subtle and add a readable 01 / 02 / 03 plate.

    The canonical model and its engineering-scale colour variants stay the
    single source of physics, sensors and plugins.  This function only changes
    three demo visuals and appends small, non-colliding number visuals.
    """
    base_link = model.find("./link[@name='base_link']")
    if base_link is None:
        raise ValueError("USV-M1500 base_link was not found")

    markers = {
        visual.get("name"): visual
        for visual in base_link.findall("visual")
        if visual.get("name", "").startswith("fleet_")
    }
    required = {
        "fleet_port_stripe",
        "fleet_starboard_stripe",
        "fleet_id_plate",
    }
    if set(markers) != required:
        raise ValueError(
            f"Unexpected USV-M1500 fleet markers: {sorted(markers)}")

    # The stripe is flush with each outer hull and deliberately much thinner
    # than the neutral aluminium body.  All values are still at 1:1 here and
    # are uniformly scaled with the rest of the demo model below.
    _set_box_visual(
        markers["fleet_port_stripe"],
        (-0.08, 0.547, 0.075),
        (0.56, 0.006, 0.022),
    )
    _set_box_visual(
        markers["fleet_starboard_stripe"],
        (-0.08, -0.547, 0.075),
        (0.56, 0.006, 0.022),
    )
    _set_box_visual(
        markers["fleet_id_plate"],
        (-0.11, 0.0, 0.344),
        (0.105, 0.086, 0.008),
    )

    if len(fleet_number) != 2 or any(
            digit not in DIGIT_SEGMENTS for digit in fleet_number):
        raise ValueError(f"Unsupported fleet number: {fleet_number!r}")

    children = list(base_link)
    insert_at = children.index(markers["fleet_id_plate"]) + 1
    base_link.insert(insert_at, ET.Comment(
        f" Seven-segment fleet number {fleet_number}; visual only. "))
    insert_at += 1
    for digit_index, (digit, digit_y) in enumerate(
            zip(fleet_number, (0.022, -0.022))):
        for segment in DIGIT_SEGMENTS[digit]:
            offset_x, offset_y, size_x, size_y = SEGMENT_POSES[segment]
            visual = _number_segment_visual(
                f"fleet_number_{digit_index}_{segment}",
                (-0.11 + offset_x, digit_y + offset_y, 0.3485),
                (size_x, size_y, 0.003),
            )
            base_link.insert(insert_at, visual)
            insert_at += 1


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

    settings = SOURCE_VARIANTS.get(source_name)
    if settings is not None:
        style_demo_fleet_markers(model, settings["number"])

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
    for radii in model.findall(".//ellipsoid/radii"):
        radii.text = scale_values(
            radii.text, 3, EFFECTIVE_SCENE_SCALE)
    for mesh_scale in model.findall(".//mesh/scale"):
        mesh_scale.text = scale_values(
            mesh_scale.text, 3, EFFECTIVE_SCENE_SCALE)
    # Thruster plugin dimensions are not geometry children, so scale them
    # explicitly.  Force limits follow S^3 to preserve acceleration for the
    # constant-density demonstration model.
    for diameter in model.findall(".//plugin/propeller_diameter"):
        diameter.text = number(float(diameter.text) * EFFECTIVE_SCENE_SCALE)

    mass_factor = EFFECTIVE_SCENE_SCALE ** 3
    inertia_factor = EFFECTIVE_SCENE_SCALE ** 5
    for mass in model.findall(".//inertial/mass"):
        mass.text = number(float(mass.text) * mass_factor)
    for max_thrust in model.findall(".//plugin/max_thrust_cmd"):
        max_thrust.text = number(float(max_thrust.text) * mass_factor)
    for min_thrust in model.findall(".//plugin/min_thrust_cmd"):
        min_thrust.text = number(float(min_thrust.text) * mass_factor)
    for total_mass in model.findall(
            ".//plugin[@filename='libUSVWaveBuoyancyPlugin.so']/total_mass"):
        total_mass.text = number(float(total_mass.text) * mass_factor)
    for tag in ("equilibrium_depth", "max_submerge_depth"):
        for value in model.findall(
                ".//plugin[@filename='libUSVWaveBuoyancyPlugin.so']/" + tag):
            value.text = number(
                float(value.text) * EFFECTIVE_SCENE_SCALE)
    for tag in ("amplitude", "wavelength"):
        for value in model.findall(
                ".//plugin[@filename='libUSVWaveBuoyancyPlugin.so']/wave/" +
                tag):
            value.text = number(
                float(value.text) * EFFECTIVE_SCENE_SCALE)
    for damping in model.findall(
            ".//plugin[@filename='libUSVWaveBuoyancyPlugin.so']/"
            "linear_damping"):
        damping.text = scale_values(damping.text, 3, mass_factor)
    for damping in model.findall(
            ".//plugin[@filename='libUSVWaveBuoyancyPlugin.so']/"
            "angular_damping"):
        damping.text = scale_values(damping.text, 3, inertia_factor)
    for tag in ("xDotU", "yDotV", "zDotW", "xU", "xUabsU",
                "yV", "yVabsV", "zW", "zWabsW"):
        for coefficient in model.findall(f".//plugin/{tag}"):
            coefficient.text = number(
                float(coefficient.text) * mass_factor)
    for tag in ("kDotP", "mDotQ", "nDotR", "kP", "kPabsP",
                "mQ", "mQabsQ", "nR", "nRabsR"):
        for coefficient in model.findall(f".//plugin/{tag}"):
            coefficient.text = number(
                float(coefficient.text) * inertia_factor)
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
    generate_source_variants()
    for source_name, target_name in VARIANTS.items():
        generate_model(source_name, target_name)
        print(
            f"Generated {target_name}: existing "
            f"{EXISTING_SCENE_SCALE}x x requested {USV_SCENE_SCALE}x = "
            f"effective {EFFECTIVE_SCENE_SCALE}x")


if __name__ == "__main__":
    main()
