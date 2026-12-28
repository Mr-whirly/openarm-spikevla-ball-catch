#!/usr/bin/env python3
"""Build the workbench's visual-only MuJoCo bundle from the supplied R680 URDF ZIP.

Import-time dependencies: trimesh, pycollada, fast-simplification.
The workbench itself uses its existing MuJoCo renderer and needs none of them.
"""

import argparse
import hashlib
from io import BytesIO
from pathlib import Path, PurePosixPath
from tempfile import TemporaryDirectory
from xml.etree import ElementTree as ET
from zipfile import ZIP_DEFLATED, ZipFile

import numpy as np
import trimesh


PACKAGE = "r680_v2_description/"
MESH_PREFIX = f"package://{PACKAGE}meshes/"
OUTPUT = Path(__file__).resolve().parents[1] / "assets/r680_v2_visual.zip"
FACE_BUDGET = 24_000


def origin(node):
    pose = node.find("origin")
    if pose is None:
        return {}
    return {target: pose.attrib[key] for key, target in (("xyz", "pos"), ("rpy", "euler"))
            if key in pose.attrib}


def convert_mesh(source, dest, asset, uri, scale, cache):
    key = (uri, scale)
    if key in cache:
        return cache[key]
    path = PurePosixPath(uri.removeprefix(MESH_PREFIX))
    if not uri.startswith(MESH_PREFIX) or path.is_absolute() or ".." in path.parts:
        raise ValueError(f"Mesh path outside the package: {uri}")
    extension = path.suffix.lower()
    if extension not in (".stl", ".dae"):
        raise ValueError(f"Unsupported visual mesh: {uri}")
    raw = source.read(f"{PACKAGE}meshes/{path}")
    scene = trimesh.load_scene(BytesIO(raw), file_type=extension[1:])
    pieces = []
    for node in scene.graph.nodes_geometry:
        transform, geometry = scene.graph[node]
        mesh = scene.geometry[geometry].copy()
        material = getattr(mesh.visual, "material", None)
        rgba = None if material is None else np.asarray(material.main_color) / 255
        mesh.apply_transform(transform)
        # Bake the URDF's per-instance reflection and reverse face winding as needed.
        mesh.apply_scale(scale)
        mesh.merge_vertices(merge_tex=True, merge_norm=True)
        if len(mesh.faces) > FACE_BUDGET:
            mesh = mesh.simplify_quadric_decimation(face_count=FACE_BUDGET)
        name = f"mesh_{len(asset):03d}"
        filename = f"{name}.stl"
        dest.writestr(filename, mesh.export(file_type="stl"))
        ET.SubElement(asset, "mesh", name=name, file=filename, inertia="shell")
        pieces.append((name, None if rgba is None else " ".join(f"{v:.4f}" for v in rgba)))
    if not pieces:
        raise ValueError(f"Empty visual mesh: {uri}")
    cache[key] = pieces
    return pieces


def build(source, dest):
    urdf = source.read(f"{PACKAGE}urdf/r680_v2.urdf")
    robot = ET.fromstring(urdf)
    links = {link.attrib["name"]: link for link in robot.findall("link")}
    children = {name: [] for name in links}
    joints = {}
    for joint in robot.findall("joint"):
        parent = joint.find("parent").attrib["link"]
        child = joint.find("child").attrib["link"]
        children[parent].append(child)
        joints[child] = joint
    root, = set(links) - set(joints)
    colors = {m.attrib["name"]: m.find("color").attrib["rgba"] for m in robot.findall("material")}

    model = ET.Element("mujoco", model="R680 OpenArm v2 visual")
    ET.SubElement(model, "compiler", angle="radian", eulerseq="XYZ", inertiafromgeom="false")
    visual = ET.SubElement(model, "visual")
    ET.SubElement(visual, "global", offwidth="1440", offheight="540", fovy="40")
    ET.SubElement(visual, "quality", offsamples="4")
    ET.SubElement(visual, "headlight", ambient=".36 .36 .36", diffuse=".50 .50 .50", specular=".09 .09 .09")
    ET.SubElement(visual, "rgba", haze=".91 .93 .96 1", fog=".91 .93 .96 1")
    ET.SubElement(visual, "map", fogstart="1.5", fogend="6")
    asset = ET.SubElement(model, "asset")
    ET.SubElement(asset, "texture", name="studio", type="skybox", builtin="gradient", width="128", height="512",
                  rgb1=".94 .96 .98", rgb2=".89 .92 .95")
    ET.SubElement(asset, "texture", name="tiles", type="2d", builtin="flat", width="100", height="100",
                  rgb1=".92 .94 .96", mark="edge", markrgb=".78 .82 .86")
    ET.SubElement(asset, "material", name="floor", texture="tiles", texrepeat="4 4", texuniform="true",
                  specular="0", shininess="0")
    world = ET.SubElement(model, "worldbody")
    ET.SubElement(world, "light", type="directional", pos="2 -1 3", dir="-.75 .25 -2",
                  diffuse=".58 .58 .58", specular=".20 .20 .20", castshadow="false")
    ET.SubElement(world, "geom", name="floor", type="plane", size="0 0 .05",
                  material="floor", contype="0", conaffinity="0")
    cache = {}

    def add_link(name, parent):
        joint = joints.get(name)
        body = ET.SubElement(parent, "body", name=name, **(origin(joint) if joint is not None else {}))
        if joint is not None and joint.attrib["type"] != "fixed":
            kind = joint.attrib["type"]
            axes = {"continuous": "hinge", "revolute": "hinge", "prismatic": "slide"}
            limit = joint.find("limit")
            props = {"range": f"{limit.attrib['lower']} {limit.attrib['upper']}"} if kind != "continuous" else {}
            ET.SubElement(body, "joint", name=joint.attrib["name"], type=axes[kind],
                          axis=joint.find("axis").attrib["xyz"], **props)
            # MuJoCo requires inertias for movable bodies even for forward kinematics.
            ET.SubElement(body, "inertial", pos="0 0 0", mass="1", diaginertia=".01 .01 .01")
        for visual in links[name].findall("visual"):
            mesh = visual.find("geometry/mesh")
            scale = tuple(map(float, mesh.get("scale", "1 1 1").split()))
            material = visual.find("material")
            color = colors.get(material.get("name")) if material is not None else None
            for mesh_name, mesh_color in convert_mesh(source, dest, asset, mesh.attrib["filename"], scale, cache):
                ET.SubElement(body, "geom", type="mesh", mesh=mesh_name, contype="0", conaffinity="0",
                              rgba=color or mesh_color or ".70 .74 .77 1", **origin(visual))
        for child in children[name]:
            add_link(child, body)

    add_link(root, world)
    ET.indent(model)
    dest.writestr("model.xml", ET.tostring(model, encoding="utf-8"))
    dest.writestr("source/r680_v2.urdf", urdf)
    dest.writestr("source/LICENSE_OpenArm.txt", source.read(f"{PACKAGE}LICENSE_OpenArm.txt"))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path)
    parser.add_argument("--output", type=Path, default=OUTPUT)
    args = parser.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=args.output.parent) as workdir:
        staged = Path(workdir) / args.output.name
        with ZipFile(args.archive) as source, ZipFile(staged, "w", ZIP_DEFLATED) as dest:
            build(source, dest)
            dest.writestr("source/archive.sha256", hashlib.sha256(args.archive.read_bytes()).hexdigest() + "\n")
        staged.replace(args.output)


if __name__ == "__main__":
    main()
