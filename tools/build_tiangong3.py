"""Build the Tiangong 3 MJCF before write_urdf_limits, build_retarget_slots and build_colliders.

The seven fixed joints of the source URDF carry sensors and the two hands. Their meshes and
spatial inertias belong to the parent hinge body in the retarget model.
"""
import argparse
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation


def fmt(values):
    return " ".join(f"{v:.16g}" for v in values)


def pose(el):
    origin = el.find("origin")
    return (np.fromstring(origin.get("xyz"), sep=" "),
            Rotation.from_euler("xyz", np.fromstring(origin.get("rpy"), sep=" ")))


def inertia(parts):
    """Sum the tensors in the body frame about the combined centre of mass."""
    terms = []
    for link, pos, rot in parts:
        inertial = link.find("inertial")
        mass = float(inertial.find("mass").get("value"))
        p, r = pose(inertial)
        tensor = inertial.find("inertia")
        xx, yy, zz, xy, xz, yz = (float(tensor.get(k)) for k in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz"))
        mat = (rot * r).as_matrix()
        terms.append((mass, pos + rot.apply(p), mat @ [[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]] @ mat.T))
    total = sum(m for m, _, _ in terms)
    center = sum(m * p for m, p, _ in terms) / total
    result = np.zeros((3, 3))
    for m, p, tensor in terms:
        d = p - center
        result += tensor + m * ((d @ d) * np.eye(3) - np.outer(d, d))
    return dict(mass=str(total), pos=fmt(center), fullinertia=fmt(result[[0, 1, 2, 0, 0, 1], [0, 1, 2, 1, 2, 2]]))


def build(urdf):
    links = {link.get("name"): link for link in urdf.findall("link")}
    children = {name: [] for name in links}
    for joint in urdf.findall("joint"):
        children[joint.find("parent").get("link")].append(joint)

    root = ET.Element("mujoco", model="tiangong3")
    ET.SubElement(root, "compiler", angle="radian", meshdir="meshes/", autolimits="true")
    asset = ET.SubElement(root, "asset")
    world = ET.SubElement(root, "worldbody")

    def add(parent, name, joint=None):
        body = ET.SubElement(parent, "body", name=name)
        if joint is None:
            body.set("pos", "0 0 1")
            ET.SubElement(body, "freejoint", name="floating_base_joint")
        else:
            p, r = pose(joint)
            body.attrib.update(pos=fmt(p), quat=fmt(r.as_quat(scalar_first=True)))
            limits = joint.find("limit")
            ET.SubElement(body, "joint", name=joint.get("name"), axis=joint.find("axis").get("xyz"),
                          range=f"{limits.get('lower')} {limits.get('upper')}")
        parts = [(links[name], np.zeros(3), Rotation.identity())]
        for child in children[name]:
            if child.get("type") == "fixed":
                leaf = child.find("child").get("link")
                if children[leaf]:
                    raise ValueError(f"{leaf} is not a fixed leaf")
                parts.append((links[leaf], *pose(child)))
        ET.SubElement(body, "inertial", **inertia(parts))
        for link, p, r in parts:
            visual = link.find("visual")
            v, q = pose(visual)
            mesh = link.get("name")
            file = Path(visual.find("geometry/mesh").get("filename")).name
            ET.SubElement(asset, "mesh", name=mesh, file=file)
            ET.SubElement(body, "geom", type="mesh", mesh=mesh, group="2", contype="0", conaffinity="0",
                          pos=fmt(p + r.apply(v)), quat=fmt((r * q).as_quat(scalar_first=True)),
                          rgba=visual.find("material/color").get("rgba"))
        # build_colliders replaces this geom and takes its contact and display attributes.
        ET.SubElement(body, "geom", type="mesh", mesh=name, group="3", rgba=".2 .6 .2 .3")
        for child in children[name]:
            if child.get("type") == "revolute":
                add(body, child.find("child").get("link"), child)

    add(world, "pelvis")
    ET.indent(root)
    return ET.tostring(root, encoding="unicode") + "\n"


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("asset_dir", type=Path)
    args = ap.parse_args()
    urdf = ET.parse(args.asset_dir / "urdf/tiangong3.urdf").getroot()
    (args.asset_dir / "tiangong3_retarget.xml").write_text(build(urdf))


if __name__ == "__main__":
    main()
