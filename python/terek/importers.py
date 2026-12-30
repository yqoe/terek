"""Translate MJCF sections and URDF link trees into Terek model elements."""
from __future__ import annotations

from xml.etree import ElementTree as ET

from .model import Element, vector_values


REFERENCES = {
    "name", "body", "body1", "body2", "joint", "joint1", "joint2", "geom", "geom1",
    "geom2", "site", "site1", "site2", "refsite", "sidesite", "tendon", "tendon1",
    "tendon2", "actuator", "mesh", "texture", "material", "objname", "refname",
    "target", "class", "childclass", "camera", "hfield",
}


def read_xml(path, root_name, token):
    try:
        root = ET.parse(path).getroot()
    except ET.ParseError as e:
        raise token.error(f"invalid XML in {path}: {e}") from e
    if root.tag != root_name:
        raise token.error(f"{path} is missing root <{root_name}> element")
    return root


def mjcf(model, path, prefix, token, dependency):
    root = read_xml(path, "mujoco", token)
    options = root.find("compiler")
    directories = options.attrib if options is not None else {}

    def convert(node, parent):
        attrs = {}
        for key, value in node.attrib.items():
            if key == "file":
                folder = directories.get(node.tag + "dir", directories.get("assetdir", ""))
                value = str(dependency(path.parent / folder / value))
            elif key in REFERENCES:
                value = prefix + value
            elif key in ("pos", "axis", "quat", "euler", "dir") and parent in ("body", "worldbody"):
                value = vector_values(value)
            attrs[key] = value
        if parent == "actuator":
            # Preserve explicit flags (including false/auto) exactly once.
            for kind in ("ctrl", "force"):
                limit = kind + "limited"
                if kind + "range" in attrs:
                    explicit = attrs.pop(limit, None)
                    attrs[limit] = explicit if explicit is not None else "true"
        return Element(node.tag, attrs, [convert(c, node.tag) for c in node], token)

    bodies = []
    for section in root:
        if section.tag in ("asset", "actuator", "sensor", "contact", "equality", "tendon", "default"):
            model.sections[section.tag].children.extend(convert(c, section.tag) for c in section)
        elif section.tag == "worldbody":
            bodies.extend(convert(c, section.tag) for c in section)
    return bodies


def urdf(model, path, prefix, token, dependency):
    root = read_xml(path, "robot", token)
    links = {link.attrib["name"]: link for link in root.findall("link")}
    edges, incoming = {}, set()
    for joint in root.findall("joint"):
        parent = joint.find("parent")
        child = joint.find("child")
        if parent is None or child is None:
            raise token.error("URDF joint needs a parent and child")
        a, b = parent.get("link"), child.get("link")
        if a not in links or b not in links or b in incoming:
            raise token.error(f"invalid URDF joint {a} -> {b}")
        edges.setdefault(a, []).append((b, joint))
        incoming.add(b)

    def pose(node):
        origin = node.find("origin")
        if origin is None:
            return {}
        return {dst: vector_values(origin.attrib[src])
                for src, dst in (("xyz", "pos"), ("rpy", "euler")) if src in origin.attrib}

    def geometry(item):
        shape = item.find("geometry")
        if shape is None or not len(shape):
            raise token.error("expected URDF geometry")
        geom = shape[0]
        attrs = dict(type=geom.tag, **pose(item))
        if geom.tag == "box":
            attrs["size"] = [n / 2 for n in vector_values(geom.attrib["size"])]
        elif geom.tag in ("cylinder", "capsule"):
            attrs["size"] = [float(geom.attrib["radius"]), float(geom.attrib["length"]) / 2]
        elif geom.tag == "sphere":
            attrs["size"] = float(geom.attrib["radius"])
        elif geom.tag == "mesh":
            assets = model.sections["asset"]
            name = f"{prefix}mesh_{len(assets.children)}"
            file = dependency(path.parent / geom.attrib["filename"])
            assets.add("mesh", dict(name=name, file=str(file), scale=geom.get("scale", "1 1 1")), token)
            attrs["mesh"] = name
        else:
            raise token.error(f"unsupported URDF shape {geom.tag}")
        if item.tag == "visual":
            attrs.update(contype=0, conaffinity=0)
            color = item.find("material/color")
            if color is not None:
                attrs["rgba"] = color.attrib["rgba"]
        return attrs

    seen = set()

    def build(name, joint=None):
        if name in seen:
            raise token.error(f"cycle in URDF at {name}")
        seen.add(name)
        body = Element("body", {"name": prefix + name}, token=token)
        if joint is not None:
            body.attrs.update(pose(joint))
            kind = joint.attrib["type"]
            if kind in ("revolute", "continuous", "prismatic"):
                axis = joint.find("axis")
                attrs = dict(name=prefix + joint.attrib["name"],
                             type="slide" if kind == "prismatic" else "hinge",
                             axis=vector_values(axis.get("xyz", "1 0 0")) if axis is not None else [1, 0, 0])
                limit = joint.find("limit")
                if kind != "continuous" and limit is not None and "lower" in limit.attrib:
                    attrs.update(limited=True, range=[float(limit.attrib[k]) for k in ("lower", "upper")])
                body.add("joint", attrs, token)
            elif kind != "fixed":
                raise token.error(f"unsupported URDF joint type {kind}")
        link = links[name]
        mass = link.find("inertial/mass")
        for i, item in enumerate(link.findall("collision") + link.findall("visual")):
            attrs = geometry(item)
            if i == 0 and mass is not None:
                attrs["mass"] = float(mass.attrib["value"])
            body.add("geom", attrs, token)
        for child, edge in edges.get(name, []):
            body.children.append(build(child, edge))
        return body

    roots = [build(name) for name in links if name not in incoming]
    if len(seen) != len(links) or not roots:
        raise token.error("empty or cyclic URDF link tree")
    return roots
