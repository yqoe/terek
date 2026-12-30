"""Model tree, spatial transformations, validation and MJCF serialization."""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any
from xml.etree import ElementTree as ET

from .syntax import TerekCompileError, Token
from .values import Handle, Interval, format_value, number


@dataclass
class Element:
    tag: str
    attrs: dict[str, Any] = field(default_factory=dict)
    children: list[Element] = field(default_factory=list)
    token: Token | None = None
    # Mount handles share these poses. They participate in mirrors but emit no XML.
    mounts: list[dict] = field(default_factory=list)

    unsupported: Token | None = None
    half_open: bool = False
    reflected_y: bool = False

    def add(self, tag, attrs=None, token=None):
        child = Element(tag, attrs or {}, token=token)
        self.children.append(child)
        return child

    def walk(self):
        yield self
        for child in self.children:
            yield from child.walk()

    def fail(self, message):
        if self.token:
            raise self.token.error(message)
        raise TerekCompileError(message)


def mirror(root, axis):
    if axis not in ("x", "y", "z"):
        root.fail(f"invalid mirror axis '{axis}'")
    index = "xyz".index(axis)
    for element in root.walk():
        if axis == "y":
            element.reflected_y = not element.reflected_y
        for attrs in [element.attrs, *element.mounts]:
            for key in ("pos", "axis", "euler", "quat", "dir"):
                if key not in attrs:
                    continue
                values = vector_values(attrs[key])
                # Axial vectors transform with the opposite sign to polar vectors.
                axial = key in ("euler", "quat") or (
                    key == "axis" and attrs.get("type", "hinge") == "hinge"
                )
                start = 1 if key == "quat" else 0
                for i in range(3):
                    if (i == index) != axial:
                        values[start + i] *= -1
                attrs[key] = values


def offset(element, transform):
    for key in ("pos", "euler"):
        if key in transform:
            base = element.attrs.get(key, [0, 0, 0])
            element.attrs[key] = [a + b for a, b in zip(base, transform[key])]
    if "quat" in transform:
        element.attrs.pop("euler", None)
        element.attrs["quat"] = transform["quat"]


# Keep the input order within each group, especially joints, controls and sensors.
BODY_ORDER = ("inertial", "joint", "freejoint", "light", "camera", "geom", "site", "body")
SECTION_ORDER = ("compiler", "option", "visual", "default", "asset", "worldbody",
                 "contact", "equality", "tendon", "actuator", "sensor")
ATTR_ORDER = {
    "body": "name childclass pos euler quat mocap gravcomp",
    "joint": "name type class pos axis limited range damping stiffness armature frictionloss",
    "geom": "name class type size mesh pos euler quat material rgba mass density friction contype conaffinity",
    "site": "name type pos euler quat size rgba",
    "pair": "geom1 geom2 friction",
    "light": "name", "camera": "name",
}


def xml_element(element, parent=""):
    tag = element.tag
    if parent == "actuator":
        order = "name class joint tendon gear kp kv"
    elif parent in ("sensor", "tendon", "equality"):
        order = "name"
    elif parent == "default":
        order = ""
    else:
        order = ATTR_ORDER.get(tag, "")
    attrs = element.attrs
    keys = [key for key in order.split() if key in attrs]
    rest = [key for key in attrs if key not in keys]
    keys.extend(rest if parent == "actuator" else sorted(rest))
    result = ET.Element(tag, {k: format_value(attrs[k]) for k in keys})
    for child in element.children:
        result.append(xml_element(child, tag))
    return result


def vector_values(value):
    if isinstance(value, str):
        return [float(x) for x in value.split()]
    if isinstance(value, Interval):
        value = [value.low, value.high]
    if not isinstance(value, (list, tuple)):
        value = [value]
    return [number(x) for x in value]


def ref(value):
    return value.name if isinstance(value, Handle) else str(value)


class Model:
    def __init__(self):
        self.name = "terek_model"
        self.sections = {tag: Element(tag) for tag in SECTION_ORDER}
        self.sections["compiler"].attrs.update(angle="radian", coordinate="local")
        self.world = self.sections["worldbody"]
        self.warnings = []
        self.source_map = []

    def record(self, tag, name, token, prefix):
        if name:
            self.source_map.append(dict(
                mjcf_tag=tag, mjcf_name=name, file=str(token.path), line=token.line,
                col=token.col, scope_path=prefix,
            ))

    def validate(self):
        # Collect all names before resolving forward references between sections.
        names = {}

        def register(kind, elem):
            name = elem.attrs.get("name")
            if not name:
                return
            seen = names.setdefault(kind, set())
            if name in seen:
                elem.fail(f"duplicate {kind} name '{name}' (use .prefix() on repeated components)")
            seen.add(name)

        def check_range(elem, key):
            if key in elem.attrs:
                ends = vector_values(elem.attrs[key])
                if len(ends) != 2 or ends[0] >= ends[1]:
                    elem.fail(f"invalid {key} for {elem.tag} '{elem.attrs.get('name', '')}': "
                              "min must be less than max")

        option = self.sections["option"]
        if float(format_value(option.attrs.get("timestep", 1))) <= 0:
            option.fail("option timestep must be positive")
        for asset in self.sections["asset"].children:
            register(asset.tag, asset)
        for elem in self.world.walk():
            attrs = elem.attrs
            if elem.tag in ("worldbody", "body"):
                elem.children.sort(key=lambda e: BODY_ORDER.index(e.tag)
                                   if e.tag in BODY_ORDER else len(BODY_ORDER))
            register("joint" if elem.tag == "freejoint" else elem.tag, elem)
            if elem.tag == "joint":
                check_range(elem, "range")
                if "axis" in attrs and not any(vector_values(attrs["axis"])):
                    elem.fail("zero-length joint axis")
            if elem.tag == "geom":
                if attrs.get("type") not in ("mesh", "plane") and "size" in attrs:
                    if any(v <= 0 for v in vector_values(attrs["size"])):
                        elem.fail("geom has non-positive dimension")
                for key in ("mass", "density"):
                    if key in attrs and float(format_value(attrs[key])) <= 0:
                        elem.fail(f"geom {key} must be positive")
        for kind in ("actuator", "tendon", "sensor"):
            for elem in self.sections[kind].children:
                register(kind, elem)
                if kind == "actuator":
                    check_range(elem, "ctrlrange")
        for kind in ("actuator", "sensor", "tendon", "contact", "equality"):
            for elem in self.sections[kind].walk():
                for key, val in elem.attrs.items():
                    target = key.rstrip("12")
                    if target in ("body", "site", "joint", "geom", "actuator", "tendon"):
                        if ref(val) not in names.get(target, set()):
                            elem.fail(f"{kind} references unknown {target} '{ref(val)}'")

    def manifest(self):
        def names(tags):
            return [e.attrs["name"] for e in self.world.walk()
                    if e.tag in tags and "name" in e.attrs]

        def entries(kind, index_key, targets):
            for i, e in enumerate(self.sections[kind].children):
                target = next((ref(e.attrs[k]) for k in targets if k in e.attrs), "")
                item = {index_key: i, "name": e.attrs.get("name", ""),
                        "kind": e.tag, "target": target}
                if kind == "actuator":
                    ctrl = e.attrs.get("ctrlrange")
                    item["ctrl_range"] = vector_values(format_value(ctrl)) if ctrl is not None else None
                yield item

        return dict(
            model=self.name, bodies=names({"body"}), joints=names({"freejoint", "joint"}),
            actuators=list(entries("actuator", "ctrl_index", ("joint", "tendon"))),
            sensors=list(entries("sensor", "sensor_index",
                                 ("joint", "site", "body", "actuator", "objname"))),
        )

    def xml(self):
        root = ET.Element("mujoco", model=self.name)
        for tag, section in self.sections.items():
            if section.attrs or section.children or tag == "worldbody":
                root.append(xml_element(section))
        ET.indent(root, space="  ")
        for previous, child in zip(root, list(root)[1:]):
            if child.tag not in ("option", "visual"):
                previous.tail = "\n\n  "
        return ET.tostring(root, encoding="unicode").replace(" />", "/>") + "\n"
