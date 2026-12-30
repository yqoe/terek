"""Expand Terek declarations into a model, lifting controls and sensors in order."""
from __future__ import annotations

from collections import defaultdict
from contextlib import contextmanager
from dataclasses import dataclass, field
from typing import Any

from . import importers
from .exact import Exact
from .model import Element, Model, mirror, offset, ref, vector_values
from .runtime import Runtime, located
from .syntax import TerekCompileError, Token
from .values import Handle, Interval, Tag, format_value, number, vector


@dataclass
class CompileResult:
    xml: str
    source_map: list[dict[str, Any]]
    manifest: dict[str, Any]
    dependencies: list[str]
    warnings: list[str] = field(default_factory=list)
    unchecked_claims: int = 0


@dataclass
class Modifier:
    token: Token
    name: str
    pos: list
    named: dict

    def first(self, default=None):
        return self.pos[0] if self.pos else next(iter(self.named.values()), default)

    def xyz(self, unit):
        if self.pos:
            return vector(self.pos[0] if len(self.pos) == 1 else self.pos, 3, unit)
        if self.named.keys() - set("xyz"):
            raise self.token.error("expected x, y or z")
        return [number(self.named.get(k, 0), unit) for k in "xyz"]


GEOMETRY_KEYS = {"pos", "axis", "range", "limited", "ref", "size", "type", "fromto",
                 "quat", "euler", "axisangle", "xyaxes", "zaxis", "class", "childclass", "name"}
GEOMS = {"Box", "Sphere", "Cylinder", "Capsule", "Plane", "Mesh", "Ground"}
JOINTS = {"HingeJoint": "hinge", "SlideJoint": "slide", "BallJoint": "ball", "FreeJoint": "free"}
CONTROLS = {"motor": "motor", "positionControl": "position", "velocityControl": "velocity"}
JOINT_SENSORS = {
    "encoder": [("jointpos", "pos"), ("jointvel", "vel")],
    "posSensor": [("jointpos", "pos")], "velSensor": [("jointvel", "vel")],
    "actuatorForceSensor": [("actuatorfrc", "frc")],
}
SITE_SENSORS = {
    "imu": [("gyro", "gyro"), ("accelerometer", "accel")],
    "touchSensor": [("touch", "touch")], "forceSensor": [("force", "force")],
    "torqueSensor": [("torque", "torque")],
}
SECTIONS = {"Asset", "World", "Contacts", "Equality", "Actuators", "Sensors", "Tendons"}
EQUALITIES = {"Weld": "weld", "Connect": "connect", "JointEquality": "joint"}


def spatial(mods):
    attrs = {}
    for m in mods:
        with located(m.token):
            if m.name == "at":
                attrs["pos"] = m.xyz("Length")
            elif m.name in ("rotate", "euler"):
                attrs["euler"] = m.xyz("Angle")
            elif m.name == "quat":
                attrs["quat"] = vector(m.first(), 4)
    return attrs


def attributes(mods, allowed=None):
    attrs = {}
    for m in mods:
        if m.name == "raw":
            attrs.update(m.named)
        elif m.name in ("at", "rotate", "euler", "quat"):
            attrs.update(spatial([m]))
        elif m.name in ("prefix", "mirrored", "mountedAt", "tag", "name", "checkerboard"):
            continue
        elif m.name == "style":
            attrs["class"] = m.first()
        elif m.name in ("color", "rgba"):
            attrs["rgba"] = vector(m.first(), 4)
        elif m.name == "mass":
            attrs["mass"] = number(m.first(), "Mass")
        elif allowed is None or m.name in allowed:
            attrs[m.name] = m.first(True)
        else:
            raise m.token.error(f"unknown modifier '.{m.name}'")
    return attrs


def axis(value):
    if isinstance(value, str) and value in ("x", "y", "z"):
        return [int(v == value) for v in "xyz"]
    return vector(value, 3)


class Compiler(Runtime):
    def __init__(self, params=None):
        super().__init__(params)
        self.model = Model()
        self.parent = self.model.world
        self.prefix = ""
        self.handles = []
        self.tags = defaultdict(list)
        self.contacts = []
        self.auto_id = 0
        self.claims = []
        self.parameters = {}

    def compile(self, path, text=None):
        try:
            self.source(path, text)
            self.expand_contacts()
            self.model.validate()
            return CompileResult(
                self.model.xml(), self.model.source_map, self.model.manifest(),
                list(self.dependencies), self.model.warnings, len(self.claims),
            )
        except (ValueError, TypeError, ArithmeticError, RecursionError) as e:
            raise TerekCompileError(f"{path}: {e}") from e

    def scoped(self, name):
        return "_".join(filter(None, (self.prefix, name)))

    def auto(self, stem):
        self.auto_id += 1
        return f"{stem}_{self.auto_id}"

    def record(self, tag, name, token):
        self.model.record(tag, name, token, self.prefix)

    def register(self, local, handle):
        if local and self.handles:
            self.handles[-1].children[local] = handle
            # Allow both leg.hip.knee and leg.knee for component-local names.
            for outer in reversed(self.handles):
                if outer.kind == "component":
                    outer.children[local] = handle
                    break
        return handle

    @contextmanager
    def inside(self, element, handle, bindings=None):
        previous = self.parent
        self.parent = element
        self.handles.append(handle)
        try:
            with self.scope(bindings):
                yield
        finally:
            self.handles.pop()
            self.parent = previous

    def modifiers(self, calls):
        return [Modifier(c.token, c.name, *self.arguments(c.args)) for c in calls]

    def style(self, name, modifiers, token):
        default = self.model.sections["default"].add("default", {"class": name}, token)
        groups = defaultdict(list)
        for m in self.modifiers(modifiers):
            group = "geom"
            if m.name in ("damping", "stiffness", "armature", "frictionloss"):
                group = "joint"
            elif m.name == "gear":
                group = "motor"
            elif m.name == "kp":
                group = "position"
            groups[group].append(m)
        for tag, mods in groups.items():
            default.add(tag, attributes(mods), token)

    def node(self, call):
        with located(call.token):
            if call.name == "Verify":
                from .claims import collect
                self.claims.extend(collect(self, call))
                return None
            pos, named = self.arguments(call.args)
            mods = self.modifiers(call.modifiers)
            old_prefix = self.prefix
            for mod in mods:
                if mod.name == "prefix":
                    self.prefix = self.scoped("_".join(map(format_value, mod.pos)))
            try:
                handle = self.build(call, pos, named, mods)
                if handle and handle.element is not None:
                    for m in mods:
                        if m.name == "raw" and m.named.keys() & GEOMETRY_KEYS:
                            handle.element.unsupported = m.token
                        if m.name == "range" and isinstance(m.first(), Interval):
                            handle.element.half_open = not m.first().inclusive
                return handle
            finally:
                self.prefix = old_prefix

    def attach(self, roots, mods, transform=True):
        target = self.parent
        pose = spatial(mods) if transform else {}
        mount_pose = {}
        mirror_axis = None
        for m in mods:
            if m.name == "mountedAt":
                mount = m.first()
                if not isinstance(mount, Handle) or mount.kind != "mount":
                    raise m.token.error("mountedAt expects a Mount handle")
                target, mount_pose = mount.mount
            elif m.name == "mirrored":
                mirror_axis = m.first("y")
        for root in roots:
            offset(root, pose)
            if mirror_axis is not None:
                mirror(root, mirror_axis)
            if mount_pose:
                offset(root, mount_pose)
            target.children.append(root)

    def build(self, call, pos, named, mods):
        kind, token = call.name, call.token
        options = {m.name: m.first() for m in mods}
        local = options.get("name", named.get("name", pos[0] if pos and isinstance(pos[0], str) else None))
        if kind in self.components:
            declaration = self.components[kind]
            handle = Handle("component", self.scoped(kind.lower()))
            group = Element("group")
            with self.inside(group, handle, self.bind(declaration, pos, named)):
                self.execute(declaration.args[3])
            if "style" in options:
                for child in group.children:
                    if child.tag == "body":
                        child.attrs.setdefault("childclass", options["style"])
            self.attach(group.children, mods)
            return handle
        if kind == "Model":
            if local:
                self.model.name = local
            with self.scope():
                self.execute(call.body)
        elif kind in SECTIONS:
            # Sections share a model scope so later declarations can use World handles.
            self.execute(call.body)
        elif kind in ("Compiler", "Visual", "Option"):
            self.configure(kind, named, mods, token)
        elif kind == "Body":
            local = local or "body"
            name = self.scoped(local)
            attrs = attributes(mods, {"mocap", "gravcomp"})
            if "class" in attrs:
                attrs["childclass"] = attrs.pop("class")
            element = Element("body", dict(attrs, name=name), token=token)
            handle = self.register(local, Handle("body", name, element=element))
            self.record("body", name, token)
            self.tag(element, mods)
            with self.inside(element, handle):
                self.execute(call.body)
            self.attach([element], mods, transform=False)
            return handle
        elif kind == "Mount":
            if self.parent.tag != "body":
                raise token.error("Mount must be declared inside a Body")
            local = local or "mount"
            pose = spatial(mods)
            self.parent.mounts.append(pose)
            handle = Handle("mount", self.scoped(local), mount=(self.parent, pose))
            return self.register(local, handle)
        elif kind in ("ImportMJCF", "ImportURDF"):
            path = self.dependency(token.path.parent / pos[0])
            prefix = (self.prefix + "_" if self.prefix else "") + named.get("prefix", "")
            load = importers.mjcf if kind == "ImportMJCF" else importers.urdf
            roots = load(self.model, path, prefix, token, self.dependency)
            for root in roots:
                root.unsupported = token
                self.record(root.tag, root.attrs.get("name"), token)
            self.attach(roots, mods)
        elif kind in GEOMS:
            return self.geom(kind, local, pos, named, mods, token)
        elif kind in JOINTS:
            return self.joint(JOINTS[kind], local, named, mods, token)
        elif kind == "Site":
            local = local or "site"
            name = self.scoped(local)
            attrs = attributes([m for m in mods if m.name not in SITE_SENSORS], {"size", "type"})
            site = self.parent.add("site", dict(attrs, name=name), token)
            for m in mods:
                if m.name in SITE_SENSORS:
                    self.sensors(m, SITE_SENSORS[m.name], "site", name)
            self.record("site", name, token)
            return self.register(local, Handle("site", name, element=site))
        elif kind in ("Light", "Camera", "Texture", "Material"):
            tag = kind.lower()
            attrs = {**named, **attributes(mods)}
            if local:
                attrs["name"] = self.scoped(local)
            if kind in ("Texture", "Material"):
                if "file" in attrs:
                    attrs["file"] = str(self.dependency(token.path.parent / attrs["file"]))
                self.model.sections["asset"].add(tag, attrs, token)
                self.record(tag, attrs.get("name"), token)
            else:
                self.parent.add(tag, attrs, token)
        elif kind in ("ContactPair", "ExcludeContact"):
            if len(pos) < 2:
                raise token.error(f"{kind} expects two targets")
            self.contacts.append((kind, pos, {**named, **attributes(mods)}, token))
        elif kind in EQUALITIES:
            tag = EQUALITIES[kind]
            attrs = {**named, **attributes(mods)}
            key = "joint" if tag == "joint" else "body"
            for i, val in enumerate(pos, 1):
                attrs[key + str(i)] = ref(val)
            self.model.sections["equality"].add(tag, attrs, token)
        elif kind in ("Tendon", "FixedTendon"):
            name = self.scoped(local or self.auto("tendon"))
            tag = "fixed" if kind == "FixedTendon" else "spatial"
            attrs = {**named, **attributes(mods), "name": name}
            tendon = self.model.sections["tendon"].add(tag, attrs, token)
            for item in pos[1 if local else 0:]:
                if tag == "fixed":
                    tendon.add("joint", dict(joint=ref(item), coef=1), token)
                else:
                    tendon.add("site", dict(site=ref(item)), token)
            self.record("tendon", name, token)
            return Handle("tendon", name)
        elif kind in ("Motor", "PositionControl", "VelocityControl"):
            tag = CONTROLS[kind[0].lower() + kind[1:]]
            attrs = {**named, **attributes(mods)}
            if pos:
                attrs.setdefault("joint", pos[0])
            if "name" in attrs:
                attrs["name"] = self.scoped(attrs["name"])
            self.actuator(tag, attrs, token)
        else:
            raise token.error(f"unknown node or component '{kind}'")

    def configure(self, kind, named, mods, token):
        section = self.model.sections[kind.lower()]
        section.token = token
        attrs = dict(named)
        for m in mods:
            if m.name == "raw":
                attrs.update(m.named)
            else:
                attrs[m.name] = m.first()
        if kind == "Option":
            if attrs.get("integrator") == "implicitFast":
                attrs["integrator"] = "implicitfast"
            if "timestep" in attrs:
                attrs["timestep"] = number(attrs["timestep"], "Time")
        if kind == "Visual":
            for key, value in attrs.items():
                if key in ("ambient", "diffuse", "specular"):
                    tag = "headlight"
                elif key == "shadowSize":
                    tag, key = "quality", "shadowsize"
                else:
                    tag = "global"
                group = next((c for c in section.children if c.tag == tag), None)
                if group is None:
                    group = section.add(tag)
                group.attrs[key] = value
        else:
            section.attrs.update(attrs)

    def tag(self, elem, mods):
        for m in mods:
            if m.name == "tag":
                self.tags[elem.tag, m.first()].append(elem.attrs["name"])

    def expand_contacts(self):
        for kind, pos, attrs, token in self.contacts:
            pair = kind == "ContactPair"
            key = "geom" if pair else "body"

            def targets(value):
                if not isinstance(value, Tag):
                    return [ref(value)]
                matches = self.tags[key, value.name]
                if not matches:
                    raise token.error(f"{kind} tag '{value.name}' matched no {key}s")
                return matches

            left, right = targets(pos[0]), targets(pos[1])
            for a in left:
                for b in right:
                    if a != b:
                        values = {key + "1": a, key + "2": b, **attrs}
                        self.model.sections["contact"].add("pair" if pair else "exclude", values, token)

    def checkerboard(self):
        assets = self.model.sections["asset"]
        tex, mat = "terek_checker_tex", "terek_checker_mat"
        if not any(e.attrs.get("name") == tex for e in assets.children):
            assets.add("texture", dict(name=tex, type="2d", builtin="checker", width=512,
                                       height=512, rgb1="0.22 0.25 0.30", rgb2="0.32 0.36 0.42"))
            assets.add("material", dict(name=mat, texture=tex, texuniform=True,
                                        texrepeat=[2, 2], reflectance="0.1"))
        return mat

    def geom(self, kind, local, pos, named, mods, token):
        attrs = attributes(mods, {"material", "density", "friction", "contype", "conaffinity"})
        attrs["type"] = kind.lower()
        if kind == "Box":
            dims = named.get("size", pos[-1] if pos else None)
            attrs["size"] = [n / Exact(2, 2) for n in vector(dims, 3, "Length")]
        elif kind in ("Cylinder", "Capsule"):
            attrs["size"] = [number(named["radius"], "Length"), number(named["length"], "Length") / Exact(2, 2)]
        elif kind == "Sphere":
            radius = named.get("radius", pos[-1] if pos else None)
            attrs["size"] = number(radius, "Length")
        elif kind in ("Plane", "Ground"):
            attrs.update(type="plane", size=named.get("size", [0, 0, .05]))
            if kind == "Ground":
                local = local or "ground"
                attrs.setdefault("pos", [0, 0, 0])
                if any(m.name == "checkerboard" for m in mods):
                    attrs.setdefault("material", self.checkerboard())
        elif kind == "Mesh":
            path = self.dependency(token.path.parent / pos[0])
            asset = named.get("name", path.stem)
            if local == pos[0]:
                local = None
            assets = self.model.sections["asset"]
            if not any(e.tag == "mesh" and e.attrs.get("name") == asset for e in assets.children):
                data = dict(name=asset, file=str(path))
                if "scale" in named:
                    data["scale"] = named["scale"]
                assets.add("mesh", data, token)
                self.record("mesh", asset, token)
                if not path.is_file():
                    self.model.warnings.append(f"mesh file not found: '{path}'")
            attrs["mesh"] = asset
        if not local and any(m.name == "tag" for m in mods):
            local = self.auto("geom")
        if local:
            attrs["name"] = self.scoped(local)
        elem = self.parent.add("geom", attrs, token)
        self.tag(elem, mods)
        if local:
            self.record("geom", attrs["name"], token)
            return self.register(local, Handle("geom", attrs["name"], element=elem))

    def joint(self, kind, local, named, mods, token):
        if self.parent.tag != "body":
            raise token.error("joint must be declared inside a Body")
        local = local or ("root" if kind == "free" else "joint")
        name = self.parent.attrs["name"] + "_" + local
        ordinary = [m for m in mods if m.name not in CONTROLS and m.name not in JOINT_SENSORS]
        attrs = attributes(ordinary, {"axis", "range", "damping", "stiffness", "armature", "frictionloss"})
        attrs["name"] = name
        if kind != "free":
            attrs["type"] = kind
        if "axis" in named or "axis" in attrs:
            attrs["axis"] = axis(attrs.get("axis", named.get("axis")))
        if "range" in attrs:
            limits = attrs["range"]
            unit = "Length" if kind == "slide" else "Angle"
            if isinstance(limits, Interval):
                limits = [limits.low, limits.high]
            attrs["range"] = vector(limits, 2, unit)
            attrs.setdefault("limited", True)
        joint = self.parent.add("freejoint" if kind == "free" else "joint", attrs, token)
        control = None
        for m in mods:
            if m.name in CONTROLS:
                args = dict(m.named, joint=name)
                if m.pos and m.name == "motor":
                    args.setdefault("gear", m.pos[0])
                control = self.actuator(CONTROLS[m.name], args, m.token)
        for m in mods:
            if m.name in JOINT_SENSORS:
                self.sensors(m, JOINT_SENSORS[m.name], "joint", name, control)
        self.record("joint", name, token)
        return self.register(local, Handle("joint", name, element=joint))

    def actuator(self, tag, attrs, token):
        target = attrs.get("joint", attrs.get("tendon"))
        if target is None:
            raise token.error("actuator requires a joint or tendon")
        name = attrs.setdefault("name", ref(target) + "_" + tag)
        if "style" in attrs:
            attrs["class"] = attrs.pop("style")
        for kind in ("ctrl", "force"):
            key = kind + "range"
            if kind + "Range" in attrs:
                attrs[key] = attrs.pop(kind + "Range")
            if key in attrs:
                limits = attrs.pop(key)
                attrs.setdefault(kind + "limited", True)
                attrs[key] = vector_values(limits)
        self.model.sections["actuator"].add(tag, attrs, token)
        self.record(tag, name, token)
        return name

    def sensors(self, mod, specs, key, target, control=None):
        for tag, suffix in specs:
            name = target + "_" + suffix
            if len(specs) == 1:
                name = mod.named.get("name", name)
            attrs = {"name": name, key: target}
            if tag == "actuatorfrc":
                attrs = dict(name=name, actuator=mod.named.get("actuator", control or target + "_motor"))
            self.model.sections["sensor"].add(tag, attrs, mod.token)
            self.record(tag, name, mod.token)
