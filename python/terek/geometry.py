"""Select supported geometric reductions from the finalized model, never from names."""
from __future__ import annotations

from dataclasses import dataclass
from fractions import Fraction as F

from .exact import Exact
from .values import Quantity


class Unsupported(Exception):
    pass


def exact(value, angle=False):
    if isinstance(value, Quantity):
        value = value.value
    if type(value) is int:
        if not angle or value == 0:
            return F(value)
    if isinstance(value, Exact) and (not value.coeff or value.power == int(angle)):
        return value.coeff
    raise Unsupported("requires exact rational SI values and angles in rational multiples of π")


def location(token):
    return f"{token.path}:{token.line}:{token.col}"


def reject(element, message):
    token = element.unsupported or element.token
    raise Unsupported(f"{location(token)}: {message}" if token else message)


def xyz(element, key="pos"):
    try:
        return tuple(exact(x) for x in element.attrs.get(key, (0, 0, 0)))
    except Unsupported as exc:
        reject(element, str(exc))


def joints(body):
    return [c for c in body.children if c.tag in ("joint", "freejoint")]


COSINES = {F(0): F(1), F(1, 3): F(1, 2), F(1, 2): F(0),
           F(2, 3): F(-1, 2), F(1): F(-1)}


@dataclass
class Metric:
    kind: str
    constants: tuple
    variables: tuple
    flip: bool = False

    def square_and_radii(self, pose):
        if self.kind == "leg":
            a, b = self.constants
            q = abs(pose[self.variables[1]])
            if q not in COSINES:
                return None
            return a*a + b*b + 2*a*b*COSINES[q], F(0)
        if self.kind == "slide":
            x, y, direction, r, s = self.constants
            return (x + direction * pose[self.variables[0]] - y)**2, r+s
        x, y, z, u, v, w, r, s = self.constants
        return (x-u)**2 + (y-v)**2 + (z-w)**2, r+s


class Geometry:
    def __init__(self, model):
        self.model = model
        self.parent = {id(c): p for p in model.world.walk() for c in p.children}

    def check(self, e):
        if e.unsupported:
            reject(e, "raw geometry override or imported transform")
        if e.attrs.keys() & {"euler", "quat", "axisangle", "xyaxes", "zaxis", "fromto", "ref"}:
            reject(e, "unsupported orientation, reference angle or endpoint override")
        if "class" in e.attrs or self.has_default(e):
            # Ignore styles that affect only rendering or physical material.
            for entry in self.model.sections["default"].walk():
                if entry.attrs.keys() & {"axis", "ref", "pos", "size", "range", "type",
                                         "quat", "euler", "fromto", "axisangle", "limited"}:
                    reject(entry, "geometry-changing default")

    def has_default(self, e):
        # An imported default without a named class applies to the entire model.
        if any("class" not in entry.attrs for entry in self.model.sections["default"].children):
            return True
        while e is not None:
            if "childclass" in e.attrs:
                return True
            e = self.frame(e)
        return False

    def frame(self, e):
        return self.parent.get(id(e))

    def normalized(self, claim):
        used = set()
        for handle in [d.joint for d in claim.domains] + [
            h for p in claim.predicates for h in (p.left, p.right)
        ]:
            node = handle.element
            while node is not None:
                used.add(id(node))
                node = self.frame(node)
        rows = []
        for e in self.model.world.walk():
            if id(e) not in used:
                continue
            parent = self.frame(e)
            row = {"kind": e.tag, "id": e.attrs.get("name", e.tag),
                   "parent": parent.attrs.get("name", parent.tag) if parent else None,
                   "mirror_y": e.reflected_y,
                   "source": location(e.token) if e.token else None}
            for key in ("axis", "pos", "type", "size", "range", "ref", "euler", "quat"):
                if key in e.attrs:
                    row[key] = describe(e.attrs[key])
            rows.append(row)
        return rows

    def metric(self, pred, bound):
        a, b = pred.left.element, pred.right.element
        compiler = self.model.sections["compiler"]
        if compiler.attrs.get("angle") != "radian" or compiler.attrs.get("coordinate") != "local":
            reject(compiler, "unsupported compiler frame or unit convention")
        self.check(a)
        self.check(b)
        if pred.kind == "distance" and {a.tag, b.tag} == {"body", "site"}:
            hip, site = (a, b) if a.tag == "body" else (b, a)
            knee = self.frame(site)
            if not knee or self.frame(knee) is not hip:
                reject(site, "expected site in a direct child of the reference body")
            self.check(knee)
            coords = []
            for body in (hip, knee):
                js = joints(body)
                if len(js) != 1:
                    reject(body, "expected exactly one hinge")
                joint = js[0]
                self.check(joint)
                if (joint.attrs.get("type") != "hinge" or xyz(joint, "axis") != (0, 1, 0)
                        or xyz(joint) != (0, 0, 0)):
                    reject(joint, "expected a +Y hinge with pivot and reference at zero")
                coords.append(joint.attrs["name"])
            links = []
            for elem in (knee, site):
                x, y, z = xyz(elem)
                if x or y or z >= 0:
                    reject(elem, "link offset must be on the negative local Z axis")
                links.append(-z)
            result = Metric("leg", tuple(links), tuple(coords), hip.reflected_y)
        elif a.tag == b.tag == "geom" and a.attrs.get("type") == b.attrs.get("type") == "sphere":
            if self.frame(b) is not self.frame(a) and self.frame(self.frame(b)) is self.frame(a):
                a, b = b, a
            pa, pb = self.frame(a), self.frame(b)
            r, s = (exact(a.attrs["size"]), exact(b.attrs["size"])) if pred.kind == "clearance" else (F(0), F(0))
            if pa is pb:
                result = Metric("static", (*xyz(a), *xyz(b), r, s), ())
            elif self.frame(pa) is pb:
                self.check(pa)
                js = joints(pa)
                if len(js) != 1 or js[0].attrs.get("type") != "slide":
                    reject(pa, "requires a single slide joint relative to the other sphere's frame")
                joint = js[0]
                self.check(joint)
                direction, dy, dz = xyz(joint, "axis")
                if (abs(direction) != 1 or dy or dz or any(xyz(joint)) or
                        any(any(xyz(e)[1:]) for e in (a, b, pa))):
                    reject(joint, "requires a coaxial X slide with zero pivot and reference")
                result = Metric("slide", (xyz(pa)[0] + xyz(a)[0], xyz(b)[0], direction, r, s),
                                (joint.attrs["name"],))
            else:
                reject(a, "unsupported relative sphere frames or unbound free motion")
        else:
            reject(a, "supported pairs are two spheres or a two-hinge body and foot site")
        missing = set(result.variables) - bound
        if missing:
            raise Unsupported("unbound coordinate: " + ", ".join(sorted(missing)))
        return result


def describe(v):
    if isinstance(v, (list, tuple)):
        return [describe(item) for item in v]
    if isinstance(v, Quantity):
        return {"dimension": v.dimension, "value": describe(v.value)}
    if isinstance(v, Exact):
        if v.power == 1:
            return f"{v.coeff}*pi"
        return str(v.coeff) + (f"*pi^{v.power}" if v.power else "")
    if type(v) is float:
        return {"approximate": v}
    if isinstance(v, (str, int, bool)):
        return v
    return str(v)
