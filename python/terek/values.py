"""Terek values, dimension checking and reproducible random streams."""
from __future__ import annotations

import math
import operator
from dataclasses import dataclass, field
from typing import Any, Optional

from .exact import Exact, PI

UNITS = {
    "m": ("Length", 1), "cm": ("Length", Exact.literal("0.01")), "mm": ("Length", Exact.literal("0.001")),
    "rad": ("Angle", 1), "deg": ("Angle", PI / 180),
    "kg": ("Mass", 1), "g": ("Mass", Exact.literal("0.001")),
    "s": ("Time", 1), "ms": ("Time", Exact.literal("0.001")),
    "N": ("Force", 1), "Nm": ("Torque", 1),
}
DIMENSIONS = {kind for kind, _ in UNITS.values()}


@dataclass(frozen=True)
class Quantity:
    value: float
    dimension: str


@dataclass(frozen=True)
class Interval:
    low: Any
    high: Any
    inclusive: bool

    def __iter__(self):
        return iter(range(integer(self.low), integer(self.high) + self.inclusive))


@dataclass(frozen=True)
class Tag:
    name: str


@dataclass
class Handle:
    kind: str
    name: str
    children: dict[str, Handle] = field(default_factory=dict)
    mount: Any = None
    element: Any = field(default=None, repr=False, compare=False)


def number(value, expected=None):
    if isinstance(value, Quantity):
        if expected and expected != value.dimension:
            raise ValueError(f"unit mismatch: expected {expected}, got {value.dimension}")
        value = value.value
    if type(value) not in (int, float, Exact) or not math.isfinite(value):
        raise ValueError(f"expected a finite number, got {value!r}")
    return value


def integer(value):
    n = number(value, "Scalar")
    if n != int(n):
        raise ValueError("expected an integer")
    return int(n)


def vector(value, size, expected=None):
    if not isinstance(value, (list, tuple)) or len(value) != size:
        raise ValueError(f"expected a vector of length {size}")
    return [number(x, expected) for x in value]


def color(text):
    s = text[1:]
    if len(s) == 3:
        s = "".join(c * 2 for c in s)
    if len(s) == 6:
        s += "ff"
    if len(s) != 8:
        raise ValueError("expected #rgb, #rrggbb or #rrggbbaa")
    return [v / 255 for v in bytes.fromhex(s)]


def coerce(text):
    text = text.strip()
    if text.lower() in ("true", "false"):
        return text.lower() == "true"
    if text.startswith("#"):
        try:
            return color(text)
        except ValueError:
            return text
    try:
        return int(text)
    except ValueError:
        try:
            return float(text)
        except ValueError:
            return text


def format_value(value):
    if isinstance(value, Handle):
        return value.name
    if isinstance(value, Interval):
        value = [value.low, value.high]
    if isinstance(value, (list, tuple)):
        return " ".join(map(format_value, value))
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, (Quantity, float)):
        result = f"{number(value):.6f}".rstrip("0").rstrip(".")
        return "0" if result == "-0" else result
    return str(value)


def check_type(ty: Optional[str], value):
    if not ty:
        return
    if ty in DIMENSIONS:
        number(value, ty)
        return
    if ty in ("Vec2", "Vec3", "Vec4", "Color"):
        vector(value, 4 if ty == "Color" else int(ty[-1]))
        return
    if ty.startswith("List<") and isinstance(value, list):
        for item in value:
            check_type(ty[5:-1], item)
        return
    types = {
        "Int": (int,), "Float": (int, float, Exact, Quantity), "String": (str,),
        "Bool": (bool,), "Record": (dict,), "List": (list,), "Rng": (SplitMix64,),
        "Handle": (Handle,), "TagRef": (Tag,),
    }
    if ty not in types or type(value) not in types[ty]:
        raise ValueError(f"type mismatch: expected {ty}, got {type(value).__name__}")


OPS = {"+": operator.add, "-": operator.sub, "*": operator.mul, "/": operator.truediv,
       "<": operator.lt, ">": operator.gt, "<=": operator.le, ">=": operator.ge}


def binary(op, a, b):
    if op in ("==", "!="):
        return (a == b) == (op == "==")
    if op == "+" and (isinstance(a, str) or isinstance(b, str)):
        return format_value(a) + format_value(b)
    x, y = number(a), number(b)
    u = a.dimension if isinstance(a, Quantity) else None
    v = b.dimension if isinstance(b, Quantity) else None
    if (u and v and u != v) or (op in ("+", "-") and u != v) or (
        op == "*" and u and v
    ) or (op == "/" and not u and v):
        raise ValueError(f"unit mismatch: {u or 'Scalar'} {op} {v or 'Scalar'}")
    if op in ("...", "..<"):
        return Interval(a, b, op == "...")
    if op in ("<", ">", "<=", ">="):
        return OPS[op](x, y)
    if op == "%":
        result = math.fmod(x, y)
        if type(x) is int and type(y) is int:
            result = int(result)
    else:
        if op == "/" and type(x) is int and type(y) is int:
            x = Exact(x, x)
        result = OPS[op](x, y)
    unit = None if op == "/" and u == v else u or v
    return Quantity(result, unit) if unit else result


MASK = (1 << 64) - 1


class SplitMix64:
    """Use the original compiler's 64-bit wraparound and fork sequence."""

    def __init__(self, seed):
        self.state = integer(seed) & MASK

    def next_u64(self):
        self.state = (self.state + 0x9E3779B97F4A7C15) & MASK
        z = self.state
        z = ((z ^ (z >> 30)) * 0xBF58476D1CE4E5B9) & MASK
        z = ((z ^ (z >> 27)) * 0x94D049BB133111EB) & MASK
        return z ^ (z >> 31)

    def fork(self, key):
        seed = self.state ^ (integer(key) * 0xD6E8FEB86659FD93)
        return SplitMix64(SplitMix64(seed).next_u64())

    def uniform(self, lo, hi):
        lo, hi = number(lo), number(hi)
        return lo + (hi - lo) * ((self.next_u64() >> 11) / (1 << 53))

    def int_range(self, lo, hi):
        lo, hi = integer(lo), integer(hi)
        return lo if hi <= lo else lo + self.next_u64() % (hi - lo)

    def choice(self, items):
        if not items:
            raise ValueError("rng.choice() called on empty list")
        return items[self.int_range(0, len(items))]
