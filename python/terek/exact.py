"""Carry a source coefficient times π^power alongside normal float evaluation.

Only decimal tokens, integers and known constants introduce exact numbers. A
plain float (random samples, transcendentals, Python float overrides) loses the
certificate, even when its printed value happens to look exact.
"""
from __future__ import annotations

import math
import operator
from fractions import Fraction


class Exact(float):
    def __new__(cls, value, coeff, power=0):
        obj = super().__new__(cls, value)
        obj.coeff = Fraction(coeff)
        obj.power = power if obj.coeff else 0
        return obj

    @classmethod
    def literal(cls, text):
        # Bound conversion cost on inputs such as 1e-999999999.
        if "e" in text.lower() and abs(int(text.lower().split("e")[1])) > 1000:
            raise ValueError("decimal exponent too large")
        return cls(float(text), Fraction(text.replace("_", "")))

    def _combine(self, other, op, reverse=False):
        left, right = (other, self) if reverse else (self, other)
        value = op(float(left), float(right))
        if type(other) is int:
            other = Exact(other, other)
        if not isinstance(other, Exact):
            return value
        a, b = (other, self) if reverse else (self, other)
        if op in (operator.add, operator.sub):
            if a.coeff and b.coeff and a.power != b.power:
                return value
            power = a.power if a.coeff else b.power
        else:
            power = a.power + (b.power if op == operator.mul else -b.power)
        return Exact(value, op(a.coeff, b.coeff), power)

    def __add__(self, x):
        return self._combine(x, operator.add)

    def __radd__(self, x):
        return self._combine(x, operator.add, True)

    def __sub__(self, x):
        return self._combine(x, operator.sub)

    def __rsub__(self, x):
        return self._combine(x, operator.sub, True)

    def __mul__(self, x):
        return self._combine(x, operator.mul)

    def __rmul__(self, x):
        return self._combine(x, operator.mul, True)

    def __truediv__(self, x):
        return self._combine(x, operator.truediv)

    def __rtruediv__(self, x):
        return self._combine(x, operator.truediv, True)

    def __neg__(self):
        return Exact(-float(self), -self.coeff, self.power)


PI = Exact(math.pi, 1, 1)
