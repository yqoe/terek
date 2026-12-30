"""Pure, lexical collection of continuous verification obligations."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Any

from .syntax import Token
from .values import Handle, Interval, number


@dataclass
class Domain:
    joint: Handle
    low: Any
    high: Any
    token: Token

    @property
    def angle(self):
        return self.joint.element.attrs.get("type") == "hinge"


@dataclass
class Predicate:
    kind: str
    left: Handle
    right: Handle
    op: str
    bound: Any
    token: Token


@dataclass
class Claim:
    quantifier: str
    domains: list[Domain]
    assumptions: list[tuple]
    predicates: list[Predicate]
    scope: str


def call(expr):
    if expr.kind != "call" or expr.args[0].kind != "var":
        raise expr.token.error("expected a verification call")
    target, args = expr.args
    if any(label for label, _ in args):
        raise expr.token.error("verification arguments must be positional")
    return target.token.text, [e for _, e in args]


def pure(runtime, expr):
    # Walk even short-circuited expressions before asking the normal evaluator.
    def check(e):
        if e.kind not in ("literal", "var", "member", "unary", "binary"):
            raise e.token.error("only pure arithmetic and references are allowed in Verify")
        for part in e.args:
            if hasattr(part, "kind"):
                check(part)
    check(expr)
    return runtime.eval(expr)


def handle(runtime, expr, kinds):
    h = pure(runtime, expr)
    if not isinstance(h, Handle) or h.kind not in kinds or h.element is None:
        raise expr.token.error("expected a reference to " + " or ".join(kinds))
    return h


def domain(runtime, expr):
    kind, args = call(expr)
    t = expr.token
    if kind not in ("limits", "within", "atJoint") or len(args) != (1 if kind == "limits" else 2):
        raise t.error("expected limits(j), within(j, lo ... hi) or atJoint(j, value)")
    h = handle(runtime, args[0], ("joint",))
    attrs = h.element.attrs
    if attrs.get("type") not in ("hinge", "slide") or "range" not in attrs:
        raise t.error(f"{h.name} requires a declared finite hinge or slide range")
    if h.element.half_open:
        raise t.error("joint limits must be inclusive")
    unit = "Angle" if attrs["type"] == "hinge" else "Length"
    low, high = attrs["range"]
    if kind != "limits":
        value = pure(runtime, args[1])
        if kind == "within":
            if not isinstance(value, Interval) or not value.inclusive:
                raise t.error("within requires an inclusive interval")
            a, b = value.low, value.high
        else:
            a = b = value
        a, b = number(a, unit), number(b, unit)
        if not low <= a <= b <= high:
            raise t.error(f"inverted or out-of-limit request for {h.name}")
        low, high = a, b
    return Domain(h, low, high, t)


OPS = ("<", "<=", ">", ">=", "==")


def predicate(runtime, expr, token):
    if expr.kind == "binary" and expr.token.text in OPS:
        lhs, rhs = expr.args
        op = expr.token.text
        bound = number(pure(runtime, rhs), "Length")
        kind, args = call(lhs)
        if kind not in ("distance", "clearance"):
            raise token.error("expected distance or clearance")
    else:
        kind, args = call(expr)
        if kind != "noCollision":
            raise token.error("expected a distance comparison or noCollision")
        kind, op, bound = "clearance", ">", 0
    if len(args) != 2:
        raise token.error(f"{kind} expects two handles")
    kinds = ("body", "site", "geom") if kind == "distance" else ("geom",)
    a, b = (handle(runtime, e, kinds) for e in args)
    return Predicate(kind, a, b, op, bound, token)


def collect(runtime, block):
    if block.args or block.modifiers or not block.body:
        raise block.token.error("expected Verify { ... }")
    results = []

    def group(quantifier, domains, statements):
        assumptions, assertions = [], []
        for stmt in statements:
            if stmt.kind != "expr":
                raise stmt.token.error("only assume(...) and assert(...) are allowed here")
            kind, args = call(stmt.args[0])
            if kind not in ("assume", "assert") or len(args) != 1:
                raise stmt.token.error("expected assume(predicate) or assert(predicate)")
            expr = args[0]
            if kind == "assert":
                assertions.append(predicate(runtime, expr, stmt.token))
                continue
            if assertions or expr.kind != "binary" or expr.token.text not in OPS:
                raise stmt.token.error("put joint comparisons in assume before assertions")
            h = handle(runtime, expr.args[0], ("joint",))
            d = next((d for d in domains if d.joint.element is h.element), None)
            if not d:
                raise stmt.token.error(f"unbound assumption coordinate {h.name}")
            val = number(pure(runtime, expr.args[1]), "Angle" if d.angle else "Length")
            assumptions.append((h.name, expr.token.text, val))
        if not assertions:
            raise block.token.error("verification block requires an assertion")
        batches = [assertions] if quantifier == "exists" else [[p] for p in assertions]
        for batch in batches:
            results.append(Claim(quantifier, domains, assumptions, batch, runtime.prefix))

    direct = []
    for stmt in block.body:
        if stmt.kind != "node":
            direct.append(stmt)
            continue
        q = stmt.args[0]
        if q.name not in ("ForAll", "Exists", "forall", "exists") or q.modifiers:
            raise q.token.error("expected ForAll or Exists")
        if any(label for label, _ in q.args):
            raise q.token.error("expected positional domains")
        domains = [domain(runtime, expr) for _, expr in q.args]
        if len({d.joint.name for d in domains}) != len(domains):
            raise q.token.error("duplicate joint binding")
        group(q.name.lower(), domains, q.body)
    if direct:
        group("forall", [], direct)
    return results
