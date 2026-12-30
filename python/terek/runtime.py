"""Compile-time control flow and expression evaluation. No Python eval or exec."""
from __future__ import annotations

import csv
import json
import math
from abc import ABC, abstractmethod
from collections import ChainMap
from contextlib import contextmanager
from pathlib import Path

from .exact import PI
from .syntax import TerekCompileError, Call, Parser
from .values import (
    UNITS, Handle, Interval, Quantity, SplitMix64, Tag, binary, check_type,
    coerce, color, format_value, integer, number,
)


class Return(Exception):
    pass


@contextmanager
def located(token):
    try:
        yield
    except (ValueError, KeyError, IndexError, ArithmeticError, TypeError, OSError,
            RecursionError, csv.Error) as exc:
        raise token.error(str(exc)) from exc


MATH = {name: getattr(math, name) for name in (
    "sin", "cos", "tan", "asin", "acos", "sqrt", "floor", "ceil"
)}
MATH.update(abs=abs, round=round, min=min, max=max,
            atan2=lambda y, x: Quantity(math.atan2(y, x), "Angle"),
            clamp=lambda x, lo, hi: min(max(x, lo), hi))
BUILTINS = {"len": len, "enumerate": lambda seq: [list(p) for p in enumerate(seq)],
            "rng": SplitMix64, "tag": Tag}


class Runtime(ABC):
    def __init__(self, params):
        self.params = params or {}
        self.env = ChainMap({"pi": PI})
        self.functions = {}
        self.components = {}
        self.dependencies = {}
        self.active = set()
        self.imports = set()

    @abstractmethod
    def node(self, call):
        """Instantiate a model node or component."""

    @abstractmethod
    def style(self, name, modifiers, token):
        """Register a style declaration."""

    def dependency(self, path):
        path = Path(path).resolve()
        self.dependencies[str(path)] = None
        return path

    def source(self, path, text=None):
        path = Path(path).resolve()
        if text is None and path.suffix != ".terek":
            raise TerekCompileError(f"{path}: expected a .terek source file")
        if path in self.active:
            raise TerekCompileError(f"cyclic import detected: {path}")
        if path in self.imports:
            return
        if text is None:
            try:
                text = self.dependency(path).read_text(encoding="utf-8")
            except (OSError, UnicodeError) as e:
                raise TerekCompileError(f"failed to read {path}: {e}") from e
        self.active.add(path)
        try:
            self.execute(Parser(text, path).program())
        except Return:
            raise TerekCompileError(f"{path}: return outside function") from None
        finally:
            self.active.remove(path)
        self.imports.add(path)

    @contextmanager
    def scope(self, bindings=None):
        self.env = self.env.new_child(bindings)
        try:
            yield
        finally:
            self.env = self.env.parents

    def override(self, token, name, ty):
        raw = self.params[name]
        if not isinstance(raw, str):
            return raw
        if ty == "String" and not raw.startswith('"'):
            return raw
        parser = Parser(raw, token.path)
        try:
            expr = parser.expression()
            parser.take("<eof>")
            if expr.kind == "var" and expr.token.text not in self.env:
                return raw
            return self.eval(expr)
        except TerekCompileError as e:
            raise token.error(f"invalid override for {name}: {e.errors[0]}") from e

    def execute(self, statements):
        for stmt in statements:
            t, kind, args = stmt.token, stmt.kind, stmt.args
            with located(t):
                if kind == "import":
                    self.source(t.path.parent / self.eval(args[0]))
                elif kind in ("fn", "component"):
                    table = self.functions if kind == "fn" else self.components
                    table[args[0]] = stmt
                elif kind == "style":
                    self.style(*args, t)
                elif kind in ("param", "let"):
                    name, ty, expr = args
                    if kind == "param" and name in self.params:
                        value = self.override(t, name, ty)
                    elif isinstance(expr, Call):
                        value = self.node(expr)
                    else:
                        value = self.eval(expr)
                    check_type(ty, value)
                    self.env[name] = value
                    if kind == "param":
                        self.parameters[name] = (value, t, name in self.params)
                elif kind == "for":
                    names, seq, body = args
                    items = self.eval(seq)
                    if not isinstance(items, (list, Interval)):
                        raise ValueError("expected a list or range in for loop")
                    for item in items:
                        values = [item] if len(names) == 1 else item
                        if len(values) != len(names):
                            raise ValueError("loop binding count does not match item")
                        with self.scope(dict(zip(names, values))):
                            self.execute(body)
                elif kind == "if":
                    cond, yes, no = args
                    with self.scope():
                        self.execute(yes if self.eval(cond) else no)
                elif kind == "match":
                    subject, arms = args
                    value = self.eval(subject)
                    for pattern, body in arms:
                        if pattern is None or self.eval(pattern) == value:
                            with self.scope():
                                self.execute(body)
                            break
                elif kind == "return":
                    raise Return(self.eval(args[0]) if args[0] else None)
                elif kind == "node":
                    self.node(args[0])
                else:
                    self.eval(args[0])

    def arguments(self, args):
        pos, named = [], {}
        for label, expr in args:
            if label is None:
                pos.append(self.eval(expr))
            else:
                if label in named:
                    raise expr.token.error(f"duplicate argument '{label}'")
                named[label] = self.eval(expr)
        return pos, named

    def bind(self, declaration, pos, named):
        name, params, _, _ = declaration.args
        bound = {}
        rest = dict(named)
        if len(pos) > len(params):
            raise ValueError(f"too many arguments for {name}")
        for i, param in enumerate(params):
            if i < len(pos):
                value = pos[i]
            elif param.name in rest:
                value = rest.pop(param.name)
            elif param.default is not None:
                value = self.eval(param.default)
            else:
                raise ValueError(f"missing argument '{param.name}' for {name}")
            check_type(param.annotation, value)
            bound[param.name] = value
        if rest:
            raise ValueError(f"unexpected argument '{next(iter(rest))}' for {name}")
        return bound

    def eval(self, expr):
        t, kind, args = expr.token, expr.kind, expr.args
        with located(t):
            if kind == "literal":
                return args[0]
            if kind == "color":
                return color(t.text)
            if kind == "string":
                return "".join(x if isinstance(x, str) else format_value(self.eval(x)) for x in args)
            if kind == "var":
                if t.text not in self.env:
                    raise ValueError(f"unknown variable '{t.text}'")
                return self.env[t.text]
            if kind == "list":
                return [self.eval(x) for x in args]
            if kind == "record":
                pos, fields = self.arguments(args)
                if pos:
                    raise ValueError("record fields must have names")
                return fields
            if kind == "index":
                obj, idx = map(self.eval, args)
                return obj[idx if isinstance(obj, dict) else integer(idx)]
            if kind == "member":
                obj, name = self.eval(args[0]), args[1]
                if isinstance(obj, Handle):
                    if name in obj.children:
                        return obj.children[name]
                    if name == "name":
                        return obj.name
                    raise ValueError(f"handle '{obj.name}' has no child '{name}'")
                if isinstance(obj, dict):
                    if name not in obj:
                        raise ValueError(f"record has no field '{name}'")
                    return obj[name]
                if name in UNITS:
                    dimension, factor = UNITS[name]
                    return Quantity(number(obj, "Scalar") * factor, dimension)
                raise ValueError(f"unknown member '.{name}'")
            if kind == "conditional":
                return self.eval(args[1] if self.eval(args[0]) else args[2])
            if kind == "unary":
                value = self.eval(args[0])
                if t.text == "!":
                    return not value
                return binary("*", -1 if t.text == "-" else 1, value)
            if kind == "binary":
                a = self.eval(args[0])
                if t.text == "&&":
                    return bool(a and self.eval(args[1]))
                if t.text == "||":
                    return bool(a or self.eval(args[1]))
                return binary(t.text, a, self.eval(args[1]))
            if kind == "call":
                target, arguments = args
                if target.kind == "member":
                    obj, method = self.eval(target.args[0]), target.args[1]
                    pos, named = self.arguments(arguments)
                    if isinstance(obj, SplitMix64):
                        methods = {"int": obj.int_range, "choice": obj.choice,
                                   "uniform": obj.uniform, "fork": obj.fork}
                        if method in methods:
                            return methods[method](*pos, *named.values())
                    if isinstance(obj, list) and method == "len":
                        return len(obj)
                    raise ValueError(f"unknown method '.{method}'")
                if target.kind != "var":
                    raise ValueError("expected a function name")
                return self.function(target.token, *self.arguments(arguments))
            raise ValueError(f"unknown expression {kind}")

    def function(self, token, pos, named):
        name = token.text
        if name in self.functions:
            decl = self.functions[name]
            with self.scope(self.bind(decl, pos, named)):
                try:
                    self.execute(decl.args[3])
                    value = None
                except Return as ret:
                    value = ret.args[0]
                check_type(decl.args[2], value)
                return value
        values = [*pos, *named.values()]
        if name in MATH:
            return MATH[name](*map(number, values))
        if name in BUILTINS:
            return BUILTINS[name](*values)
        if name in ("load_csv", "load_json"):
            path = self.dependency(token.path.parent / values[0])
            with path.open(encoding="utf-8-sig", newline="") as f:
                if name == "load_json":
                    return json.load(f)
                rows = []
                for row in csv.DictReader(f):
                    if None in row or None in row.values():
                        raise ValueError(f"inconsistent CSV row in {path}")
                    rows.append({k: coerce(v) for k, v in row.items()})
                return rows
        raise ValueError(f"unknown function '{name}'")
