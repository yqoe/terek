"""Source locations, scanner and recursive-descent parser for Terek.

The parser builds a small expression tree. Blocks stay unevaluated until a
function, component, loop or conditional actually uses them.
"""
from __future__ import annotations

import re
from bisect import bisect_right
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Optional

from .exact import Exact


class TerekCompileError(RuntimeError):
    def __init__(self, diagnostics: str, errors: Optional[list[str]] = None):
        super().__init__(diagnostics)
        self.diagnostics = diagnostics
        self.errors = errors or [diagnostics]


@dataclass(frozen=True)
class Token:
    text: str
    path: Path
    line: int
    col: int
    source_line: str = field(repr=False)

    def error(self, message: str) -> TerekCompileError:
        return TerekCompileError(
            f"{self.path}:{self.line}:{self.col}: error: {message}\n"
            f"  {self.source_line}\n  {' ' * (self.col - 1)}^", [message]
        )


IDENT = re.compile(r"[A-Za-z_][A-Za-z_0-9]*")
NUMBER = r"[0-9][0-9_]*(?:\.[0-9][0-9_]*)?(?:[eE][+-]?[0-9][0-9_]*)?"
LEXEME = re.compile(
    rf'\s+|//[^\n]*|/\*|{IDENT.pattern}|{NUMBER}|#[0-9a-fA-F]+|'
    r'\.\.[.<]|==|!=|<=|>=|&&|\|\||->|=>|[{}()\[\],.:;?+*/%!=<>-]|"'
)


def tokenize(source: str, path: Path) -> list[Token]:
    starts = [0] + [m.end() for m in re.finditer("\n", source)]
    lines = source.split("\n")
    tokens = []

    def token(text, pos):
        row = bisect_right(starts, pos) - 1
        return Token(text, path, row + 1, pos - starts[row] + 1, lines[row])

    def scan(pos, interpolation=False):
        depth = 0
        while pos < len(source):
            match = LEXEME.match(source, pos)
            if not match:
                raise token("", pos).error(f"unexpected character {source[pos]!r}")
            text, start, pos = match.group(), pos, match.end()
            if text.isspace() or text.startswith("//"):
                continue
            if text == "/*":
                nesting = 1
                while nesting and pos < len(source):
                    if source.startswith("/*", pos):
                        nesting += 1
                        pos += 2
                    elif source.startswith("*/", pos):
                        nesting -= 1
                        pos += 2
                    else:
                        pos += 1
                if nesting:
                    raise token(text, start).error("unterminated comment")
                continue
            tokens.append(token(text, start))
            if text == '"':
                pos = string(pos)
            elif interpolation:
                if text == "(":
                    depth += 1
                elif text == ")":
                    if not depth:
                        return pos
                    depth -= 1
        if interpolation:
            raise token("", pos).error("unterminated interpolation")
        return pos

    def string(pos):
        start = pos
        escapes = {"n": "\n", "r": "\r", "t": "\t", '"': '"', "\\": "\\"}
        chunk = []
        while pos < len(source):
            ch = source[pos]
            if ch == '"' or source.startswith("\\(", pos):
                # A sentinel distinguishes literal text from syntax tokens.
                tokens.append(token("`" + "".join(chunk), start))
                chunk.clear()
                if ch == '"':
                    tokens.append(token('"', pos))
                    return pos + 1
                tokens.append(token("\\(", pos))
                pos = scan(pos + 2, True)
            elif ch == "\\":
                pos += 1
                if source[pos:pos + 1] not in escapes:
                    raise token("", pos - 1).error("invalid string escape")
                chunk.append(escapes[source[pos]])
                pos += 1
            else:
                chunk.append(ch)
                pos += 1
        raise token("", start - 1).error("unterminated string")

    scan(0)
    tokens.append(token("<eof>", len(source)))
    return tokens


@dataclass
class Expr:
    token: Token
    kind: str
    args: tuple = ()


@dataclass
class Call:
    token: Token
    name: str
    args: list[tuple[Optional[str], Expr]] = field(default_factory=list)
    body: list[Stmt] = field(default_factory=list)
    modifiers: list[Call] = field(default_factory=list)


@dataclass
class Param:
    name: str
    annotation: Optional[str]
    default: Optional[Expr]


@dataclass
class Stmt:
    token: Token
    kind: str
    args: tuple[Any, ...]


PRECEDENCE = {
    "...": 1, "..<": 1, "||": 2, "&&": 3, "==": 4, "!=": 4,
    "<": 5, ">": 5, "<=": 5, ">=": 5, "+": 6, "-": 6,
    "*": 7, "/": 7, "%": 7,
}


class Parser:
    def __init__(self, source: str, path: Path):
        self.tokens = tokenize(source, path)
        self.i = 0

    @property
    def current(self):
        return self.tokens[self.i]

    def take(self, expected=None):
        t = self.current
        if expected is not None and t.text != expected:
            raise t.error(f"expected {expected!r}, got {t.text!r}")
        if t.text != "<eof>":
            self.i += 1
        return t

    def accept(self, text):
        if self.current.text == text:
            return self.take()
        return None

    def ident(self):
        t = self.take()
        if not IDENT.fullmatch(t.text):
            raise t.error(f"expected identifier, got {t.text!r}")
        return t.text

    def separated(self, end, parse_one):
        items = []
        while not self.accept(end):
            items.append(parse_one())
            if not self.accept(","):
                self.take(end)
                break
        return items

    def annotation(self):
        name = self.ident()
        if self.accept("<"):
            name += "<" + self.annotation() + ">"
            self.take(">")
        return name

    def parameter(self):
        name = self.ident()
        ty = self.annotation() if self.accept(":") else None
        default = self.expression() if self.accept("=") else None
        return Param(name, ty, default)

    def argument(self):
        label = None
        if IDENT.fullmatch(self.current.text) and self.tokens[self.i + 1].text == ":":
            label = self.ident()
            self.take(":")
        return label, self.expression()

    def arguments(self):
        self.take("(")
        return self.separated(")", self.argument)

    def modifier(self):
        t = self.take(".")
        name = self.ident()
        return Call(t, name, self.arguments() if self.current.text == "(" else [])

    def node(self):
        t = self.current
        call = Call(t, self.ident())
        if self.current.text == "(":
            call.args = self.arguments()
        if self.current.text == "{":
            call.body = self.block()
        while self.current.text == ".":
            call.modifiers.append(self.modifier())
        return call

    def block(self):
        self.take("{")
        return self.program("}")

    def program(self, end="<eof>"):
        result = []
        while not self.accept(end):
            if self.current.text == "<eof>":
                raise self.current.error(f"expected {end!r}")
            if not self.accept(";"):
                result.append(self.statement())
        return result

    def statement(self):
        t = self.current
        kind = t.text
        if kind in ("param", "let"):
            self.take()
            name = self.ident()
            ty = self.annotation() if self.accept(":") else None
            self.take("=")
            value = self.node() if self.is_node() else self.expression()
            args = name, ty, value
        elif kind == "import":
            self.take()
            args = (self.expression(),)
        elif kind in ("fn", "component"):
            self.take()
            name = self.ident()
            params = self.separated(")", self.parameter) if self.accept("(") else []
            result = self.annotation() if self.accept("->") else None
            args = name, params, result, self.block()
        elif kind == "style":
            self.take()
            name = self.ident()
            self.take("{")
            modifiers = []
            while not self.accept("}"):
                modifiers.append(self.modifier())
                self.accept(";")
            args = name, modifiers
        elif kind == "for":
            self.take()
            names = self.separated(")", self.ident) if self.accept("(") else [self.ident()]
            self.take("in")
            args = names, self.expression(), self.block()
        elif kind == "if":
            self.take()
            cond, body = self.expression(), self.block()
            other = []
            if self.accept("else"):
                other = [self.statement()] if self.current.text == "if" else self.block()
            args = cond, body, other
        elif kind == "match":
            self.take()
            subject = self.expression()
            self.take("{")
            arms = []
            while not self.accept("}"):
                pattern = None if self.accept("_") else self.expression()
                self.take("=>")
                body = self.block() if self.current.text == "{" else [self.statement()]
                arms.append((pattern, body))
                self.accept(",") or self.accept(";")
            args = subject, arms
        elif kind == "return":
            self.take()
            bare = self.current.text in ("}", ";", "<eof>") or self.current.line > t.line
            args = (None if bare else self.expression(),)
        elif self.is_node() or kind in ("forall", "exists"):
            kind, args = "node", (self.node(),)
        else:
            kind, args = "expr", (self.expression(),)
        return Stmt(t, kind, args)

    def is_node(self):
        return (self.current.text[0].isupper() and
                self.tokens[self.i + 1].text in ("(", "{"))

    def expression(self, minimum=0):
        t = self.take()
        s = t.text
        if s in ("-", "!", "+"):
            left = Expr(t, "unary", (self.expression(8),))
        elif s == "(":
            left = self.expression()
            self.take(")")
        elif s == "[":
            left = Expr(t, "list", tuple(self.separated("]", self.expression)))
        elif s == "{":
            left = Expr(t, "record", tuple(self.separated("}", self.argument)))
        elif s == '"':
            parts = [self.take().text[1:]]
            while self.accept("\\("):
                parts.append(self.expression())
                self.take(")")
                parts.append(self.take().text[1:])
            self.take('"')
            left = Expr(t, "string", tuple(parts))
        elif s == ".":
            left = Expr(t, "literal", (self.ident(),))
        elif s[0].isdigit():
            value = Exact.literal(s) if any(c in s for c in ".Ee") else int(s)
            left = Expr(t, "literal", (value,))
        elif s.startswith("#"):
            left = Expr(t, "color")
        elif s in ("true", "false", "null"):
            left = Expr(t, "literal", ({"true": True, "false": False, "null": None}[s],))
        elif IDENT.fullmatch(s):
            left = Expr(t, "var")
        else:
            raise t.error(f"expected expression, got {s!r}")

        while True:
            op = self.current
            if op.text == "(":
                left = Expr(op, "call", (left, self.arguments()))
            elif self.accept("["):
                index = self.expression()
                self.take("]")
                left = Expr(op, "index", (left, index))
            elif self.accept("."):
                left = Expr(op, "member", (left, self.ident()))
            elif PRECEDENCE.get(op.text, -1) >= minimum:
                self.take()
                right = self.expression(PRECEDENCE[op.text] + 1)
                left = Expr(op, "binary", (left, right))
            elif minimum == 0 and self.accept("?"):
                yes = self.expression()
                self.take(":")
                left = Expr(op, "conditional", (left, yes, self.expression()))
            else:
                return left
