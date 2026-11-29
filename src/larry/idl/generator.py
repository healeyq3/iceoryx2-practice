"""OMG IDL subset -> Python ctypes messages (docs/idl.md).

    uv run larry gen            # regenerate src/larry/messages.py
    uv run larry gen --check    # exit 1 if it is out of date

Pipeline: tokenize -> parse -> model (Struct, Enum) -> layout + schema hash ->
emit Python. The layout is computed here from the C rules, independently of
ctypes; tests check that ctypes agrees, which is what a second language must
also match.
"""

import argparse
import hashlib
import re
import sys
from dataclasses import dataclass, field
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
"""The repository root (holds `idl/`)."""
DEFAULT_SOURCE = ROOT / "idl" / "larry.idl"
DEFAULT_OUTPUT = Path(__file__).resolve().parent.parent / "messages.py"
"""src/larry/messages.py: the generated module that nodes import."""


class IdlError(ValueError):
    """An IDL source error. `line` is the source line (0: no single line, e.g. a name check)."""

    def __init__(self, msg: str, line: int) -> None:
        super().__init__(f"line {line}: {msg}")
        self.line = line


# --- model -----------------------------------------------------------------------


@dataclass(frozen=True)
class Primitive:
    """A fixed-size IDL primitive type and its ctypes equivalent. Its alignment equals its size."""

    idl: str  # canonical IDL spelling
    ctype: str  # ctypes name
    size: int

    @property
    def align(self) -> int:
        """Alignment in bytes (= size, as in C on the supported platforms)."""
        return self.size


# Canonical name -> primitive. Multi-word spellings are normalized to these keys.
PRIMITIVES: dict[str, Primitive] = {
    p.idl: p
    for p in [
        Primitive("boolean", "c_bool", 1),
        Primitive("octet", "c_uint8", 1),
        Primitive("char", "c_char", 1),
        Primitive("int8", "c_int8", 1),
        Primitive("uint8", "c_uint8", 1),
        Primitive("int16", "c_int16", 2),
        Primitive("uint16", "c_uint16", 2),
        Primitive("int32", "c_int32", 4),
        Primitive("uint32", "c_uint32", 4),
        Primitive("int64", "c_int64", 8),
        Primitive("uint64", "c_uint64", 8),
        Primitive("float", "c_float", 4),
        Primitive("double", "c_double", 8),
    ]
}
# Multi-word IDL spellings -> canonical PRIMITIVES keys.
ALIASES = {
    "short": "int16",
    "unsigned short": "uint16",
    "long": "int32",
    "unsigned long": "uint32",
    "long long": "int64",
    "unsigned long long": "uint64",
}
# IDL keywords outside the supported subset (variable size or not needed); they get a clear error.
REJECTED = {"string", "wstring", "sequence", "map", "any", "union", "typedef", "fixed", "long double", "wchar"}
ENUM_SIZE = 4  # IDL enums are 32-bit


@dataclass(frozen=True)
class Field:
    """One struct field."""

    name: str
    type_name: str  # primitive key, or a struct/enum name
    dims: tuple[int, ...]
    """Array dimensions, outermost first; () for a scalar."""
    comment: str = ""
    """The comment on the field's line; it becomes a comment in the generated code."""


@dataclass(frozen=True)
class Struct:
    """One IDL struct: a message type."""

    name: str
    fields: tuple[Field, ...]
    comment: str = ""
    """The comment on the line before the definition; it becomes the class docstring."""


@dataclass(frozen=True)
class Enum:
    """One IDL enum: an Event id type, or a struct field's type (stored as uint32)."""

    name: str
    members: tuple[tuple[str, int], ...]
    """(name, value) in source order."""
    comment: str = ""
    """The comment on the line before the definition; it becomes the class docstring."""


@dataclass(frozen=True)
class Module:
    """One IDL module: the parsed file. Structs are in source order (a struct uses only earlier ones)."""

    name: str
    structs: tuple[Struct, ...]
    enums: tuple[Enum, ...]

    def scoped(self, name: str) -> str:
        """The IDL scoped name of a type: "larry::Distance". iceoryx2 matches payload types by it."""
        return f"{self.name}::{name}"


# --- tokenizer ---------------------------------------------------------------------

_TOKEN = re.compile(
    r"(?P<ws>\s+)|(?P<comment>//[^\n]*|/\*.*?\*/)|(?P<ident>[A-Za-z_]\w*)|(?P<int>\d+)|(?P<punct>[{}\[\];,()@:<>=])",
    re.S,
)


@dataclass(frozen=True)
class Token:
    """One lexical token."""

    kind: str
    """A group name of `_TOKEN` ("ident", "int", "punct", "comment"), or "eof"."""
    text: str
    line: int


def tokenize(src: str) -> list[Token]:
    """IDL source -> tokens, ending with an "eof" token. Comments are kept (whitespace-normalized); whitespace is dropped."""
    tokens: list[Token] = []
    pos, line = 0, 1
    while pos < len(src):
        m = _TOKEN.match(src, pos)
        if m is None:
            raise IdlError(f"unexpected character {src[pos]!r}", line)
        kind = m.lastgroup
        assert kind is not None
        text = m.group()
        if kind == "comment":
            body = text[2:-2] if text.startswith("/*") else text[2:]
            tokens.append(Token("comment", " ".join(body.split()), line))
        elif kind != "ws":
            tokens.append(Token(kind, text, line))
        line += text.count("\n")
        pos = m.end()
    tokens.append(Token("eof", "", line))
    return tokens


# --- parser ------------------------------------------------------------------------


@dataclass
class _Parser:
    """A recursive-descent parser over the tokens, for the supported subset (docs/idl.md §5)."""

    tokens: list[Token]
    pos: int = 0
    comments: list[Token] = field(default_factory=list[Token])

    # Comments are collected, not parsed: the last comment before a definition
    # becomes its doc comment; a comment on a field's line becomes its comment.
    def _skip_comments(self) -> None:
        while self.tokens[self.pos].kind == "comment":
            self.comments.append(self.tokens[self.pos])
            self.pos += 1

    def peek(self) -> Token:
        """The next non-comment token, not consumed."""
        self._skip_comments()
        return self.tokens[self.pos]

    def next(self) -> Token:
        """Consume and return the next non-comment token."""
        tok = self.peek()
        self.pos += 1
        return tok

    def expect(self, text: str) -> Token:
        """Consume the next token; raise IdlError if its text is not `text`."""
        tok = self.next()
        if tok.text != text:
            raise IdlError(f"expected {text!r}, got {tok.text or 'end of file'!r}", tok.line)
        return tok

    def ident(self) -> Token:
        """Consume the next token; raise IdlError if it is not a name."""
        tok = self.next()
        if tok.kind != "ident":
            raise IdlError(f"expected a name, got {tok.text!r}", tok.line)
        return tok

    def doc_for(self, line: int) -> str:
        """The comment ending on the line just before `line`, if any."""
        docs = [c for c in self.comments if c.line == line - 1]
        return docs[-1].text if docs else ""

    def trailing_comment(self, line: int) -> str:
        """The last comment on `line`, if any (a field's end-of-line comment)."""
        self._skip_comments()
        same = [c for c in self.comments if c.line == line]
        return same[-1].text if same else ""

    def module(self) -> Module:
        """The whole file: exactly one `module NAME { ... };`."""
        self.expect("module")
        name = self.ident().text
        self.expect("{")
        structs: list[Struct] = []
        enums: list[Enum] = []
        while self.peek().text != "}":
            tok = self.peek()
            if tok.text == "struct":
                structs.append(self.struct())
            elif tok.text == "enum":
                enums.append(self.enum())
            elif tok.text in REJECTED or tok.text == "module":
                raise IdlError(f"{tok.text!r} is not in the supported subset (docs/idl.md §5)", tok.line)
            else:
                raise IdlError(f"expected 'struct' or 'enum', got {tok.text!r}", tok.line)
        self.expect("}")
        self.expect(";")
        end = self.peek()
        if end.kind != "eof":
            raise IdlError("only one module per file", end.line)
        return Module(name, tuple(structs), tuple(enums))

    def struct(self) -> Struct:
        """`struct NAME { field; ... };` with at least one field."""
        start = self.expect("struct")
        name = self.ident().text
        if self.peek().text == ":":
            raise IdlError("struct inheritance is not in the supported subset", self.peek().line)
        self.expect("{")
        fields: list[Field] = []
        while self.peek().text != "}":
            fields.append(self.field())
        self.expect("}")
        self.expect(";")
        if not fields:
            raise IdlError(f"struct {name} has no fields", start.line)
        return Struct(name, tuple(fields), self.doc_for(start.line))

    def type_spec(self) -> tuple[str, int]:
        """A type name, normalizing multi-word spellings ("unsigned long long")."""
        first = self.ident()
        words = [first.text]
        if first.text == "unsigned":
            words.append(self.ident().text)  # short | long
            if words[-1] == "long" and self.peek().text == "long":
                words.append(self.next().text)
        elif first.text == "long" and self.peek().text in {"long", "double"}:
            words.append(self.next().text)
        spelled = " ".join(words)
        if spelled in REJECTED:
            raise IdlError(f"{spelled!r} is not in the supported subset (fixed-size types only; docs/idl.md §5)", first.line)
        if self.peek().text == "<":
            raise IdlError(f"template type {spelled}<...> is not in the supported subset", first.line)
        if first.text == "unsigned" and spelled not in ALIASES:
            raise IdlError(f"unknown type {spelled!r}", first.line)
        return ALIASES.get(spelled, spelled), first.line

    def field(self) -> Field:
        """`TYPE NAME[N]...;`"""
        type_name, _line = self.type_spec()
        name = self.ident().text
        dims: list[int] = []
        while self.peek().text == "[":
            self.next()
            size = self.next()
            if size.kind != "int" or int(size.text) == 0:
                raise IdlError(f"array size must be a positive integer, got {size.text!r}", size.line)
            dims.append(int(size.text))
            self.expect("]")
        semi = self.expect(";")
        return Field(name, type_name, tuple(dims), self.trailing_comment(semi.line))

    def enum(self) -> Enum:
        """`enum NAME { A, @value(5) B, ... };`. Values count up from 0, or from the last `@value`."""
        start = self.expect("enum")
        name = self.ident().text
        self.expect("{")
        members: list[tuple[str, int]] = []
        next_value = 0
        while self.peek().text != "}":
            value = next_value
            if self.peek().text == "@":
                self.next()
                ann = self.ident()
                if ann.text != "value":
                    raise IdlError(f"unsupported annotation @{ann.text}", ann.line)
                self.expect("(")
                v = self.next()
                if v.kind != "int":
                    raise IdlError("@value needs an integer", v.line)
                value = int(v.text)
                self.expect(")")
            member = self.ident().text
            members.append((member, value))
            next_value = value + 1
            if self.peek().text == ",":
                self.next()
            elif self.peek().text != "}":
                raise IdlError(f"expected ',' or '}}' after {member}", self.peek().line)
        self.expect("}")
        self.expect(";")
        if not members:
            raise IdlError(f"enum {name} has no members", start.line)
        values = [v for _, v in members]
        if len(set(values)) != len(values):
            raise IdlError(f"enum {name} has duplicate values", start.line)
        return Enum(name, tuple(members), self.doc_for(start.line))


def parse(src: str) -> Module:
    """IDL source -> a checked Module. Raises IdlError."""
    module = _Parser(tokenize(src)).module()
    _check_names(module)
    return module


def _check_names(module: Module) -> None:
    """Raise IdlError on a duplicate name, an unknown field type, or a struct used before its definition."""
    known: dict[str, str] = {}
    for kind, name in [*(("struct", s.name) for s in module.structs), *(("enum", e.name) for e in module.enums)]:
        if name in known or name in PRIMITIVES:
            raise IdlError(f"{kind} {name} is defined twice", 0)
        known[name] = kind
    seen: set[str] = set()
    for s in module.structs:  # a struct may only use structs defined before it
        for f in s.fields:
            if f.type_name in PRIMITIVES or (f.type_name in known and known[f.type_name] == "enum"):
                continue
            if f.type_name not in known:
                raise IdlError(f"{s.name}.{f.name}: unknown type {f.type_name!r}", 0)
            if f.type_name not in seen:
                raise IdlError(f"{s.name}.{f.name}: {f.type_name} must be defined before {s.name}", 0)
        seen.add(s.name)


# --- layout and schema hash ----------------------------------------------------------


@dataclass(frozen=True)
class Layout:
    """The C memory layout of one struct: what ctypes and any other language must agree on."""

    size: int
    """Bytes, including trailing padding."""
    align: int
    offsets: tuple[tuple[str, int], ...]
    """(field name, byte offset) in field order."""


def _round_up(n: int, align: int) -> int:
    """The smallest multiple of `align` that is >= n."""
    return (n + align - 1) // align * align


def layouts(module: Module) -> dict[str, Layout]:
    """Struct name -> its Layout, by the C layout rules (docs/idl.md §5), computed without ctypes."""
    enums = {e.name for e in module.enums}
    out: dict[str, Layout] = {}
    for s in module.structs:
        offset, align = 0, 1
        offsets: list[tuple[str, int]] = []
        for f in s.fields:
            if f.type_name in PRIMITIVES:
                size = falign = PRIMITIVES[f.type_name].size
            elif f.type_name in enums:
                size = falign = ENUM_SIZE
            else:
                size, falign = out[f.type_name].size, out[f.type_name].align
            for d in f.dims:
                size *= d
            offset = _round_up(offset, falign)
            offsets.append((f.name, offset))
            offset += size
            align = max(align, falign)
        out[s.name] = Layout(_round_up(offset, align), align, tuple(offsets))
    return out


def schema_hashes(module: Module) -> dict[str, str]:
    """Hash of each type's full definition (nested types expanded). Any change to
    a name, type, order, array size, or enum value changes the hash."""
    canon: dict[str, str] = {}
    for e in module.enums:
        canon[e.name] = f"enum {module.scoped(e.name)}{{" + ",".join(f"{n}={v}" for n, v in e.members) + "}"
    for s in module.structs:
        parts: list[str] = []
        for f in s.fields:
            t = canon.get(f.type_name, f.type_name)
            parts.append(f"{t} {f.name}" + "".join(f"[{d}]" for d in f.dims))
        canon[s.name] = f"struct {module.scoped(s.name)}{{" + ";".join(parts) + "}"
    return {name: hashlib.sha256(text.encode()).hexdigest()[:16] for name, text in canon.items()}


# --- Python code generation ------------------------------------------------------------


def _ctype_expr(f: Field, enums: set[str]) -> str:
    """The ctypes type expression for a field, as Python source (arrays as `T * N`)."""
    if f.type_name in PRIMITIVES:
        base = f"ctypes.{PRIMITIVES[f.type_name].ctype}"
    elif f.type_name in enums:
        base = "ctypes.c_uint32"  # IDL enum: 32-bit
    else:
        base = f.type_name
    for d in reversed(f.dims):
        base = f"({base} * {d})"
    return base.removeprefix("(").removesuffix(")") if f.dims and len(f.dims) == 1 else base


def _py_type(f: Field, enums: set[str]) -> str:
    """The Python type a reader of this field gets from ctypes (enums come back as int)."""
    if f.type_name in PRIMITIVES:
        ctype = PRIMITIVES[f.type_name].ctype
        base = "bool" if ctype == "c_bool" else "bytes" if ctype == "c_char" else "float" if ctype in ("c_float", "c_double") else "int"
    elif f.type_name in enums:
        base = "int"
    else:
        base = f.type_name
    for _ in f.dims:
        base = f"Sequence[{base}]"
    return base


def generate_python(module: Module, source_name: str) -> str:
    """The source of larry.messages: one IntEnum per enum, one Message per struct, and the registries.

    `source_name` is the IDL path written into the header comment. The output
    is deterministic, so `larry gen --check` can compare it with the file.
    """
    lays, hashes = layouts(module), schema_hashes(module)
    enums = {e.name for e in module.enums}
    names = [e.name for e in module.enums] + [s.name for s in module.structs]
    names += ["EVENT_REGISTRY", "REGISTRY"]
    out = [
        f"# Generated by larry.idl.generator from {source_name} -- do not edit.",
        f'"""Messages of IDL module `{module.name}`. Edit {source_name}, then run `uv run larry gen`."""',
        "",
        "# Each struct declares its field types for the type checker; ctypes creates the",
        "# fields from _fields_ in Structure.__init__, which the rule below cannot see.",
        "# Arrays are typed as Sequence: they index and iterate like one.",
        "# pyright: reportUninitializedInstanceVariable=false",
        "",
        "import ctypes",
        "from collections.abc import Sequence",
        "from enum import IntEnum",
        "from typing import ClassVar",
        "",
        "from larry.core.message import Message",
        "",
        f"__all__ = {sorted(names)!r}",
        "",
    ]
    for e in module.enums:
        out += ["", f"class {e.name}(IntEnum):", f'    """{e.comment or module.scoped(e.name)}"""', ""]
        out += [f"    {n} = {v}" for n, v in e.members]
        out += [""]
    for s in module.structs:
        lay = lays[s.name]
        doc = s.comment or module.scoped(s.name)
        out += ["", f"class {s.name}(Message):", f'    """{doc}', "", f"    {module.scoped(s.name)}: {lay.size} bytes, align {lay.align}.", '    """', ""]
        out.append("    _fields_ = [")
        for f in s.fields:
            note = f"  # {f.comment}" if f.comment else ""
            enum_note = f"  # {f.type_name}" if f.type_name in enums and not note else ""
            out.append(f'        ("{f.name}", {_ctype_expr(f, enums)}),{note}{enum_note}')
        out += [
            "    ]",
            f'    IDL_NAME: ClassVar[str] = "{module.scoped(s.name)}"',
            f'    SCHEMA_HASH: ClassVar[str] = "{hashes[s.name]}"',
            f"    SIZE: ClassVar[int] = {lay.size}",
            f"    ALIGN: ClassVar[int] = {lay.align}",
            f"    OFFSETS: ClassVar[dict[str, int]] = {dict(lay.offsets)!r}",
            "",
            *[f"    {f.name}: {_py_type(f, enums)}" for f in s.fields],
            "",
        ]
    out += [
        "",
        "# IDL scoped name -> class, for recorders and replayers.",
        "REGISTRY: dict[str, type[Message]] = {",
        *[f'    "{module.scoped(s.name)}": {s.name},' for s in module.structs],
        "}",
        "EVENT_REGISTRY: dict[str, type[IntEnum]] = {",
        *[f'    "{module.scoped(e.name)}": {e.name},' for e in module.enums],
        "}",
        "",
    ]
    return "\n".join(out)


def main(argv: list[str] | None = None) -> None:
    """`larry gen`: write the generated messages, or with `--check` exit 1 if the file is out of date."""
    parser = argparse.ArgumentParser(prog="larry gen", description="Generate Python messages from OMG IDL (subset).")
    parser.add_argument("source", nargs="?", type=Path, default=DEFAULT_SOURCE)
    parser.add_argument("-o", "--output", type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument("--check", action="store_true", help="exit 1 if the output is out of date")
    args = parser.parse_args(argv)

    try:
        module = parse(args.source.read_text())
    except IdlError as e:
        sys.exit(f"{args.source}:{e}")
    rel = args.source.resolve().relative_to(ROOT) if args.source.resolve().is_relative_to(ROOT) else args.source
    code = generate_python(module, str(rel))
    if args.check:
        if not args.output.exists() or args.output.read_text() != code:
            sys.exit(f"{args.output} is out of date; run: uv run larry gen")
        return
    args.output.write_text(code)
    print(f"wrote {args.output}")

