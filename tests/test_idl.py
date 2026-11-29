"""Step 3a: the IDL generator (docs/idl.md)."""

import ctypes
import subprocess
import sys

import pytest

from larry import messages
from larry.idl.generator import DEFAULT_OUTPUT, DEFAULT_SOURCE, IdlError, generate_python, layouts, parse, schema_hashes
from larry.core.message import Message


def test_generated_messages_are_fresh() -> None:
    result = subprocess.run([sys.executable, "-m", "larry.cli", "gen", "--check"], capture_output=True, text=True)
    assert result.returncode == 0, result.stderr


@pytest.mark.parametrize("cls", list(messages.REGISTRY.values()), ids=lambda c: c.__name__)
def test_generator_layout_matches_ctypes(cls: type[Message]) -> None:
    # The generator computes layout from C rules without ctypes. A second
    # language must match these same numbers.
    assert ctypes.sizeof(cls) == getattr(cls, "SIZE")
    assert ctypes.alignment(cls) == getattr(cls, "ALIGN")
    offsets = getattr(cls, "OFFSETS")
    assert {name: getattr(cls, name).offset for name, *_ in cls._fields_} == offsets


def test_type_name_is_idl_scoped_name() -> None:
    from iceoryx2.type_name import get_type_name

    assert get_type_name(messages.Distance) == "larry::Distance"  # what iceoryx2 matches on


def src(body: str) -> str:
    return f"module m {{ {body} }};"


# --- layout rules ---------------------------------------------------------------


def lay(body: str) -> dict[str, tuple[int, int, dict[str, int]]]:
    return {n: (lo.size, lo.align, dict(lo.offsets)) for n, lo in layouts(parse(src(body))).items()}


def test_padding_before_wider_field_and_at_end() -> None:
    assert lay("struct S { boolean b; double d; char c; };") == {"S": (24, 8, {"b": 0, "d": 8, "c": 16})}


def test_nested_struct_aligns_to_its_own_alignment() -> None:
    got = lay("struct In { octet a; uint32 b; }; struct Out { char c; In inner; uint16 tail; };")
    assert got["In"] == (8, 4, {"a": 0, "b": 4})
    assert got["Out"] == (16, 4, {"c": 0, "inner": 4, "tail": 12})


def test_arrays_and_multiword_types() -> None:
    got = lay("struct S { unsigned short x[3]; unsigned long long y; long z[2][2]; };")
    assert got == {"S": (32, 8, {"x": 0, "y": 8, "z": 16})}


def test_enum_field_is_four_bytes() -> None:
    assert lay("enum E { A, B }; struct S { octet o; E e; };") == {"S": (8, 4, {"o": 0, "e": 4})}


def test_layout_matches_ctypes_for_tricky_struct() -> None:
    module = parse(src("struct In { octet a; uint32 b; }; struct Out { char c; In inner[2]; boolean f; double d; };"))
    ns: dict[str, object] = {}
    exec(generate_python(module, "test"), ns)  # noqa: S102  (our own generated code)
    out = ns["Out"]
    assert isinstance(out, type)
    assert ctypes.sizeof(out) == layouts(module)["Out"].size
    fields: list[tuple[str, object]] = getattr(out, "_fields_")
    assert {n: getattr(out, n).offset for n, _ in fields} == dict(layouts(module)["Out"].offsets)


# --- enums ------------------------------------------------------------------------


def test_enum_values_default_sequential_and_value_annotation() -> None:
    m = parse(src("enum E { A, @value(10) B, C };"))
    assert m.enums[0].members == (("A", 0), ("B", 10), ("C", 11))


def test_enum_duplicate_values_rejected() -> None:
    with pytest.raises(IdlError, match="duplicate values"):
        parse(src("enum E { @value(1) A, @value(1) B };"))


# --- the subset: rejected constructs ------------------------------------------------


@pytest.mark.parametrize(
    "body,match",
    [
        ("struct S { string name; };", "'string' is not in the supported subset"),
        ("struct S { sequence<float> xs; };", "'sequence' is not in the supported subset"),
        ("struct S { long double x; };", "'long double' is not in the supported subset"),
        ("union U { };", "'union' is not in the supported subset"),
        ("struct B { octet a; }; struct S : B { octet b; };", "inheritance"),
        ("struct S { Missing m; };", "unknown type 'Missing'"),
        ("struct S { T t; }; struct T { octet a; };", "must be defined before"),
        ("struct S { float x[0]; };", "positive integer"),
        ("struct S { };", "has no fields"),
    ],
)
def test_rejected(body: str, match: str) -> None:
    with pytest.raises(IdlError, match=match):
        parse(src(body))


def test_error_has_line_number() -> None:
    with pytest.raises(IdlError, match="line 3: 'string'"):
        parse("module m {\n  struct S {\n    string s;\n  };\n};")


# --- schema hash: the replay safety net ------------------------------------------------


def hashes(body: str) -> dict[str, str]:
    return schema_hashes(parse(src(body)))


def test_hash_is_stable_and_ignores_comments_and_whitespace() -> None:
    a = hashes("struct S { double x; float y; };")
    b = hashes("// note\nstruct S {\n  double x;  // metres\n  float y;\n};")
    assert a == b


@pytest.mark.parametrize(
    "changed",
    [
        "struct S { double x; double y; };",  # type
        "struct S { double x; float z; };",  # name
        "struct S { float y; double x; };",  # order
        "struct S { double x; float y; float w; };",  # added field
    ],
)
def test_hash_changes_with_definition(changed: str) -> None:
    assert hashes("struct S { double x; float y; };")["S"] != hashes(changed)["S"]


def test_hash_covers_nested_types() -> None:
    a = hashes("enum E { @value(1) A }; struct S { E e; };")
    b = hashes("enum E { @value(2) A }; struct S { E e; };")
    assert a["S"] != b["S"]


def test_source_paths() -> None:
    assert DEFAULT_SOURCE.name == "larry.idl" and DEFAULT_OUTPUT.name == "messages.py"
