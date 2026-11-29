"""Generate .pyi stubs for the iceoryx2 Python package.

The package is mostly a compiled PyO3 extension (iceoryx2._iceoryx2) that ships
without type information, and mypy's stubgen skips its classes (their
__module__ is "builtins"). This script builds a stub by:

1. Introspecting every class/function exported by the native module.
2. Copying the annotated signatures of the pure-Python methods that
   iceoryx2/*_extensions.py monkeypatches onto those classes (e.g.
   RequestMutUninit.write_payload -> RequestMut), fixing a few upstream
   annotation mistakes along the way.
3. Applying return types for native methods. These were verified at runtime
   against iceoryx2 0.10.1. Re-check them when upgrading.
4. Mirroring the pure-Python modules as .pyi, with a few exact-text fixes
   (MIRROR_FIXES; the generator fails if one no longer applies).

Anything not covered falls back to Any.

Usage: uv run python scripts/gen_iceoryx2_stubs.py [--out-dir DIR]

The committed copy in typings/ is checked by tests/test_stubs_fresh.py.
"""

import argparse
import ast
import importlib.metadata
import inspect
import keyword
import textwrap
from pathlib import Path
from types import ModuleType
from typing import override

import iceoryx2  # noqa: F401  # pyright: ignore[reportUnusedImport]  # importing applies the extension monkeypatches
import iceoryx2._iceoryx2 as native
import iceoryx2.blackboard_extensions as bb_ext
import iceoryx2.publish_subscribe_extensions as ps_ext
import iceoryx2.request_response_extensions as rr_ext

EXT_MODULES: list[ModuleType] = [bb_ext, ps_ext, rr_ext]
DEFAULT_OUT_DIR = Path(__file__).resolve().parent.parent / "typings" / "iceoryx2"
VERSION = importlib.metadata.version("iceoryx2")

# --- Native return types (verified at runtime) -------------------------------

# Builder classes: create*/open* produce TARGET; every other method returns the
# builder itself (fluent setters).
BUILDERS: dict[str, str] = {
    "NodeBuilder": "Node",
    "ServiceBuilderRequestResponse": "PortFactoryRequestResponse",
    "ServiceBuilderPublishSubscribe": "PortFactoryPublishSubscribe",
    "ServiceBuilderEvent": "PortFactoryEvent",
    "PortFactoryClient": "Client",
    "PortFactoryServer": "Server",
    "PortFactoryPublisher": "Publisher",
    "PortFactorySubscriber": "Subscriber",
    "PortFactoryListener": "Listener",
    "PortFactoryNotifier": "Notifier",
    "WaitSetBuilder": "WaitSet",
    "ServiceBuilderBlackboardCreator": "PortFactoryBlackboard",
    "ServiceBuilderBlackboardOpener": "PortFactoryBlackboard",
    "PortFactoryWriter": "Writer",
    "PortFactoryReader": "Reader",
}

RETURNS: dict[str, str] = {
    "Node.service_builder": "ServiceBuilder",
    "Node.wait": "None",
    "ServiceBuilder.event": "ServiceBuilderEvent",
    "PortFactoryRequestResponse.client_builder": "PortFactoryClient",
    "PortFactoryRequestResponse.server_builder": "PortFactoryServer",
    "PortFactoryPublishSubscribe.publisher_builder": "PortFactoryPublisher",
    "PortFactoryPublishSubscribe.subscriber_builder": "PortFactorySubscriber",
    "PortFactoryEvent.listener_builder": "PortFactoryListener",
    "PortFactoryEvent.notifier_builder": "PortFactoryNotifier",
    "RequestMut.send": "PendingResponse",
    "ResponseMut.send": "None",
    "SampleMut.send": "int",
    "Server.receive": "ActiveRequest | None",
    "PendingResponse.receive": "Response | None",
    "Subscriber.receive": "Sample | None",
    "Notifier.notify": "int",
    "Notifier.notify_with_custom_event_id": "int",
    "Listener.try_wait": "list[EventActivation]",
    "Listener.timed_wait": "list[EventActivation]",
    "Listener.blocking_wait": "list[EventActivation]",
    "PortFactoryBlackboard.writer_builder": "PortFactoryWriter",
    "PortFactoryBlackboard.reader_builder": "PortFactoryReader",
    "FileDescriptor.non_owning_new": "FileDescriptor",
    "WaitSet.attach_notification": "WaitSetGuard",
    "WaitSet.attach_notification_fd": "WaitSetGuard",
    "WaitSet.attach_deadline": "WaitSetGuard",
    "WaitSet.attach_deadline_fd": "WaitSetGuard",
    "WaitSet.attach_interval": "WaitSetGuard",
    "WaitSet.wait_and_process": "tuple[list[WaitSetAttachmentId], WaitSetRunResult]",
    "WaitSet.wait_and_process_with_timeout": "tuple[list[WaitSetAttachmentId], WaitSetRunResult]",
    "WaitSetAttachmentId.has_event_from": "bool",
    "WaitSetAttachmentId.has_missed_deadline": "bool",
    "Duration.as_nanos": "int",
    "Duration.as_micros": "int",
    "Duration.as_millis": "int",
    "Duration.as_secs": "int",
    "Duration.as_secs_f64": "float",
}

# Property types: "Class.attr" (checked first) or bare attribute name (any class).
PROPERTIES: dict[str, str] = {
    "EventActivation.id": "EventId",
    "EventActivation.count": "int",
    "EventId.as_value": "int",
    "EntryHandle.entry_id": "EventId",
    "EntryHandleMut.entry_id": "EventId",
    "is_connected": "bool",
    "has_response": "bool",
    "has_requests": "bool",
    "has_disconnect_hint": "bool",
    "number_of_server_connections": "int",
    "payload_ptr": "int",
    "user_header_ptr": "int",
}

# --- Fixes for upstream annotations in *_extensions.py ------------------------

# These take a ctypes *instance* (they ctypes.byref()/addressof() it) but are
# annotated Type[...]. Value: the parameters concerned (None = all).
TAKES_INSTANCE: dict[str, frozenset[str] | None] = {
    "write_payload": None,
    "write_request_payload": None,
    "write_response_payload": None,
    "send_copy": None,
    "send_request_copy": None,
    "send_response_copy": None,
    "update_with_copy_on_entry_handle": None,
    "update_with_copy_on_entry_value": None,
    "add": None,  # blackboard key and default value
    "entry_handle": frozenset({"key"}),
    "entry_handle_mut": frozenset({"key"}),
}

# Blackboard keys and values may be scalar ctypes (c_uint64 keys are the book's
# example; key_cmp handles them), not only Structures.
CTYPE_BOUND = "ctypes.Structure | ctypes._SimpleCData[Any]"
TYPEVAR_FIXES: dict[str, str] = {
    "K": f'K = TypeVar("K", bound={CTYPE_BOUND})',
    "V": f'V = TypeVar("V", bound={CTYPE_BOUND})',
}

# Exact-text fixes to the mirrored pure-Python modules: (old, new), each must match once.
MIRROR_FIXES: dict[str, list[tuple[str, str]]] = {
    "blackboard_extensions": [
        ('K = TypeVar("K", bound=ctypes.Structure)', TYPEVAR_FIXES["K"]),
        ('V = TypeVar("V", bound=ctypes.Structure)', TYPEVAR_FIXES["V"]),
        (
            "class BlackboardValue:",
            "class BlackboardValue:\n    data: bytes\n    size: int",
        ),
        (
            '    def decode_as(self, ct_type):\n        """Interpret the raw bytes as a ctypes type."""\n'
            "        return ct_type.from_buffer_copy(self.data)\n\n\ndef get(",
            '    def decode_as(self, ct_type: Type[V]) -> V:\n        """Interpret the raw bytes as a ctypes type."""\n'
            "        return ct_type.from_buffer_copy(self.data)\n\n\ndef get(",
        ),
    ],
}

EXT_RETURN_FIXES: dict[str, str] = {
    "ServiceBuilder.request_response": "ServiceBuilderRequestResponse",
    "ServiceBuilderRequestResponse.request_header": "ServiceBuilderRequestResponse",
    "ServiceBuilderRequestResponse.response_header": "ServiceBuilderRequestResponse",
    "ServiceBuilderPublishSubscribe.flatbuffer_schema_path": "ServiceBuilderPublishSubscribe",
    "SampleMut.send": "int",
    "Publisher.send_copy": "int",
    "ActiveRequest.send_copy": "None",
    "EntryHandleMut.update_with_copy": "None",
}

# Names an annotation may reference; anything else (e.g. upstream's undefined
# BlackboardValue) is replaced with Any.
KNOWN_NAMES = {n for n in dir(native) if not n.startswith("_")} | {
    "Any", "Callable", "Type", "TypeVar", "overload", "ctypes", "flatbuffers",
    "Slice", "Flatbuffer", "BlackboardValue", "bool", "int", "float", "str", "bytes", "list", "dict", "tuple", "None",
}


class _ReplaceUnknownNames(ast.NodeTransformer):
    @override
    def visit_Name(self, node: ast.Name) -> ast.Name:
        return node if node.id in KNOWN_NAMES else ast.Name("Any")


KEEP_DUNDERS = {"__call__", "__eq__", "__len__", "__iter__", "__getitem__", "__enter__", "__exit__"}

# --- Extension-module source parsing -----------------------------------------


def parse_ext_modules() -> tuple[dict[tuple[str, str], list[ast.FunctionDef]], list[str]]:
    """Map (module_name, func_name) -> FunctionDefs, and collect TypeVar lines."""
    funcs: dict[tuple[str, str], list[ast.FunctionDef]] = {}
    typevars: dict[str, str] = {}
    for mod in EXT_MODULES:
        tree = ast.parse(Path(inspect.getfile(mod)).read_text())
        for node in tree.body:
            if isinstance(node, ast.FunctionDef):
                funcs.setdefault((mod.__name__, node.name), []).append(node)
            elif (
                isinstance(node, ast.Assign)
                and isinstance(node.value, ast.Call)
                and isinstance(node.value.func, ast.Name)
                and node.value.func.id == "TypeVar"
            ):
                target = node.targets[0]
                assert isinstance(target, ast.Name)
                typevars.setdefault(target.id, TYPEVAR_FIXES.get(target.id, ast.unparse(node)))
                KNOWN_NAMES.add(target.id)
    return funcs, list(typevars.values())


def is_overload(fn: ast.FunctionDef) -> bool:
    return any(isinstance(d, ast.Name) and d.id == "overload" for d in fn.decorator_list)


def render_ext_method(
    attr: str, qual: str, defs: list[ast.FunctionDef], func_name: str
) -> list[str]:
    overloads = [d for d in defs if is_overload(d)]
    chosen = overloads or defs[-1:]
    lines: list[str] = []
    for d in chosen:
        fn = ast.FunctionDef(
            name=attr,
            args=d.args,
            body=[ast.Expr(ast.Constant(...))],
            decorator_list=[ast.Name("overload")] if overloads else [],
            returns=d.returns,
            type_params=[],
        )
        args = fn.args.args
        if args:
            args[0] = ast.arg(arg="self")
        if func_name in TAKES_INSTANCE:
            which = TAKES_INSTANCE[func_name]
            for a in args[1:]:
                if which is not None and a.arg not in which:
                    continue
                ann = a.annotation
                if isinstance(ann, ast.Subscript) and isinstance(ann.value, ast.Name) and ann.value.id == "Type":
                    a.annotation = ann.slice
        if qual in EXT_RETURN_FIXES:
            fn.returns = ast.parse(EXT_RETURN_FIXES[qual], mode="eval").body
        elif fn.returns is None:
            fn.returns = ast.Name("Any")
        fixer = _ReplaceUnknownNames()
        for a in [*args, *fn.args.kwonlyargs, fn.args.vararg, fn.args.kwarg]:
            if a is not None and a.annotation is not None:
                a.annotation = fixer.visit(a.annotation)
        fn.returns = fixer.visit(fn.returns)
        lines += textwrap.indent(ast.unparse(ast.fix_missing_locations(fn)), "    ").splitlines()
    return lines


# --- Native signature rendering ----------------------------------------------


def params(obj: object, *, first: str | None) -> str:
    sig = getattr(obj, "__text_signature__", None)
    out = [first] if first else []
    if not sig:
        return ", ".join(out + ["*args: Any", "**kwargs: Any"])
    parts = [p.strip() for p in sig.strip()[1:-1].split(",") if p.strip()]
    if parts and parts[0].startswith("$"):
        parts = parts[1:]
    for p in parts:
        if p in ("/", "*"):
            out.append(p)
        elif p.startswith("*"):
            out.append(p + ": Any")
        elif "=" in p:
            out.append(f"{p.split('=', 1)[0].strip()}: Any = ...")
        else:
            out.append(f"{p}: Any")
    return ", ".join(out)


def native_return(cls_name: str, attr: str, *, static: bool) -> str:
    qual = f"{cls_name}.{attr}"
    if qual in RETURNS:
        return RETURNS[qual]
    if static and (attr == "new" or attr.startswith("from_")):
        return cls_name
    if cls_name in BUILDERS:
        return BUILDERS[cls_name] if attr.startswith(("create", "open")) else cls_name
    return "Any"


def emit_class(
    name: str, cls: type[object], ext_funcs: dict[tuple[str, str], list[ast.FunctionDef]]
) -> list[str]:
    header = f"class {name}(Exception):" if issubclass(cls, BaseException) else f"class {name}:"
    body: list[str] = []
    # Sorted: PyO3 class dicts come out in a different order every run.
    attrs: dict[str, object] = dict(vars(cls))
    for attr, val in sorted(attrs.items()):
        if attr.startswith("_") and attr not in KEEP_DUNDERS:
            continue
        if keyword.iskeyword(attr):
            continue
        qual = f"{name}.{attr}"
        if inspect.isfunction(val) and val.__module__.startswith("iceoryx2."):
            defs = ext_funcs.get((val.__module__, val.__name__))
            if defs:
                body += render_ext_method(attr, qual, defs, val.__name__)
                continue
        kind = type(val).__name__
        if isinstance(val, staticmethod):
            ret = native_return(name, attr, static=True)
            body += ["    @staticmethod", f"    def {attr}({params(val.__func__, first=None)}) -> {ret}: ..."]
        elif isinstance(val, classmethod) or kind == "classmethod_descriptor":
            body += ["    @classmethod", f"    def {attr}(cls, *args: Any, **kwargs: Any) -> {name}: ..."]
        elif kind in ("getset_descriptor", "member_descriptor") or isinstance(val, property):
            body += ["    @property", f"    def {attr}(self) -> {PROPERTIES.get(qual, PROPERTIES.get(attr, 'Any'))}: ..."]
        elif callable(val):
            ret = native_return(name, attr, static=False)
            body.append(f"    def {attr}({params(val, first='self')}) -> {ret}: ...")
        else:
            # Enum variants and other class-level constants.
            body.append(f"    {attr}: {name if isinstance(val, cls) else 'Any'}")
    return [header] + (body or ["    ..."]) + [""]


def generate(out_dir: Path) -> None:
    header = f"# Auto-generated by scripts/gen_iceoryx2_stubs.py from iceoryx2 {VERSION} -- do not edit."
    ext_funcs, typevars = parse_ext_modules()
    out = [
        header,
        "# pyright: basic",
        "import ctypes",
        "from typing import Any, Callable, Type, TypeVar, overload",
        "",
        "import flatbuffers",
        "",
        "from .blackboard_extensions import BlackboardValue",
        "from .flatbuffer import Flatbuffer",
        "from .slice import Slice",
        "",
        *typevars,
        "",
    ]
    for name in sorted(n for n in dir(native) if not n.startswith("_")):
        obj = getattr(native, name)
        if inspect.isclass(obj):
            out += emit_class(name, obj, ext_funcs)
        elif callable(obj):
            out += [f"def {name}({params(obj, first=None)}) -> Any: ...", ""]
        else:
            out += [f"{name}: Any", ""]
    out_dir.mkdir(parents=True, exist_ok=True)
    stub = out_dir / "_iceoryx2.pyi"
    stub.write_text("\n".join(out))
    print(f"Wrote {stub}")

    # A stub package in typings/ shadows the real package entirely, so the
    # pure-Python modules (including __init__) must be mirrored as .pyi too.
    for src in Path(native.__file__).parent.glob("*.py"):
        dst = out_dir / (src.stem + ".pyi")
        text = src.read_text()
        for old, new in MIRROR_FIXES.get(src.stem, []):
            assert text.count(old) == 1, f"{src.name}: fix no longer applies: {old!r}"
            text = text.replace(old, new)
        dst.write_text(f"{header}\n# pyright: basic\n" + text)
        print(f"Wrote {dst}")


def main() -> None:
    parser = argparse.ArgumentParser(description=(__doc__ or "").splitlines()[0])
    parser.add_argument("--out-dir", type=Path, default=DEFAULT_OUT_DIR)
    generate(parser.parse_args().out_dir)


if __name__ == "__main__":
    main()
