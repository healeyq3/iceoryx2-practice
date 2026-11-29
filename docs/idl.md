# Message definitions (IDL)

## 1 Problem

Messages are defined once and used by every node, every transport, every recording, and (later) every language.
The definition must fix the memory layout, because iceoryx2 shares the bytes directly.
iceoryx2 matches a payload across processes by **type name, size, and alignment**.

## 2 Candidates

The same message, `BrakeCommand`, in each candidate.

**OMG IDL (subset).** The DDS / ROS 2 standard syntax. Fixed-size types only.
```idl
module larry {
  struct BrakeCommand {
    boolean engaged;
    double  distance_in_meters;
  };
};
```

**FlatBuffers.** A schema language plus a serialized, in-place-readable buffer format.
```fbs
namespace larry;
table BrakeCommand {
  engaged: bool;
  distance_in_meters: double;
}
```

**MAVLink XML.** A given: it defines the messages on the bridges (`about-larry.md` R-I-01).
```xml
<message id="..." name="BRAKE_COMMAND">
  <field type="uint8_t" name="engaged">...</field>
  <field type="float" name="distance">...</field>
</message>
```

## 3 Comparison

| Criterion | OMG IDL subset → C-layout structs | FlatBuffers | MAVLink XML |
|---|---|---|---|
| Layout in shared memory | the struct *is* the bytes | serialized buffer; read in place | serialized, packed wire format |
| Python write | fill a struct (zero-copy possible: E-01) | built on the heap, then copied in (iceoryx2 `loan_flatbuffer`) | packed into bytes |
| Python read | view or copy of the struct | in place via `memoryview`; field access through accessor methods | unpacked |
| Variable-size data (lists, strings) | no | yes | limited (fixed arrays) |
| Schema evolution (add a field, keep old data readable) | no: a new field changes size and layout | yes: designed for it | extensions only |
| Codegen for other languages | we write it | `flatc` (official, all languages) | `pymavlink` / `mavgen` |
| Fit with our `Message` and ports | direct (current code) | new port kind (`Flatbuffer[T]`) | bridges only |

## 4 Decision

1. **Mission-unit messages: OMG IDL subset**, with our own generator (`larry.idl.generator`). Reasons:
   - It matches iceoryx2's primary model: a fixed-layout struct in shared memory.
   - All Larry messages are fixed-size. The largest planned one is a 72-bin lidar scan.
   - Writing the generator makes the layout rules explicit and testable (§5).
2. **MAVLink XML stays on the bridges.** The bridges translate between the two.
3. **FlatBuffers for a message that needs variable size**, if one appears (a detection list, a point cloud). It is a second port kind, not a replacement.

### Schema evolution and replay

This is the cost of fixed layouts. A recording from last month must still replay after a field changes.
- The generator computes a **schema hash** for each message, from its full definition (names, types, order, nested types).
- Recordings store the hash of every message type they use (`larry.record.recording`).
- A replay with a different hash fails at once with a clear error. It does not misread bytes.
- A migration can then convert old recordings. This is explicit work, but it is not silent corruption.

## 5 The subset

Supported:
- `module` (one level), `struct`, `enum`
- Primitive types: `boolean`, `octet`, `char`, `int8`…`int64`, `uint8`…`uint64`, `short`, `long`, `long long` and their `unsigned` forms, `float`, `double`
- Fixed arrays (`float position[2];`), nested structs, and enum fields (4 bytes)
- `@value(n)` on enumerators (IDL 4.2). Enums with values double as event types (`IntEnum`).
- Comments (`//`, `/* */`)

Rejected with an error: `string`, `wstring`, `sequence`, `map`, `any`, `union`, `typedef`, inheritance.

Layout rules (C, as `#[repr(C)]` and ctypes):
- Fields stay in order. Each field starts at a multiple of its alignment.
- A struct's alignment is the largest field alignment. Its size rounds up to its alignment.
- An array has its element's alignment and `N ×` its size.

The generator computes the layout itself, and a test checks that ctypes agrees (`tests/test_idl.py`).
A second language (talos, E-10) must reproduce the same sizes and offsets.

Type names: `larry::BrakeCommand` (IDL scoped name). iceoryx2 uses this name to match types across languages.
