#!/usr/bin/env python3
"""Generate the C++ that turns a vehicle's CAN frames into its protobuf messages.

Usage: gen_decoders.py <car.dbc> <ksu_can.proto> <out dir>

Writes ksu_can_decode.hpp / .cpp: a ksu_can::Decoder whose decode() switches on the frame
ID, unpacks the frame with cantools' generated C (can_frames.c, from
`cantools generate_c_source --database-name can_frames`), and sets the typed fields of that
message's class from ksu_can.proto (dbc_to_proto.py, compiled by protoc).

Values follow the Python logger, which decodes with cantools and sets fields from the
decoded dict (py_data_acq common/protobuf_helpers.py):
- float fields get the physical value, raw * scale + offset;
- string fields (signals with choices) get the choice name, or the value as a number;
- bool fields are true when the value is nonzero;
- integer fields get raw + offset (truncated when the offset isn't whole);
- in multiplexed messages, only the signals of the active multiplexer value are set.
"""
import re
import sys
from pathlib import Path

import cantools
from cantools.database.can.c_source import camel_to_snake_case

DATABASE = "can_frames"

# protoc appends "_" to C++ names that are keywords
CPP_KEYWORDS = set("""
alignas alignof and and_eq asm auto bitand bitor bool break case catch char char8_t char16_t
char32_t class compl concept const consteval constexpr constinit const_cast continue co_await
co_return co_yield decltype default delete do double dynamic_cast else enum explicit export
extern false float for friend goto if inline int long mutable namespace new noexcept not
not_eq nullptr operator or or_eq private protected public register reinterpret_cast requires
return short signed sizeof static static_assert static_cast struct switch template this
thread_local throw true try typedef typeid typename union unsigned using virtual void volatile
wchar_t while xor xor_eq NULL
""".split())

CPP_INT_TYPES = {"int32": "int32_t", "int64": "int64_t", "uint32": "uint32_t", "uint64": "uint64_t"}


def cpp_name(name: str) -> str:
    return name + "_" if name in CPP_KEYWORDS else name


def field_name(signal_name: str) -> str:
    # dbc_to_proto.py's create_field_name
    return signal_name.replace(" ", "_").replace("(", "").replace(")", "")


def parse_proto(path: Path) -> dict[str, dict[str, str]]:
    """{message: {field: type}} from the generated ksu_can.proto (a flat, regular file)."""
    messages: dict[str, dict[str, str]] = {}
    current = None
    for line in path.read_text().splitlines():
        if m := re.match(r"\s*message\s+(\w+)\s*\{", line):
            current = messages.setdefault(m.group(1), {})
        elif current is not None and (m := re.match(r"\s*(\w+)\s+(\w+)\s*=\s*\d+\s*;", line)):
            current[m.group(2)] = m.group(1)
        elif line.strip() == "}":
            current = None
    return messages


def literal(value) -> str:
    """A C++ double literal that round-trips the Python value."""
    text = repr(float(value))
    return text if any(c in text for c in ".en") else text + ".0"


def string_literal(text: str) -> str:
    out = []
    for ch in text:
        if ch in '"\\':
            out.append("\\" + ch)
        elif 32 <= ord(ch) < 127:
            out.append(ch)
        else:
            out.extend(f'\\x{b:02x}""' for b in ch.encode())
    return '"' + "".join(out) + '"'


def embed(path: Path) -> str:
    """A file as an unsigned char array initializer, 24 values a line."""
    data = path.read_bytes()
    rows = (", ".join(str(b) for b in data[i:i + 24]) for i in range(0, len(data), 24))
    return "\n  " + ",\n  ".join(rows) + ",\n"


def whole(value) -> bool:
    return float(value).is_integer()


def physical(raw: str, signal) -> str:
    # cantools: raw_value * scale + offset, in double
    if signal.scale == 1 and signal.offset == 0:
        return f"static_cast<double>({raw})"
    return f"static_cast<double>({raw}) * {literal(signal.scale)} + {literal(signal.offset)}"


def integer(raw: str, signal, ctype: str) -> str:
    # cantools keeps raw + offset an integer when the offset is whole; protobuf then
    # truncates a fractional one
    if whole(signal.offset):
        offset = int(signal.offset)
        expr = f"static_cast<{ctype}>({raw})"
        return expr if offset == 0 else f"static_cast<{ctype}>({expr} + {offset})"
    return f"static_cast<{ctype}>({physical(raw, signal)})"


def setter(message, signal, ftype: str, snake_msg: str, choice_fns: list[str]) -> str:
    raw = f"raw.{camel_to_snake_case(signal.name)}"
    field = cpp_name(field_name(signal.name).lower())
    if ftype in ("float", "double"):
        return f"m.set_{field}(static_cast<{ftype}>({physical(raw, signal)}));"
    if ftype == "bool":
        return f"m.set_{field}({integer(raw, signal, 'int64_t')} != 0);"
    if ftype in CPP_INT_TYPES:
        return f"m.set_{field}({integer(raw, signal, CPP_INT_TYPES[ftype])});"
    if ftype == "string":
        fn = f"choice_{snake_msg}_{camel_to_snake_case(signal.name)}"
        cases = "\n".join(
            f"    case {int(key)}: return {string_literal(str(name))};"
            for key, name in sorted((signal.choices or {}).items(), key=lambda kv: int(kv[0])))
        value = integer("raw", signal, "int64_t")
        choice_fns.append(
            f"std::string {fn}(int64_t raw) {{\n  switch (raw) {{\n{cases}\n"
            f"    default: return std::to_string({value});\n  }}\n}}\n")
        return f"m.set_{field}({fn}(static_cast<int64_t>({raw})));"
    raise SystemExit(f"{message.name}.{signal.name}: unsupported field type {ftype}")


def main() -> None:
    dbc_path, proto_path, out_dir = Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3])
    db = cantools.database.load_file(str(dbc_path))
    proto = parse_proto(proto_path)

    keys: dict[int, str] = {}
    choice_fns: list[str] = []
    members, cases, infos = [], [], []
    float_choices = 0

    for message in sorted(db.messages, key=lambda m: (m.is_extended_frame, m.frame_id)):
        name = message.name.lower()
        fields = proto.get(name)
        if fields is None:
            raise SystemExit(f"{message.name}: no message {name} in {proto_path}")
        key = message.frame_id | (0x80000000 if message.is_extended_frame else 0)
        if key in keys:
            raise SystemExit(f"{message.name}: frame ID 0x{message.frame_id:x} already used by {keys[key]}")
        keys[key] = message.name

        snake = camel_to_snake_case(message.name)
        cls = cpp_name(name)
        members.append(f"  ::{cls} {snake};")
        infos.append(f"  {{0x{message.frame_id:x}u, {str(message.is_extended_frame).lower()}, "
                     f"{string_literal(name)}}},")

        body = []
        for signal in message.signals:
            fname = field_name(signal.name)
            if fname not in fields:
                raise SystemExit(f"{message.name}.{signal.name}: no field {fname} in message {name}")
            if signal.choices and fields[fname] in ("float", "double"):
                float_choices += 1
            line = setter(message, signal, fields[fname], snake, choice_fns)
            if signal.multiplexer_ids:
                mux = camel_to_snake_case(signal.multiplexer_signal)
                test = " || ".join(f"raw.{mux} == {i}" for i in signal.multiplexer_ids)
                line = f"if ({test}) {{ {line} }}"
            body.append("      " + line)

        # cantools refuses a multiplexer value no signal is defined for, and so the Python
        # logger drops the frame
        checks = []
        for mux in (s for s in message.signals if s.is_multiplexer):
            ids = sorted({i for s in message.signals if s.multiplexer_signal == mux.name
                          for i in s.multiplexer_ids})
            if ids:
                known = " || ".join(f"raw.{camel_to_snake_case(mux.name)} == {i}" for i in ids)
                checks.append(f"      if (!({known})) return nullptr;\n")

        cases.append(
            f"    case 0x{key:x}u: {{  // {message.name}\n"
            f"      {DATABASE}_{snake}_t raw{{}};\n"
            f"      if ({DATABASE}_{snake}_unpack(&raw, data, len) != 0) return nullptr;\n"
            + "".join(checks) +
            f"      auto& m = m_->{snake};\n"
            f"      m.Clear();\n" + "\n".join(body) + "\n"
            f"      return &m;\n"
            f"    }}")

    header = f"""\
// Generated by codegen/gen_decoders.py from {dbc_path.name}; do not edit.
#pragma once

#include <google/protobuf/message.h>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <string_view>

namespace ksu_can {{

struct MessageInfo {{
  uint32_t id;
  bool extended;
  const char* name;  // the protobuf message; its topic is name + "_data"
}};

// Every message in the vehicle's DBC
std::span<const MessageInfo> messages();

// The DBC and ksu_can.proto this was generated from, to attach to recordings
std::string_view dbc_text();
std::string_view proto_text();

class Decoder {{
 public:
  Decoder();
  ~Decoder();
  Decoder(const Decoder&) = delete;
  Decoder& operator=(const Decoder&) = delete;

  // The frame decoded into its message, which this Decoder owns and reuses: valid until the
  // next decode() of the same ID. Null for an unknown ID or a frame shorter than its message.
  google::protobuf::Message* decode(uint32_t id, bool extended, const uint8_t* data, size_t len);

 private:
  struct Messages;
  std::unique_ptr<Messages> m_;
}};

}}  // namespace ksu_can
"""

    source = f"""\
// Generated by codegen/gen_decoders.py from {dbc_path.name}; do not edit.
#include "ksu_can_decode.hpp"

#include "ksu_can.pb.h"

extern "C" {{
#include "{DATABASE}.h"
}}

#include <string>

namespace ksu_can {{

namespace {{

constexpr unsigned char kDbc[] = {{{embed(dbc_path)}}};
constexpr unsigned char kProto[] = {{{embed(proto_path)}}};

constexpr MessageInfo kMessages[] = {{
{chr(10).join(infos)}
}};

{chr(10).join(choice_fns)}
}}  // namespace

std::span<const MessageInfo> messages() {{ return kMessages; }}
std::string_view dbc_text() {{ return {{reinterpret_cast<const char*>(kDbc), sizeof(kDbc)}}; }}
std::string_view proto_text() {{ return {{reinterpret_cast<const char*>(kProto), sizeof(kProto)}}; }}

struct Decoder::Messages {{
{chr(10).join(members)}
}};

Decoder::Decoder() : m_(std::make_unique<Messages>()) {{}}
Decoder::~Decoder() = default;

google::protobuf::Message* Decoder::decode(uint32_t id, bool extended, const uint8_t* data, size_t len) {{
  switch (extended ? (id | 0x80000000u) : id) {{
{chr(10).join(cases)}
    default:
      return nullptr;
  }}
}}

}}  // namespace ksu_can
"""

    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "ksu_can_decode.hpp").write_text(header)
    (out_dir / "ksu_can_decode.cpp").write_text(source)
    print(f"{len(db.messages)} messages; {float_choices} signals with choices on float fields")


if __name__ == "__main__":
    main()
