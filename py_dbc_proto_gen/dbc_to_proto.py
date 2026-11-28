#!/usr/bin/env python
import cantools
from cantools.database import can, conversion
import sys
import os


def create_field_name(name: str) -> str:
    replaced_text = name.replace(" ", "_")
    replaced_text = replaced_text.replace("(", "")
    replaced_text = replaced_text.replace(")", "")
    return replaced_text


def append_proto_message_from_CAN_message(file, can_msg: can.message.Message):
    # if the msg has a conversion, we know that the value with be a float
    msgname = can_msg.name
    # type and then name
    file.write("message " + msgname.lower() + " {\n")
    line_index = 0
    for sig in can_msg.signals:
        line_index += 1

        if (
            sig.is_float
            or ((sig.scale is not None) and (sig.scale != 1.0))
            or (
                type(sig.conversion)
                is not type(conversion.IdentityConversion(is_float=False))
                and not type(
                    conversion.NamedSignalConversion(
                        choices={}, scale=0, offset=0, is_float=False
                    )
                )
            )
        ):
            line = (
                "    float "
                + create_field_name(sig.name)
                + " = "
                + str(line_index)
                + ";"
            )
        elif sig.choices is not None:
            line = (
                "    string "
                + create_field_name(sig.name)
                + " = "
                + str(line_index)
                + ";"
            )
        elif sig.length == 1:
            line = (
                "    bool "
                + create_field_name(sig.name)
                + " = "
                + str(line_index)
                + ";"
            )
        elif (sig.length == 32 and not sig.is_signed):
            # values past 2^31 don't fit an int32, and protobuf rejects them (the whole frame was dropped)
            line = (
                "    uint32 "
                + create_field_name(sig.name)
                + " = "
                + str(line_index)
                + ";"
            )
        elif (sig.length > 1 and sig.length <=32):
            line = (
                "    int32 "
                + create_field_name(sig.name)
                + " = "
                + str(line_index)
                + ";"
            )
        elif (sig.length >= 32 and not sig.is_signed):
            line = (
                "    uint64 "
                + create_field_name(sig.name)
                + " = "
                + str(line_index)
                + ";"
            )
        elif (sig.length >= 32 and not sig.is_signed):
            line = (
                "    uint64 "
                + create_field_name(sig.name)
                + " = "
                + str(line_index)
                + ";"
            )
        else:
            line = (
                "    int64 "
                + create_field_name(sig.name)
                + " = "
                + str(line_index)
                + ";"
            )
        file.write(line + "\n")
    file.write("}\n\n")
    return file


# load the dbc: a file (one vehicle's DBC), or a directory holding car.dbc

if len(sys.argv) > 1:
    path_to_dbc = sys.argv[1]
else:
    path_to_dbc = os.environ.get("DBC_PATH")
full_path = path_to_dbc if os.path.isfile(path_to_dbc) else os.path.join(path_to_dbc, "car.dbc")
db = cantools.database.load_file(full_path)
with open("ksu_can.proto", "w+") as proto_file:
    proto_file.write('syntax = "proto3";\n\n')
    for msg in db.messages:
        proto_file = append_proto_message_from_CAN_message(proto_file, msg)
