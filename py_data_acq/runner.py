#!/usr/bin/env python
import asyncio

from py_data_acq.foxglove_live.foxglove_ws import HTProtobufFoxgloveServer
from py_data_acq.mcap_writer.writer import HTPBMcapWriter
import py_data_acq.common.protobuf_helpers as pb_helpers
from py_data_acq.web_server.mcap_server import MCAPServer
from py_data_acq.io_handler.can_handle import can_receiver
from py_data_acq.io_handler.serial_handle import serial_reciever

# from py_data_acq.io_handler.serial_handle import
import argparse
import os
import cantools
import logging

# TODO we may want to have a config file handling to set params such as:
#      - file save interval for MCAP file
#      - foxglove server port
#      - foxglove server ip
#      - protobuf binary schema file location and file name
#      - config to inform io handler (say for different CAN baudrates)


async def write_data_to_mcap(queue, mcap_writer):
    async with mcap_writer as mcw:
        while True:
            await mcw.write_data(queue)


async def fxglv_websocket_consume_data(queue, foxglove_server):
    async with foxglove_server as fz:
        while True:
            await fz.send_msgs_from_queue(queue)


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description="CAN to MCAP and Foxglove logger")
    # The old positional form: the directories holding ksu_can.bin and car.dbc
    parser.add_argument("bin_dir", nargs="?", default=os.environ.get("BIN_PATH"))
    parser.add_argument("dbc_dir", nargs="?", default=os.environ.get("DBC_PATH"))
    parser.add_argument("--schema", help="protobuf descriptor set (default: <bin_dir>/ksu_can.bin)")
    parser.add_argument("--dbc", help="DBC file (default: <dbc_dir>/car.dbc)")
    parser.add_argument("--recordings", default=".", help="directory for MCAP files")
    parser.add_argument("--can-interface", help="SocketCAN interface (default: the first can*, else vcan0)")
    parser.add_argument("--serial-port", help="read frames from this serial port instead of SocketCAN")
    args = parser.parse_args(argv)
    if args.schema is None:
        if args.bin_dir is None:
            parser.error("give --schema, a bin_dir or BIN_PATH")
        args.schema = os.path.join(args.bin_dir, "ksu_can.bin")
    if args.dbc is None:
        if args.dbc_dir is None:
            parser.error("give --dbc, a dbc_dir or DBC_PATH")
        args.dbc = os.path.join(args.dbc_dir, "car.dbc")
    return args


async def run(logger, args=None):
    if args is None:
        args = parse_args()

    # Init some bois
    queue1 = asyncio.Queue()
    queue2 = asyncio.Queue()

    # Load everything
    fp_proto = args.schema
    fp_dbc = args.dbc
    db = cantools.db.load_file(fp_dbc)

    # Start foxglove websocket and send message list
    list_of_msg_names, msg_pb_classes = pb_helpers.get_msg_names_and_classes()
    fx_s = HTProtobufFoxgloveServer(
        "0.0.0.0", 8765, "asdf", fp_proto, list_of_msg_names
    )

    # Set output path of mcap files
    path_to_mcap = args.recordings
    mcap_writer = HTPBMcapWriter(path_to_mcap, list_of_msg_names, True)
    mcap_server = MCAPServer(mcap_writer=mcap_writer, path=path_to_mcap)

    # Read from the serial link if one is given (or SOCKET_CAN=SERIAL), else SocketCAN
    if args.serial_port or os.environ.get("SOCKET_CAN") == "SERIAL":
        receiver_task = asyncio.create_task(
            serial_reciever(
                db, msg_pb_classes, queue1, queue2, args.serial_port or "/dev/xboi"
            )
        )
    else:
        receiver_task = asyncio.create_task(
            can_receiver(db, msg_pb_classes, queue1, queue2, args.can_interface)
        )

    # Setup other guys to respective asyncio tasks
    fx_task = asyncio.create_task(fxglv_websocket_consume_data(queue1, fx_s))
    mcap_task = asyncio.create_task(write_data_to_mcap(queue2, mcap_writer))
    srv_task = asyncio.create_task(mcap_server.start_server())
    logger.info("created tasks")

    await asyncio.gather(receiver_task, fx_task, mcap_task, srv_task)


if __name__ == "__main__":
    logging.basicConfig()
    logger = logging.getLogger("data_writer_service")
    logger.setLevel(logging.INFO)
    asyncio.run(run(logger))
