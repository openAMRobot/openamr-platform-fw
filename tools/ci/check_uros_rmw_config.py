#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""The entity timeouts of the micro-ROS library, checked against each other (finding H5 of the independent firmware audit, 18 Dec).

Three places must say the same thing: tools/uros/colcon.meta (what libmicroros is built with), the config.h that the build of the library generated
(rmw_microxrcedds_c/config.h: what it was built with), and Config/oamr_base_config.h (what the firmware believes; board_uros.c also checks it at compile time
against the same config.h). A key that the library's CMake does not know is ignored without a word, so the generated file is the proof.

usage: check_uros_rmw_config.py [--config libmicroros/include/rmw_microxrcedds_c/config.h]
Without --config only colcon.meta and the firmware header are compared. Exit status 1 and a line per problem on a mismatch.
"""
import argparse
import json
import os
import re
import sys

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
KEYS = ("ENTITY_CREATION_TIMEOUT", "ENTITY_DESTROY_TIMEOUT", "PUBLISH_RELIABLE_TIMEOUT")
FIRMWARE_MACROS = {"ENTITY_CREATION_TIMEOUT": "OAMR_UROS_ENTITY_CREATION_TIMEOUT_MS", "ENTITY_DESTROY_TIMEOUT": "OAMR_UROS_ENTITY_DESTROY_BUILD_MS"}


def colcon_values(text):
    names = json.loads(text)["names"]["rmw_microxrcedds"]["cmake-args"]
    found = {}
    for arg in names:
        m = re.fullmatch(r"-DRMW_UXRCE_([A-Z_]+)=(\d+)", arg)
        if m:
            found[m.group(1)] = int(m.group(2))
    return found


def config_values(text):
    return {m.group(1): int(m.group(2)) for m in re.finditer(r"^#define RMW_UXRCE_([A-Z_]+) (\d+)\s*$", text, re.M)}


def firmware_values(text):
    return {key: int(m.group(1)) for key, macro in FIRMWARE_MACROS.items() for m in re.finditer(r"^#define " + macro + r" (\d+)\b", text, re.M)}


def problems(colcon, config, firmware):
    out = []
    for key in KEYS:
        if key not in colcon:
            out.append("colcon.meta does not name RMW_UXRCE_%s (the library would take its default silently)" % key)
    for key, value in firmware.items():
        if key in colcon and colcon[key] != value:
            out.append("%s: colcon.meta says %d, oamr_base_config.h (%s) says %d" % (key, colcon[key], FIRMWARE_MACROS[key], value))
    for key in FIRMWARE_MACROS:
        if key not in firmware:
            out.append("oamr_base_config.h does not define %s" % FIRMWARE_MACROS[key])
    if config is not None:
        for key in KEYS:
            if key not in config:
                out.append("the generated config.h has no RMW_UXRCE_%s" % key)
            elif key in colcon and config[key] != colcon[key]:
                out.append("%s: colcon.meta says %d but the library was built with %d (a key that the library ignores?)" % (key, colcon[key], config[key]))
    return out


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", help="the config.h that the build of libmicroros generated")
    args = ap.parse_args(argv)
    with open(os.path.join(REPO, "tools", "uros", "colcon.meta")) as f:
        colcon = colcon_values(f.read())
    with open(os.path.join(REPO, "boards", "stm32", "OpenAMRobot", "Config", "oamr_base_config.h")) as f:
        firmware = firmware_values(f.read())
    config = None
    if args.config:
        with open(args.config) as f:
            config = config_values(f.read())
    found = problems(colcon, config, firmware)
    for line in found:
        print("ERROR:", line)
    if not found:
        print("entity timeouts: colcon.meta %s%s, firmware %s" % (colcon, ", config.h " + str({k: config[k] for k in KEYS}) if config else "", firmware))
    return 1 if found else 0


if __name__ == "__main__":
    sys.exit(main())
