#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later

import sys
import json
import argparse
import logging
import re
import usb

MAC_FORMAT = re.compile(r"^([0-9a-f]{2}:){5}[0-9a-f]{2}$")


def check_mac(board):
    assert "mac" in board, f"Missing mac for board {board.get('name')} @ {board.get('location')}"
    mac = board["mac"]
    assert MAC_FORMAT.match(mac), f"Invalid mac '{mac}' for board {board.get('name')}"
    if board["interface"] == "esp_usb_jtag":
        # USB-Serial-JTAG reports the chip's base MAC as its USB serial number
        serial = board.get("serial_number", "")
        assert mac == serial.lower(), f"mac '{mac}' does not match USB serial '{serial}' for board {board.get('name')}"


def main():  # type: () -> None

    parser = argparse.ArgumentParser('Espressif OpenOCD Config Checking Tool')

    parser.add_argument('config_file', help='Path to Espressif OpenOCD config json file', type=str)
    parser.add_argument('--debug', '-d', help='Debug level: 0-4', type=int, default=1)
    parser.add_argument('--chip', '-c', help='Chip', type=str)
    parser.add_argument('--interface', '-i', help='Interface', type=str)
    parser.add_argument('--count', '-n', help='Number of devices', type=int, default=1)
    parser.add_argument('--check-mac', '-m', action='store_true',
                        help='Require a valid base MAC address on each matched board entry')

    args = parser.parse_args()

    if args.debug == 0:
        log_level = logging.CRITICAL
    elif args.debug == 1:
        log_level = logging.ERROR
    elif args.debug == 2:
        log_level = logging.WARNING
    elif args.debug == 3:
        log_level = logging.INFO
    else:
        log_level = logging.DEBUG
    logging.basicConfig(format='%(levelname)s: %(message)s', level=log_level)

    logging.info("Check file %s", args.config_file)
    with open(args.config_file, "r") as f:
        esp_cfg = json.load(f)
    if args.interface == "jtag":
        args.interface = "ftdi"
    elif args.interface == "usb_serial_jtag":
        args.interface = "esp_usb_jtag"
    found = set()
    for board in esp_cfg["boards"]:
        if board["target"] == args.chip and board["interface"] == args.interface and board["location"] not in found:
            logging.info("Found target entry: %s", board)
            assert board["location"]
            if args.check_mac:
                check_mac(board)
            if board["interface"] == "esp_usb_jtag":
                assert board["serial_number"]
                devices = usb.core.find(find_all=True)
                found_usb = False
                for dev in devices:
                    if not dev.bus or not dev.port_numbers:
                        continue
                    if f"usb://{dev.bus}-{'.'.join(str(x) for x in dev.port_numbers)}" == board["location"] \
                            and board["serial_number"] == usb.util.get_string(dev, dev.iSerialNumber):
                        found_usb = True
                        break
                assert(found_usb)
            found.add(board["location"])
            if args.count == len(found):
                sys.exit(0)
    logging.critical("Target entry for \"%s/%s\" was not found", args.chip, args.interface)
    if args.count > 1:
        logging.critical("Found %d/%d expected devices", len(found), args.count)
    sys.exit(1)


if __name__ == '__main__':
    main()
