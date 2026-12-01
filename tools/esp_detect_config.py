#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later

import subprocess
import json
import argparse
import logging
import os.path
import os
import socket
import time
import copy
import re
import tempfile
import sys
import shutil

class OpenOcdRunError(RuntimeError):
    pass

class OpenOcdInstanceConflictError(OpenOcdRunError):
    pass


class OpenOcd:
    COMMAND_TOKEN           = '\x1a'
    TAPINS_NARSEL           = 0x1C
    TAPINS_NARSEL_ADRLEN    = 8
    TAPINS_NARSEL_DATALEN   = 32
    XDMREG_OCDID_NAR        = 0x40
    SHUTDOWN_TMO            = 5.0
    MAC_FORMAT              = re.compile(r"^([0-9a-f]{2}:){5}[0-9a-f]{2}$")

    def __init__(self, oocd_path, scripts_dir, iface_config, host="127.0.0.1", port=10677, iface_cmd="",
                 usb_location=None, log_lvl=2, data_tmo=2.0, target_config=None):
        self.host       = host
        self.port       = port
        self.buf_size   = 4096
        self.sock       = None
        self.iface_cmd  = iface_cmd
        self.data_tmo   = data_tmo
        if not shutil.which(oocd_path):
            raise FileNotFoundError(f"OpenOCD executable not found in PATH: {oocd_path}")
        # check for running instance, it can be due to active debug session
        pid = self._instance_is_running(oocd_path)
        if pid:
            logging.critical("Looks like another OpenOCD instance is running: pid = %d!", pid)
            raise OpenOcdInstanceConflictError()
        fp = tempfile.NamedTemporaryFile(delete=False)
        self.logfilename = fp.name
        fp.close()
        if os.name == 'nt':
            self.logfilename = self.logfilename.replace('\\', '/')
        run_args = [oocd_path]
        if len(scripts_dir):
            run_args += ["-s", scripts_dir]
        run_args += ["-f", iface_config]
        if target_config:
            run_args += ["-f", target_config]
        run_args += [f"-d{log_lvl}", "-l", self.logfilename]
        if usb_location:
            run_args += ["-c", f"adapter usb location {usb_location}"]
        run_args += ["-c", f'gdb port disabled; telnet port disabled; tcl port {self.port}; init']
        logging.debug("Run OpenOCD with args: %s", run_args)
        self.proc = subprocess.Popen(args=run_args, stdout=subprocess.PIPE, stdin=None, stderr=subprocess.STDOUT)
        if self.proc.poll():
            logging.error("Failed to start OpenOCD %d!", self.proc.returncode)
            self.readout_all_output()
            self.cleanup()
            raise OpenOcdRunError()

    def _instance_is_running(self, oocd_path):
        try:
            import psutil
        except:
            logging.warning("""
                            For correct operation this script should not be run when another OpenOCD instance is running.
                            Please, install 'psutils' Python package to be able to detect such problems.
                            """)
            return None
        oocd_bin = os.path.basename(oocd_path)
        for proc in psutil.process_iter():
            try:
                if oocd_bin.lower() in proc.name().lower():
                    return proc.pid
            except (psutil.NoSuchProcess, psutil.AccessDenied, psutil.ZombieProcess):
                pass
        return None

    def readout_all_output(self):
        try:
            self.proc.wait(0.3)
        except:
            logging.warning("Failed to wait for OpenOCD exit!")
        try:
            with open(self.logfilename, mode='rb') as f:
                logging.debug(f.read().decode("utf-8", errors="replace"))
        except OSError as e:
            logging.warning("Failed to read log file '%s': %s!", self.logfilename, e)

    def cleanup(self):
        if not os.path.exists(self.logfilename):
            return
        try:
            os.remove(self.logfilename)
        except Exception as e:
            logging.warning("Failed to remove log file '%s': %s!", self.logfilename, e)

    def connect(self, tmo=2):
        logging.debug("Connect to %s:%d", self.host, self.port)
        deadline = time.time() + tmo
        while(True):
            try:
                self._connect(tmo=0.5)
            except:
                ret_code = self.proc.poll()
                if ret_code or time.time() >= deadline:
                    logging.info(f"Failed to connect to OpenOCD (exit code {ret_code}).")
                    # Also when it still runs. An instance left behind keeps the adapter busy.
                    self.proc.kill()
                    self.readout_all_output()
                    raise
            else:
                break
        logging.debug("Connected to %s:%d", self.host, self.port)
        return self

    def disconnect(self):
        """Shut OpenOCD down and wait for it. A killed OpenOCD leaves the chip in debugger attached state."""
        if self.sock:
            try:
                self.send("shutdown")
            except OSError as e:
                logging.debug("No reply to shutdown: %s", e)
            finally:
                self.sock.close()
                self.sock = None
        try:
            self.proc.wait(OpenOcd.SHUTDOWN_TMO)
        except subprocess.TimeoutExpired:
            logging.warning("OpenOCD did not exit in %.1f s, kill it!", OpenOcd.SHUTDOWN_TMO)
            self.proc.kill()
            self.proc.wait()
        self.readout_all_output()

    def __enter__(self):
        return self

    def __exit__(self, type, value, traceback):
        self.disconnect()
        self.cleanup()

    def _connect(self, tmo=0.5):
        self.sock = socket.create_connection((self.host, self.port), timeout=tmo)

    def send(self, cmd):
        """Send a command string to TCL RPC. Return the result that was read."""
        data = (cmd + OpenOcd.COMMAND_TOKEN).encode("utf-8")
        logging.debug("-> {%s}", data)
        self.sock.settimeout(self.data_tmo)
        self.sock.send(data)
        return self._recv()

    def _recv(self):
        """Read from the stream until the token (\x1a) was received."""
        data = bytes()
        self.sock.settimeout(0.5)
        deadline = time.time() + self.data_tmo
        while True:
            try:
                chunk = self.sock.recv(self.buf_size)
                if not chunk:
                    raise ConnectionResetError("OpenOCD closed the connection")
                data += chunk
                if bytes(OpenOcd.COMMAND_TOKEN, encoding="utf-8") in chunk:
                    break
            except socket.timeout:  # not a TimeoutError before Python 3.10
                pass
            if time.time() >= deadline:
                raise TimeoutError
        logging.debug("<- {%s}", data)
        data = data.decode("utf-8").strip()
        return data[:-1] # strip trailing \x1a

    def is_xtensa(self, idcode):
        return idcode == "0x120034e5"

    def xtensa_dm_read_reg(self, tap_id, reg_addr):
        # scan NARSEL instruction to IR
        self.send("irscan {} 0x{:x}".format(tap_id, OpenOcd.TAPINS_NARSEL))
        # scan reg addr to DR
        self.send("drscan {} 0x{:x} 0x{:x}".format(tap_id, OpenOcd.TAPINS_NARSEL_ADRLEN, reg_addr << 1))
        # scan reg value to DR
        return "0x" + self.send("drscan {} 0x{:x} 0x0".format(tap_id, OpenOcd.TAPINS_NARSEL_DATALEN))

    def taps(self):
        logging.debug("TAPs")
        taps_str = self.send("scan_chain")
        logging.debug(taps_str)
        lines = taps_str.splitlines()
        # Skip 2 heading lines
        #    TapName             Enabled  IdCode     Expected   IrLen IrCap IrMask
        # -- ------------------- -------- ---------- ---------- ----- ----- ------
        if len(lines) < 3:
            return []
        taps = []
        for line in lines[2:]:
            comps = line.strip().split()
            tap = {"name": comps[1], "idcode": comps[3], "ocdid": None}
            if self.is_xtensa(tap["idcode"]):
                tap["ocdid"] = self.xtensa_dm_read_reg(tap["name"], OpenOcd.XDMREG_OCDID_NAR)
            taps.append(tap)
        return taps

    def usb_devices(self):
        devs_paths = self.send(self.iface_cmd + " list_devs")
        devs_paths = devs_paths.splitlines()
        logging.debug(devs_paths)
        return devs_paths

    def default_usb_device(self):
        dev_path = self.send(self.iface_cmd + " get_location")
        logging.debug(dev_path)
        return dev_path

    def serial_number(self):
        dev_serial = self.send(self.iface_cmd + " get_serial")
        logging.debug(dev_serial)
        return dev_serial

    @staticmethod
    def _parse_mac(response):
        """Extract a formatted MAC from an OpenOCD response that may include log noise."""
        for line in response.splitlines():
            line = line.strip().lower()
            if OpenOcd.MAC_FORMAT.match(line):
                return line
        return None

    def read_mac(self):
        """Read the chip's base MAC address with esp_get_mac of the target scripts.

        A RISC-V chip is read while it runs. Xtensa memory can only be read while halted. OpenOCD disables the
        watchdogs on halt and does not enable them again, so an Xtensa chip is reset after the read.
        """
        if self.send("set _ESP_ARCH").strip() == "xtensa":
            try:
                self.send("halt 1000")
                response = self.send("esp_get_mac format")
            finally:
                self.send("reset run")
        else:
            response = self.send("esp_get_mac format")
        mac = self._parse_mac(response)
        if mac in ("00:00:00:00:00:00", "ff:ff:ff:ff:ff:ff"):
            return None
        return mac


def start_openocd(ocd_args, iface_config, iface_cmd, usb_location, target_config=None):
    """Start OpenOCD and connect to its TCL port. Use the result in a 'with' statement to stop OpenOCD."""
    ocd = None
    try:
        ocd = OpenOcd(iface_config=iface_config, iface_cmd=iface_cmd, usb_location=usb_location,
                      target_config=target_config, **ocd_args)
        ocd.connect(tmo=5)
    except OpenOcdInstanceConflictError:
        # no need to call cleanup()
        # Check for OpenOCD running instance is done before any things which need cleanup
        raise
    except (FileNotFoundError, ValueError, PermissionError) as e:
        # Re-raise path validation errors with original message
        if ocd:
            ocd.cleanup()
        raise OpenOcdRunError(str(e))
    except:
        if ocd:
            ocd.cleanup()
        raise OpenOcdRunError()
    return ocd


def detect_and_populate_config(ocd_args, iface_config, iface_id, iface_cmd, usb_location, esp_cfg):
    with start_openocd(ocd_args, iface_config, iface_cmd, usb_location) as ocd:
        devices = ocd.usb_devices()
        curr_dev = ocd.default_usb_device()
        serial = ocd.serial_number()
        logging.info("Default device %s", curr_dev)
        devices.remove(curr_dev)
        logging.info("Found other devices %s", devices)

        iface_boards = []
        for tap in ocd.taps():
            logging.info("Found TAP %s, idcode %s, ocdid %s", tap["name"], tap["idcode"], tap["ocdid"])
            for tgt in esp_cfg["targets"]:
                if tgt["idcode"].lower() != tap["idcode"].lower():
                    continue
                if (tgt.get("ocdid") or "").lower() != (tap["ocdid"] or "").lower():
                    continue
                logging.info("Matched idcode %s, ocdid %s for target %s", tap["idcode"], tap["ocdid"], tgt["name"])

                found = False
                for cfg_board in esp_cfg["boards"]:
                    if cfg_board["target"] == tgt["id"] and cfg_board["interface"] == iface_id:
                        # Check if we already have similar board entry.
                        # Similar board entries for the same target and USB
                        # location mean multiple cores (one per TAP)
                        duplicate = False
                        for b in iface_boards:
                            if b["name"] == cfg_board["name"]:
                                duplicate = True
                                break
                        if not duplicate:
                            found = True
                            loc = usb_location if usb_location else curr_dev
                            logging.info("Found board %s @ %s", cfg_board["name"], loc)
                            board_entry = copy.deepcopy(cfg_board)
                            board_entry["location"] = f"usb://{loc}"
                            if serial:
                                board_entry["serial_number"] = serial
                            iface_boards.append(board_entry)
                if not found:
                    logging.debug("No board entry found for idcode %s target %s @ iface %s!",
                                    tgt["idcode"], tgt["name"], iface_id)
    return iface_boards,devices


def read_boards_mac(ocd_args, iface_config, iface_cmd, boards):
    """Add the chip's base MAC address to the board entries, read once per USB location.

    OpenOCD is started with the interface config of the detection and the chip's own target config.
    """
    for loc in dict.fromkeys(b["location"] for b in boards):
        loc_boards = [b for b in boards if b["location"] == loc]
        target_config = os.path.join("target", loc_boards[0]["target"] + ".cfg")
        try:
            with start_openocd(ocd_args, iface_config, iface_cmd, loc.replace("usb://", "", 1),
                               target_config) as ocd:
                mac = ocd.read_mac()
        except OpenOcdInstanceConflictError:
            raise
        except Exception as e:
            logging.info("Failed to read MAC @ %s: %s", loc, str(e) if str(e) else type(e).__name__)
            continue
        if not mac:
            logging.info("No valid MAC read @ %s", loc)
            continue
        logging.info("Read MAC %s @ %s", mac, loc)
        for b in loc_boards:
            b["mac"] = mac


def main():  # type: () -> None

    parser = argparse.ArgumentParser('Espressif OpenOCD Config Detecting Tool')

    parser.add_argument('--esp-config', '-c', help='Path to Espressif OpenOCD config json file', type=str, required=True)
    parser.add_argument('--oocd', '-b', help='Path to OpenOCD binary', type=str, default="openocd")
    parser.add_argument('--scripts', '-s', help='Path to OpenOCD scripts', type=str, default="")
    parser.add_argument('--debug', '-d', help='Debug level: 0-5', type=int, default=2)
    parser.add_argument('--host', '-a', help='OpenOCD host IP addr', type=str, default="127.0.0.1")
    parser.add_argument('--port', '-p', help='OpenOCD TCL port number', type=int, default=10677)
    parser.add_argument('--output', '-o', help='Output filename', type=str, default="stdout")
    parser.add_argument('--timeout', '-t', help='Communication timeout', type=float, default=3.0)
    parser.add_argument('--read-mac', '-m', action='store_true',
                        help='Read the base MAC address of each detected chip. A chip whose memory cannot be read '
                             'while it runs (Xtensa) is halted and reset.')

    args = parser.parse_args()

    ocd_log_level = 2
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
        if args.debug > 4:
            ocd_log_level = args.debug - 2
    logging.basicConfig(format='%(levelname)s: %(message)s', level=log_level)

    with open(args.esp_config, "r") as f:
        esp_cfg = json.load(f)

    cfg_out = copy.deepcopy(esp_cfg)
    cfg_out["boards"] = []
    cfg_out.pop("interfaces", None)

    ocd_args = {"oocd_path": args.oocd, "scripts_dir": args.scripts, "host": args.host, "port": args.port,
                "log_lvl": ocd_log_level, "data_tmo": args.timeout}

    for iface in esp_cfg["interfaces"]:
        logging.info("Check interface %s", iface)
        extra_devs = []
        iface_config = os.path.join("interface", iface["config_file"])
        try:
            iface_boards,extra_devs = detect_and_populate_config(ocd_args, iface_config, iface["id"],
                                                                 iface["command"], None, esp_cfg)
            if args.read_mac:
                read_boards_mac(ocd_args, iface_config, iface["command"], iface_boards)
        except OpenOcdInstanceConflictError:
            # error message is already printed
            sys.exit(-1)
        except OpenOcdRunError as e:
            logging.info("Skip interface %s: %s", iface["id"], str(e) if str(e) else "OpenOCD run error")
            continue
        cfg_out["boards"].extend(iface_boards)

        for dev in extra_devs:
            logging.info("Check interface %s @ %s", iface, dev)
            try:
                extra_iface_boards,_ = detect_and_populate_config(ocd_args, iface_config, iface["id"],
                                                                  iface["command"], dev, esp_cfg)
                if args.read_mac:
                    read_boards_mac(ocd_args, iface_config, iface["command"], extra_iface_boards)
            except OpenOcdInstanceConflictError:
                # error message is already printed
                sys.exit(-1)
            except OpenOcdRunError as e:
                logging.info("Skip interface %s @ %s: %s", iface["id"], dev, str(e) if str(e) else "OpenOCD run error")
                continue
            cfg_out["boards"].extend(extra_iface_boards)

    if args.output == "stdout":
        print(json.dumps(cfg_out))
    else:
        with open(args.output, "w") as f:
            json.dump(cfg_out, f, indent=2)


if __name__ == '__main__':
    main()
