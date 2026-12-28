#!/usr/bin/env python3
"""A non-responsive serial UART stand-in for `tests/gui/errant-uart.gui`.

usage: errant-uart.py --work DIR

Creates a Linux pseudo-terminal whose master end stays open in the background without ever
reading or writing a byte — matching an errant USB-CDC device (such as an ESP32-S3
USB-JTAG/serial debug unit whose firmware isn't draining USB-CDC RX). Symlinks the slave node
under DIR with a realistic colon-bearing Espressif by-id filename, writes DIR/MissionPlannerRust/
config.xml with that port selected, and exits once DIR is removed or after 5 minutes.
"""
import argparse
import os
import pty
import sys
import time

LIFETIME = 300.0
BY_ID_NAME = "usb-Espressif_USB_JTAG_serial_debug_unit_48:CA:43:38:99:B8-if00"


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--work", required=True)
    args = parser.parse_args()

    work = args.work
    master_fd, slave_fd = pty.openpty()
    slave_path = os.ttyname(slave_fd)
    # Close the slave end here so only the planner opens it; keep master_fd open and unread so
    # the kernel PTY stays live while offering zero MAVLink traffic and full TX backpressure.
    os.close(slave_fd)

    link_path = os.path.join(work, BY_ID_NAME)
    if os.path.lexists(link_path):
        os.unlink(link_path)
    os.symlink(slave_path, link_path)

    cfg_dir = os.path.join(work, "MissionPlannerRust")
    os.makedirs(cfg_dir, exist_ok=True)
    cfg_path = os.path.join(cfg_dir, "config.xml")
    with open(cfg_path, "w", encoding="utf-8") as f:
        f.write(
            '<?xml version="1.0" encoding="utf-8"?>'
            f"<Config><comport>{link_path}</comport><baudrate>115200</baudrate></Config>\n"
        )

    if os.fork() > 0:
        os.close(master_fd)
        print(f"errant-uart ready at {link_path} -> {slave_path}")
        return 0

    os.setsid()
    devnull = os.open(os.devnull, os.O_RDWR)
    for fd in (0, 1, 2):
        os.dup2(devnull, fd)
    os.close(devnull)

    started = time.monotonic()
    try:
        while os.path.isdir(work) and time.monotonic() - started < LIFETIME:
            time.sleep(0.2)
    finally:
        os.close(master_fd)
    os._exit(0)


if __name__ == "__main__":
    sys.exit(main())
