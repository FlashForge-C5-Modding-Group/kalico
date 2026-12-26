# Lets pyserial open a port at 250000 baud on a MIPS Linux host.
#
# pyserial hard-codes the TCGETS2/TCSETS2 numbers of x86 and ARM. On MIPS the ioctl numbers and
# the termios2 layout differ, so any non-standard baud rate fails with ENOTTY. Standard rates
# never reach this code. Load with an empty [ace2k_mips_baud] section: every section is loaded
# before Klipper opens its MCU ports.
import array
import fcntl
import platform
import termios

import serial.serialposix

TCGETS2 = 0x4030542A
TCSETS2 = 0x8030542B
BOTHER = 0o010000
ISPEED, OSPEED = 10, 11  # after 4 flag words, c_line and c_cc[23]


def _set_special_baudrate(self, baudrate):
    buf = array.array("i", [0] * 64)
    try:
        fcntl.ioctl(self.fd, TCGETS2, buf)
        buf[2] &= ~termios.CBAUD
        buf[2] |= BOTHER
        buf[ISPEED] = buf[OSPEED] = baudrate
        fcntl.ioctl(self.fd, TCSETS2, buf)
    except OSError as e:
        raise serial.SerialException(
            f"Failed to set custom baud rate ({baudrate}): {e}"
        )


def install():
    if platform.machine().startswith("mips"):
        serial.serialposix.Serial._set_special_baudrate = _set_special_baudrate


def load_config(config):
    install()
    return object()
