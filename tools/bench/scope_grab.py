#!/usr/bin/env python3
"""scope_grab.py NAME -- both channels of a Hantek DSO5102P over USB: NAME_ch1.csv, NAME_ch2.csv
(one "sample,value" a line). docs/scope.md is the method, and what to connect where.

Needs pyusb, numpy and a checkout of the library that speaks the scope's protocol:

    git clone https://github.com/titos-carrasco/DSO5102P-Python
    export DSO_PY=<that folder>            (default ~/src/DSO5102P-Python)

WHAT THE SCOPE IS ON USB: 049f:505a, a Linux gadget of class 0xFF with two bulk endpoints. No
driver is needed, it does not speak SCPI, and OpenHantek is for other Hanteks (the ones with no
processor of their own). It answers with up to 1536 samples a channel at the timebase set by hand
on its front; the samples carry neither V/div nor time, so a known signal (E) goes on a channel.

AFTER EACH CAPTURE it prints every channel's range and how many different values it has. A logic
signal rests on two; tens of them are noise, a probe off its pin or the wrong V/div, and it is
better to know now than after an afternoon of analysis."""
import os
import sys
import time
import types

sys.modules.setdefault("cv2", types.ModuleType("cv2"))      # the library wants it for screenshots only
DSO_PY = os.environ.get("DSO_PY", os.path.expanduser("~/src/DSO5102P-Python"))
sys.path.insert(0, DSO_PY)
try:
    import usb.core
    from rcr.dso5102p.DSO5102P import DSO5102P
except ImportError as e:
    sys.exit("%s\nneeded: pyusb, numpy, and the library (looked for in %s):\n"
             "  git clone https://github.com/titos-carrasco/DSO5102P-Python\n  export DSO_PY=<that folder>" % (e, DSO_PY))

VENDOR, PRODUCT = 0x049F, 0x505A
BUSY_TRIES, BUSY_WAIT = 12, 0.25
LOGIC_LEVELS = 20                                           # more than this is not a clean logic signal


def prepare():
    """macOS has no kernel driver to detach and its libusb says so with an error the library does
    not expect; and the scope comes up with no configuration active."""
    asked = usb.core.Device.is_kernel_driver_active

    def driver(self, interface):
        try:
            return asked(self, interface)
        except usb.core.USBError:
            return False
    usb.core.Device.is_kernel_driver_active = driver
    device = usb.core.find(idVendor=VENDOR, idProduct=PRODUCT)
    if device is None:
        sys.exit("no scope on USB (%04x:%04x): is it on, and is its cable in the back port?" % (VENDOR, PRODUCT))
    try:
        device.get_active_configuration()
    except usb.core.USBError:
        device.set_configuration()


def samples(scope, channel):
    """An empty answer is "busy" as often as "off": at slow timebases a read in the middle of an
    acquisition gets nothing and the next one gets the trace. So it is asked again first."""
    for _ in range(BUSY_TRIES):
        data = scope.ReadSampleData(channel)
        if data is None or len(data):
            return data
        time.sleep(BUSY_WAIT)
    return []


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    prepare()
    scope = DSO5102P(VENDOR, PRODUCT)
    for channel in (0, 1):
        data = samples(scope, channel)
        if data is None:
            print("CH%d: no answer" % (channel + 1))
        elif not len(data):
            print("CH%d: no samples: the channel is off (a restart of the scope turns them off)" % (channel + 1))
        else:
            path = "%s_ch%d.csv" % (sys.argv[1], channel + 1)
            with open(path, "w") as f:
                f.writelines("%d,%s\n" % (i, v) for i, v in enumerate(data))
            levels = len({int(v) for v in data})
            print("CH%d: %d samples -> %s   range %d..%d, %d levels%s" % (
                channel + 1, len(data), path, min(data), max(data), levels,
                "   (not a clean logic signal)" if levels > LOGIC_LEVELS else ""))


if __name__ == "__main__":
    main()
