"""What is plugged in over USB. Only asks macOS for its device list: no port is opened and nothing is sent."""
import plistlib
import subprocess
from dataclasses import dataclass
from glob import glob

from .pocket import PRODUCT, VENDOR


@dataclass(frozen=True)
class Kind:
    key: str
    name: str
    ids: tuple[int, int]
    about: str
    missing: str


KINDS = (
    Kind("nomad", "Nomad", (0x10C4, 0xEA60),
         "RadioMaster Nomad: the transmitter the Mac flies through. Recognised by its CP2102 USB chip, which other "
         "devices use too.",
         "Attach the Nomad's antennas, then plug it in by USB."),
    Kind("pocket", "Pocket", (VENDOR, PRODUCT),
         "RadioMaster Pocket as a USB joystick. Its own radio must be off: use a model with internal and external RF off.",
         "Plug the Pocket in by USB and choose USB Joystick (HID) on its screen."),
    Kind("dongle", "Dongle", (0x2357, 0x0138),
         "TP-Link Archer T3U Plus: receives the quad's analog video.",
         "Plug the T3U Plus into a USB 3 port."),
    Kind("quad", "Quad", (0x0483, 0x5740),
         "Flight controller over USB, for settings and logs. Betaflight won't arm while its configurator is connected. A "
         "radio in USB serial mode looks the same.",
         "Only needed for settings and logs."),
)


def connected(plist: bytes | None = None) -> frozenset[str]:
    """Keys of the known devices that are plugged in."""
    if plist is None:
        plist = subprocess.run(["ioreg", "-p", "IOUSB", "-a", "-l"], capture_output=True, timeout=5).stdout
    ids, todo = set(), [plistlib.loads(plist)] if plist else []
    while todo:
        node = todo.pop()
        if isinstance(node, list):
            todo += node
            continue
        ids.add((node.get("idVendor"), node.get("idProduct")))
        todo += node.get("IORegistryEntryChildren", [])
    return frozenset(k.key for k in KINDS if k.ids in ids)


def nomad_port() -> str | None:
    ports = sorted(glob("/dev/cu.usbserial*") + glob("/dev/cu.SLAB_USBtoUART*"))
    return ports[0] if ports else None
