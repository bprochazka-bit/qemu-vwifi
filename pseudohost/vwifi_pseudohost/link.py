#
# vwifi-pseudohost - wired (Ethernet) link
#
# SPDX-License-Identifier: GPL-2.0-or-later
#
# The netstack does not care what carries its Ethernet frames: it calls
# link.send_eth() on the way out and is handed frames through
# link.on_eth_rx on the way in.  A Station supplies that over the vwifi
# medium; a WiredLink supplies it over a Linux TAP device enslaved to a
# bridge, so the same device profile can sit on a *wired* virtual switch
# (a libvirt network, the LAN side of a router VM) instead of the air.
#
#   pseudohost --wired virbr-brklan --profile voip ...
#
# The TAP device is created when the link comes up and vanishes when the
# process exits (it is not made persistent), so a crashed or stopped
# simulator never leaves a stale port on the switch.  Creating it needs
# CAP_NET_ADMIN, which the nyxus-sim@ unit already grants.
#
# The duck type the host and netstack rely on - shared with Station:
#
#   mac, state, verbose, on_eth_rx
#   connect(timeout) -> bool      bring the link up
#   poll(timeout)                 service RX once
#   send_eth(dst, ethertype, sdu) -> bool
#   deauth() / reset() / close()
#
import errno
import fcntl
import os
import select
import socket
import struct

from . import ieee80211 as dot11

# link states (string-compatible with station.ST_*)
ST_IDLE = "idle"
ST_RUN = "connected"
ST_FAILED = "failed"

TUNSETIFF = 0x400454CA
IFF_TAP = 0x0002
IFF_NO_PI = 0x1000
SIOCGIFFLAGS = 0x8913
SIOCSIFFLAGS = 0x8914
SIOCBRADDIF = 0x89A2
IFF_UP = 0x1

ETH_HDR = 14
ETH_P_8021Q = 0x8100


def tap_name_for(node_id):
    """A readable, valid interface name derived from a node id (<= 15)."""
    keep = "".join(c if (c.isalnum() or c in "-_") else "-" for c in node_id)
    return ("ph-" + keep)[:15]


class WiredLink:
    """An Ethernet port on a Linux bridge, backed by a TAP device."""

    def __init__(self, bridge, mac, ifname=None, log=None):
        self.bridge = bridge
        self.mac = bytes(mac)
        self.ifname = ifname
        self.log = log or (lambda *a: None)
        self.state = ST_IDLE
        self.verbose = False
        self.on_eth_rx = None          # callback(src, dst, ethertype, sdu)
        self.ssid = b""                # Station compatibility
        self.bssid = None
        self.fd = None

    # -- lifecycle ---------------------------------------------------------
    def connect(self, timeout=None):
        if self.fd is not None:
            self.state = ST_RUN
            return True
        try:
            self._open_tap()
            self._attach_to_bridge()
        except OSError as e:
            self.log("wired: cannot attach to bridge %r: %s" % (
                self.bridge, _explain(e)))
            self.close()
            self.state = ST_FAILED
            return False
        self.state = ST_RUN
        self.log("wired: port %s up on bridge %s (mac %s)" % (
            self.ifname, self.bridge, dot11.mac_str(self.mac)))
        return True

    def _open_tap(self):
        fd = os.open("/dev/net/tun", os.O_RDWR | os.O_NONBLOCK)
        base = self.ifname
        last = None
        for i in range(10):
            name = base if i == 0 else (base[:13] + "%02d" % i)
            ifr = struct.pack("16sH", name.encode(), IFF_TAP | IFF_NO_PI)
            try:
                res = fcntl.ioctl(fd, TUNSETIFF, ifr)
            except OSError as e:
                last = e
                if e.errno == errno.EBUSY:       # name taken: try the next
                    continue
                os.close(fd)
                raise
            self.ifname = res[:16].rstrip(b"\x00").decode()
            self.fd = fd
            return
        os.close(fd)
        raise last or OSError(errno.EBUSY, "no free TAP name")

    def _attach_to_bridge(self):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            idx = socket.if_nametoindex(self.ifname)
            if not os.path.isdir("/sys/class/net/%s/bridge" % self.bridge):
                raise OSError(errno.ENODEV,
                              "%s is not a bridge" % self.bridge)
            fcntl.ioctl(s, SIOCBRADDIF,
                        struct.pack("16si", self.bridge.encode(), idx))
            ifr = struct.pack("16sH", self.ifname.encode(), 0)
            flags = struct.unpack_from(
                "16sH", fcntl.ioctl(s, SIOCGIFFLAGS, ifr))[1]
            fcntl.ioctl(s, SIOCSIFFLAGS,
                        struct.pack("16sH", self.ifname.encode(),
                                    flags | IFF_UP))
        finally:
            s.close()

    def reset(self):
        """Station compatibility: a wired port has nothing to re-negotiate."""
        if self.fd is not None:
            self.state = ST_RUN

    def deauth(self, reason=3):
        pass

    def close(self):
        if self.fd is not None:
            try:
                os.close(self.fd)
            finally:
                self.fd = None
        self.state = ST_IDLE

    def fileno(self):
        return self.fd

    # -- data ----------------------------------------------------------------
    def send_eth(self, dst, ethertype, sdu):
        if self.state != ST_RUN or self.fd is None:
            return False
        frame = bytes(dst) + self.mac + struct.pack(">H", ethertype) + \
            bytes(sdu)
        if len(frame) < 60:                      # Ethernet minimum, sans FCS
            frame += bytes(60 - len(frame))
        try:
            os.write(self.fd, frame)
        except OSError as e:
            if e.errno in (errno.EAGAIN, errno.ENOBUFS, errno.EIO):
                return False                     # port down / queue full
            raise
        return True

    def poll(self, timeout=0.2):
        if self.fd is None:
            return
        r, _, _ = select.select([self.fd], [], [], timeout)
        if not r:
            return
        for _ in range(64):                      # drain a burst
            try:
                frame = os.read(self.fd, 65536)
            except OSError as e:
                if e.errno == errno.EAGAIN:
                    return
                self.log("wired: read failed: %s" % e)
                self.state = ST_FAILED
                return
            self._on_frame(frame)

    def _on_frame(self, frame):
        if len(frame) < ETH_HDR:
            return
        dst = bytes(frame[0:6])
        src = bytes(frame[6:12])
        ethertype = struct.unpack_from(">H", frame, 12)[0]
        off = ETH_HDR
        if ethertype == ETH_P_8021Q and len(frame) >= 18:   # untag
            ethertype = struct.unpack_from(">H", frame, 16)[0]
            off = 18
        if src == self.mac:
            return                                   # our own echo
        if not (dst == self.mac or dst[0] & 0x01):
            return                                   # flooded unicast
        if self.verbose:
            self.log("rx %s->%s ethertype 0x%04x (%d bytes)" % (
                dot11.mac_str(src), dot11.mac_str(dst), ethertype,
                len(frame) - off))
        if self.on_eth_rx:
            self.on_eth_rx(src, dst, ethertype, bytes(frame[off:]))


def _explain(e):
    if e.errno in (errno.EPERM, errno.EACCES):
        return "%s (needs CAP_NET_ADMIN)" % e.strerror
    return str(e)
