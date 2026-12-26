#
# vwifi-pseudohost — the inheritable PseudoHost base class
#
# SPDX-License-Identifier: GPL-2.0-or-later
#
# This is the class the whole package exists to provide.  A PseudoHost
# is a complete virtual machine-less host on the vwifi medium: it owns a
# radio (Station), an IP stack (NetStack), a DHCP client, and a set of
# Services.  Subclass it to describe a *kind* of device — a Linux
# workstation, a Windows box, a printer, a NAS — by setting a few class
# attributes and listing the services that device would run.
#
# The contract for a subclass:
#
#   class MyDevice(PseudoHost):
#       persona    = "linux-workstation"   # label, and the default OS
#       os_ttl     = 64                    # IPv4 TTL fingerprint
#       hostname   = "ws-linux"            # default host name
#       mac_oui    = None                  # 3-byte OUI to seed the MAC
#       services   = [SomeService, ...]    # classes or instances
#       icmp       = True                  # answer ping
#
#       def on_connected(self): ...        # optional lifecycle hooks
#       def on_lease(self, lease): ...
#
# Optional fingerprint/behaviour knobs (all have defaults):
#
#       dhcp_vendor_class = "MSFT 5.0"     # DHCP option 60
#       dhcp_params = "windows"            # option 55 list (dhcp.PARAM_LISTS)
#       mac_policy = "oui"                 # "oui" | "private" (per-SSID
#                                          #  stable random, as iOS/Android)
#       user_agent = "..."                 # default UA for traffic plans
#       traffic = ["windows-baseline"]     # default traffic plans
#
# The link is the 802.11 Station by default, or a WiredLink (a TAP port
# on a Linux bridge) when the host is built with wired=<bridge>.  The
# netstack and everything above it cannot tell the difference.
#
# Everything below persona/services is machinery: the base class turns
# those declarations into a running host and pumps a single event loop.
#
import hashlib
import os
import random
import time

from . import ieee80211 as dot11
from . import station as station_mod
from .dhcp import DHCPClient, PARAM_LISTS
from .link import WiredLink, tap_name_for
from .medium import MediumClient
from .netstack import NetStack
from .services import ServiceRegistry
from .tcp import TCPStack


def _stderr_log(msg):
    import sys
    print(msg, file=sys.stderr, flush=True)


class PseudoHost:
    # ---- profile knobs a subclass overrides -----------------------------
    persona = "generic"
    os_ttl = 64
    hostname = "pseudohost"
    mac_oui = None                 # bytes(3) or None for a random 02: MAC
    mac_policy = "oui"             # or "private": stable per-SSID random
    services = ()                  # Service classes or instances
    icmp = True
    dhcp_vendor_class = None
    dhcp_params = "default"
    user_agent = None
    traffic = ()                   # default traffic plan names

    def __init__(self, sock_path, essid, passphrase=None, node_id=None,
                 hostname=None, mac=None, scan_time=3.0, log=None,
                 print_dir=None, verbose=False, wired=None, tap_name=None,
                 reconnect=True):
        self.sock_path = sock_path
        self.essid = essid
        self.passphrase = passphrase
        self.hostname = hostname or self.hostname
        self.log = log or _stderr_log
        self.verbose = verbose
        self.wired = wired
        self.reconnect = reconnect
        self.connect_timeout = 20.0
        self.resolver = None           # set by the traffic engine

        self.mac = dot11.mac_bytes(mac) if mac else self._make_mac()
        self.node_id = node_id or ("ph-%s-%s" % (
            self.persona, self.mac.hex()[-4:]))

        if wired:
            self.client = None
            self.link = WiredLink(wired, self.mac,
                                  ifname=tap_name or tap_name_for(
                                      self.node_id), log=self._slog)
        else:
            self.client = MediumClient(sock_path, node_id=self.node_id)
            self.link = station_mod.Station(
                self.client, essid, passphrase=passphrase, mac=self.mac,
                log=self._slog, scan_time=scan_time)
        self.station = self.link       # historical name
        self.link.verbose = verbose
        self.stack = NetStack(self.link, hostname=self.hostname,
                              log=self._slog)
        self.stack.ttl = self.os_ttl
        self.stack.set_icmp_enabled(self.icmp)
        self.tcp = TCPStack(self.stack, log=self._slog)
        params = self.dhcp_params
        if isinstance(params, str):
            params = PARAM_LISTS.get(params, PARAM_LISTS["default"])
        self.dhcp = DHCPClient(self.stack, hostname=self.hostname,
                               log=self._slog,
                               vendor_class=self.dhcp_vendor_class,
                               param_list=params)
        # Where accepted print jobs go (printer profiles); None -> discard.
        from .printing import PrintSink
        self.print_sink = PrintSink(print_dir, log=self._slog)
        self.registry = ServiceRegistry(self)

        self._running = False
        self._lease_announced = False
        self._services_added = False
        self._extra_services = []
        self._down_until = None        # scheduled reconnect (cycle_link)
        self._retry_at = None          # after an unplanned link loss
        self._backoff = 2.0

    # ---- MAC ------------------------------------------------------------
    def _make_mac(self):
        if self.mac_policy == "private":
            # iOS/Android "private Wi-Fi address": random, locally
            # administered, and stable for a given device + network.
            seed = ("%s|%s|%s" % (self.persona, self.hostname,
                                  self.essid or "")).encode()
            b = bytearray(hashlib.sha256(seed).digest()[:6])
            b[0] = (b[0] & 0xFC) | 0x02
            return bytes(b)
        if self.mac_oui:
            return bytes(self.mac_oui)[:3] + os.urandom(3)
        return station_mod.random_mac()

    # ---- logging --------------------------------------------------------
    def _slog(self, msg):
        self.log("[%s] %s" % (self.node_id, msg))

    # ---- extra services (traffic engine etc.) ---------------------------
    def add_service(self, svc):
        """Queue a service to run alongside the profile's own."""
        self._extra_services.append(svc)

    # ---- lifecycle ------------------------------------------------------
    def start(self, connect_timeout=20.0):
        """Bring the link up (join the ESSID, or plug into the bridge) and
        start DHCP.  Returns True once up; DHCP runs on in run()."""
        self.connect_timeout = connect_timeout
        if self.client is not None:
            self.client.connect()
        self._slog("persona=%s hostname=%s mac=%s%s" % (
            self.persona, self.hostname, dot11.mac_str(self.mac),
            (" wired=%s" % self.wired) if self.wired else ""))
        if not self.link.connect(timeout=connect_timeout):
            self._slog("failed to join '%s'" % (self.wired or self.essid))
            return False
        self.on_connected()
        self.dhcp.start()
        if not self._services_added:
            self._services_added = True
            for svc in list(self.services) + self._extra_services:
                self.registry.add(svc)
        self._running = True
        return True

    def link_up(self):
        return self.link.state == station_mod.ST_RUN and \
            self._down_until is None

    def cycle_link(self, delay=5.0):
        """Leave the network now and rejoin after `delay` seconds - what a
        phone does on sleep/wake or a roam.  On Wi-Fi the rejoin runs a
        fresh four-way handshake."""
        if self.wired:
            return
        try:
            self.link.deauth(reason=3)        # STA leaving
        except Exception:
            pass
        self.link.state = station_mod.ST_IDLE
        self._down_until = time.time() + delay
        self.registry.tick()               # let the engine see link-down

    def _rejoin(self):
        """Re-run association (and the handshake) and renew the lease."""
        if self.client is not None and self.client.sock is None:
            try:
                self.client.connect()
                self.link._hello_sent = False
            except OSError as e:
                self._slog("medium: reconnect failed: %s" % e)
                return False
        self.link.reset()
        try:
            if not self.link.connect(timeout=self.connect_timeout):
                return False
        except OSError as e:
            self._slog("link: rejoin failed: %s" % e)
            if self.client is not None:
                self.client.close()
            return False
        self._slog("link: rejoined '%s'" % self.essid)
        self.dhcp.restart()
        return True

    def run(self, duration=None):
        """Service the host until stop() or `duration` seconds elapse."""
        deadline = None if duration is None else time.time() + duration
        while self._running:
            now = time.time()
            if deadline is not None and now > deadline:
                break
            if self._down_until is not None:
                # Off the air on purpose (cycle_link); keep the hub fed.
                if now >= self._down_until:
                    self._down_until = None
                    if not self._rejoin():
                        self._link_lost()
                else:
                    self._drain(0.2)
                    continue
            if self._retry_at is not None:
                if now < self._retry_at:
                    self._drain(0.2)
                    continue
                self._retry_at = None
                if self._rejoin():
                    self._backoff = 2.0
                else:
                    self._link_lost()
                    continue
            self.link.poll(timeout=0.2)
            if self.link.state == station_mod.ST_FAILED:
                if not self._link_lost():
                    break
                continue
            self.dhcp.tick()
            self.tcp.tick()
            self.registry.tick()
            if self.dhcp.bound() and not self._lease_announced:
                self._lease_announced = True
                self.on_lease(self.dhcp.lease)

    def _drain(self, timeout):
        """While disassociated: read and discard so the hub never blocks
        on us, but let the station notice nothing (it is not joined)."""
        if self.client is None or self.client.sock is None:
            time.sleep(timeout)
            return
        import select
        r, _, _ = select.select([self.client], [], [], timeout)
        if r:
            try:
                for _rx in self.client.recv_frames():
                    pass
            except ConnectionError:
                self.client.close()

    def _link_lost(self):
        """Schedule a rejoin with backoff; False if we should give up."""
        if not self.reconnect:
            self._slog("link lost")
            return False
        self.registry.tick()               # let the engine see link-down
        self.link.state = station_mod.ST_IDLE
        wait = self._backoff * random.uniform(0.8, 1.3)
        self._backoff = min(self._backoff * 2, 60.0)
        self._slog("link lost - rejoining in %.0fs" % wait)
        self._retry_at = time.time() + wait
        return True

    def stop(self):
        self._running = False

    def close(self):
        # Let services say goodbye while the link is still up — the WSD
        # service multicasts a Bye so Windows drops the device cleanly
        # instead of leaving a phantom instance that can wedge a later
        # install (especially across a restart).
        try:
            self.registry.stop()
        except Exception:
            pass
        try:
            self.link.deauth()
        except Exception:
            pass
        if self.client is not None:
            self.client.close()
        else:
            self.link.close()

    # ---- convenience ----------------------------------------------------
    @property
    def ip(self):
        return self.stack.ip

    def ping(self, dst_ip, **kw):
        self.stack.ping(dst_ip, **kw)

    # ---- hooks a subclass may override ----------------------------------
    def on_connected(self):
        pass

    def on_lease(self, lease):
        from .netstack import ip_str
        self._slog("lease: %s/%s gw=%s dns=%s (persona %s, TTL %d)" % (
            ip_str(lease["ip"]), ip_str(lease["netmask"]),
            ip_str(lease["gateway"]) if lease["gateway"] else "-",
            ip_str(lease["dns"]) if lease["dns"] else "-",
            self.persona, self.os_ttl))
