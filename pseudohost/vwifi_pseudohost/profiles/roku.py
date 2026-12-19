#
# vwifi-pseudohost - Roku streaming player / Roku TV profile
#
# SPDX-License-Identifier: GPL-2.0-or-later
#
# A Roku on the lobby TV.  LAN surface: SSDP (it answers M-SEARCH for
# roku:ecp and DIAL and announces itself), and the External Control
# Protocol on TCP 8060 - plain HTTP that serves /query/device-info and
# accepts keypress POSTs with no authentication, a classic finding.
# Outbound: the roku plan's constant logging to *.logs.roku.com, ads and
# API endpoints.
#
from ..host import PseudoHost
from ..netservices import SimpleHTTPService
from ..ssdp import SSDPResponder, Target, uuid_from_mac

_SERVER = "Roku/14.0.4 UPnP/1.0 Roku/14.0.4"
_LOCATION = "http://{ip}:8060/"
SERIAL = "X01400ABCDEF"


def _targets(host):
    base = uuid_from_mac(host.mac)
    return [
        Target("roku:ecp", "uuid:roku:ecp:%s" % SERIAL, location=_LOCATION,
               server=_SERVER),
        Target("upnp:rootdevice", "%s::upnp:rootdevice" % base,
               location=_LOCATION, server=_SERVER),
        Target("urn:dial-multiscreen-org:service:dial:1",
               "%s::urn:dial-multiscreen-org:service:dial:1" % base,
               location="http://{ip}:8060/dial/dd.xml", server=_SERVER),
    ]


def _device_info(svc):
    h = svc.host
    mac = ":".join("%02x" % b for b in h.mac)
    return ("<?xml version=\"1.0\" encoding=\"UTF-8\" ?>\n<device-info>\n"
            "<udn>%s</udn>\n<serial-number>%s</serial-number>\n"
            "<vendor-name>Roku</vendor-name>\n<model-name>Roku Express"
            "</model-name>\n<model-number>3930X</model-number>\n"
            "<friendly-device-name>Lobby TV</friendly-device-name>\n"
            "<wifi-mac>%s</wifi-mac>\n<network-type>wifi</network-type>\n"
            "<network-name>%s</network-name>\n<software-version>14.0.4"
            "</software-version>\n<developer-enabled>false"
            "</developer-enabled>\n<power-mode>PowerOn</power-mode>\n"
            "</device-info>\n" % (uuid_from_mac(h.mac), SERIAL, mac,
                                  h.essid or ""))


def _root(svc):
    return ("<?xml version=\"1.0\" encoding=\"UTF-8\" ?>\n<root xmlns="
            "\"urn:schemas-upnp-org:device-1-0\"><specVersion><major>1"
            "</major><minor>0</minor></specVersion><device><deviceType>"
            "urn:roku-com:device:player:1-0</deviceType><friendlyName>"
            "Lobby TV</friendlyName><manufacturer>Roku</manufacturer>"
            "<modelName>Roku Express</modelName><serialNumber>%s"
            "</serialNumber><UDN>%s</UDN></device></root>\n" % (
                SERIAL, uuid_from_mac(svc.host.mac)))


def _ecp():
    return SimpleHTTPService(port=8060, server="Roku/14.0.4 UPnP/1.0",
                             routes={
                                 "/": ("text/xml", _root),
                                 "/query/device-info": ("text/xml",
                                                        _device_info),
                                 "/query/apps": ("text/xml",
                                                 "<apps><app id=\"12\">"
                                                 "Netflix</app><app id=\""
                                                 "837\">YouTube</app></apps>"),
                                 "/dial/dd.xml": ("text/xml", _root),
                             }, default=("text/plain", ""))


def _ssdp():
    return SSDPResponder(target_factory=_targets, server=_SERVER,
                         announce_period=30.0)


class RokuPlayer(PseudoHost):
    persona = "roku"
    os_ttl = 64
    hostname = "Roku-Lobby"
    mac_oui = bytes.fromhex("d83134")          # Roku, Inc.
    icmp = True
    dhcp_params = "embedded"
    user_agent = "Roku/DVP-14.0 (14.0.4.5245-46)"
    services = [_ssdp, _ecp]
    traffic = ["roku"]
