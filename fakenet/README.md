# fakenet — an offline internet for lab networks

Plug a namespace into a lab's WAN bridge as the "ISP" and every flow the
lab sends upstream gets a believable answer, with nothing leaving the
machine. Built for portable exercises that must not depend on venue
Wi-Fi, and that should not send simulated devices' telemetry to real
vendors.

| | fake mode (default) | real mode |
|---|---|---|
| DNS | every name resolves to a stable address in a range that fits the vendor (Apple 17/8, Google 142.250/15, Microsoft 13.107/16 ...); the exact answers connectivity checks expect (`dns.msftncsi.com` = 131.107.255.255 ...) | forwarded upstream, except `local_zones` |
| TCP | one catch-all listener behind an nft redirect: TLS is terminated with a leaf minted per SNI and signed by fakenet's CA; HTTP answers NCSI, captive.apple.com, generate_204, Ubuntu and Firefox checks correctly and serves plausible pages otherwise; push channels are held open and acknowledged; SMTP accepts mail (STARTTLS on 25/587, implicit TLS on 465) | routed out through a host veth and masqueraded onto the host's default route |
| UDP | NTP answers with real time, SIP REGISTER gets 200 OK, the rest (QUIC, RTP) is swallowed | routed out |

Every query and connection is one line in `/var/log/fakenet/fakenet.log`:
the instructor's view of what the simulated network is doing.

```bash
sudo make install                        # files + fakenet.service
sudoedit /etc/fakenet/fakenet.json       # bridge, addresses, local_zones
sudo systemctl enable --now fakenet
sudo fakenet-ctl status
sudo fakenet-ctl mode real               # or: fake
```

Trust `/var/lib/fakenet/ca.pem` inside lab VMs and HTTPS browsing works
offline without certificate warnings.

Configuration (`fakenet.json.example`): `bridge` (the lab WAN bridge),
`listen_cidr` / `listen_ip` (the ISP gateway the lab router points at),
`mode`, `sink_ip` (where `local_zones` resolve in real mode),
`upstream_dns`, `local_zones`, `records` (fixed name -> IPv4).
