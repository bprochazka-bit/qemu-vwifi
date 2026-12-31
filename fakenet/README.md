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
offline without certificate warnings. The CA has a Subject Key Identifier
and every leaf has an Authority Key Identifier, which strict verifiers
such as OpenSSL `X509_STRICT` (the default in Python 3.13) require. A CA
made by an older fakenet without the SKI is re-issued once at startup,
with the same key and name, so existing trust keeps working. The old copy
is kept as `ca.pem.pre-ski`.

Configuration (`fakenet.json.example`): `bridge` (the lab WAN bridge),
`listen_cidr` / `listen_ip` (the ISP gateway the lab router points at),
`mode`, `sink_ip` (where `local_zones` resolve in real mode),
`upstream_dns`, `local_zones`, `records` (fixed name -> IPv4).

## Web pages

Browsers (Mozilla/... or Dalvik user agents) get a generated site for any
host no special answer covers (`fakeweb.py`): home, section, article and
search pages with links between sites, plus their CSS, scripts, font and
photo-sized images. A URL always gives the same page.

A real site fleet can serve the hosts it knows instead. With

```json
"web_upstream": {"address": "127.0.0.1:8000", "registry": "/etc/backlot/sites.yaml"}
```

requests (HTTP, or HTTPS after fakenet's TLS) for any hostname in that
registry (cf2 / backlot `sites.yaml`; `www.` and bare names map onto each
other) are passed to the fleet's web service in fakenet's namespace with
`X-Forwarded-Proto/Host/For`. Connectivity-check paths (`/generate_204`,
`/connecttest.txt`, `/hotspot-detect.html` ...) are still answered here,
and if the fleet is down the request falls back to fakeweb. The registry
is re-read when it changes. Log lines for passed requests carry `[fleet]`.

### Speed tests

`fakespeed.py` is the server side of the well-known speed tests, at the names
and addresses their pages measure against: `speed.cloudflare.com/__down`,
`/__up`, `*.nflxvideo.net/speedtest` (fast.com), and `speedtest.*` and
`speed.googlefiber.net` with Ookla's `/download`, `/upload` and older files,
which `speedtest-cli` uses. It makes and drops the bytes as they pass, so the
line decides the speed. The pages themselves are cf2's (`backlot/nettools`).

### Files from other sites

Pages often load fonts, scripts and images from other hosts (Google Fonts,
a CDN). With `"mirror": "/var/lib/fakenet/mirror"` fakenet serves real
copies of those at their real addresses. Collect them on a machine with
internet, then copy the directory over; the index is re-read when it
changes:

```bash
fakenet-mirror -d mirror --scan /opt/projects/cf2      # fetch what pages use
fakenet-mirror -d mirror --scan /opt/projects/cf2 --check   # offline: gaps
```

The scan reads files, so it can't see addresses a script builds at run
time. Those show up in the log as `mirror: MISSING style|script|font ...`
when a browser asks; pass them to `fakenet-mirror` as URLs. Until then the
browser gets an empty stylesheet or script, or a 404 for a font, not a web
page. Served copies are logged with `[mirror]`.
