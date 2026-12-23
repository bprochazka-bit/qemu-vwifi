# fakeweb - believable websites for fakenet
#
# SPDX-License-Identifier: GPL-2.0-or-later
#
# Every host gets a small generated site: a home page, section and article
# pages, a search page, and the CSS, script, image and font files those
# pages pull in, with real-world sizes.  Everything is derived from the
# host and path, so the same URL always gives the same page (and caches
# like a real one), and pages link to each other and to related sites, so
# a browser (or a script driving one) can wander from site to site.
#
# Nothing here copies a real site: names, text and look are generic,
# picked from the host name's theme (real estate, news, search, shop ...).
#
import gzip
import hashlib
import html
import json
import random
import re
import struct
import threading
import urllib.parse
import zlib

# --------------------------------------------------------------- themes
THEMES = {
    "realestate": {
        "match": ("zillow", "redfin", "realtor", "trulia", "homes", "flexmls",
                  "harborview", "realty", "remax", "compass", "apartments",
                  "sentrilock"),
        "color": ("#006aff", "#0b1f3a"),
        "sections": ("buy", "rent", "sell", "mortgage", "agents", "news"),
        "peers": ("www.zillow.com", "www.redfin.com", "www.realtor.com",
                  "www.trulia.com", "www.homes.com", "www.bankrate.com"),
        "heads": ("{n} Homes for Sale in {place}", "Open House This Weekend: {place}",
                  "{place} Housing Market Report, {month}",
                  "{n} Things to Check Before You Buy in {place}",
                  "What ${k}K Buys You in {place}",
                  "First-Time Buyer Guide: {place}",
                  "{n}-Bedroom Colonial Near {place} Harbor"),
    },
    "finance": {
        "match": ("bank", "chase", "wellsfargo", "bofa", "capitalone",
                  "intuit", "mortgage", "lending", "fidelity", "schwab",
                  "qualia", "docusign", "credit"),
        "color": ("#117aca", "#0c2340"),
        "sections": ("mortgages", "savings", "credit-cards", "loans",
                     "investing", "help"),
        "peers": ("www.bankrate.com", "www.chase.com", "www.nerdwallet.com",
                  "www.wellsfargo.com", "www.zillow.com"),
        "heads": ("Today's Mortgage Rates: 30-Year Fixed at {r}%",
                  "How Much House Can You Afford on ${k}K?",
                  "{n} Ways to Raise Your Credit Score",
                  "Refinance Rates Fall for the {nth} Week",
                  "Closing Costs Explained, Line by Line",
                  "Escrow Accounts: What Buyers Should Know"),
    },
    "news": {
        "match": ("news", "cnn", "nytimes", "bbc", "post", "times", "npr",
                  "reuters", "apnews", "guardian", "herald", "tribune",
                  "globe", "msn", "yahoo"),
        "color": ("#c4161c", "#111111"),
        "sections": ("us", "world", "politics", "business", "tech",
                     "local", "weather", "opinion"),
        "peers": ("www.npr.org", "www.reuters.com", "apnews.com",
                  "www.cnn.com", "www.weather.com", "www.espn.com"),
        "heads": ("{place} Council Approves Waterfront Plan",
                  "Storm Expected to Bring {n} Inches of Rain to {place}",
                  "Ferry Service Resumes After {n}-Day Pause",
                  "Local Schools Report Record Enrollment",
                  "Markets Close Higher as Rates Hold Steady",
                  "{n} Takeaways From Last Night's Town Meeting",
                  "Harbor Dredging Project Enters {nth} Phase"),
    },
    "sports": {
        "match": ("espn", "sport", "nfl", "nba", "mlb", "nhl", "athletic"),
        "color": ("#cc0000", "#1d1d1d"),
        "sections": ("nfl", "nba", "mlb", "nhl", "college", "scores"),
        "peers": ("www.espn.com", "www.cbssports.com", "www.nfl.com",
                  "www.reddit.com"),
        "heads": ("Late Field Goal Seals {n}-Point Win",
                  "Power Rankings, Week {n}",
                  "Trade Deadline: {n} Moves That Make Sense",
                  "Injury Report: Starter Out {n} Weeks",
                  "Five Takeaways From Sunday's Games"),
    },
    "weather": {
        "match": ("weather", "accuweather", "wunderground", "noaa"),
        "color": ("#1f64b3", "#0a2a4f"),
        "sections": ("today", "hourly", "10-day", "radar", "maps", "alerts"),
        "peers": ("www.weather.com", "www.accuweather.com", "www.npr.org"),
        "heads": ("{place}: High {t}°, Chance of Showers {p}%",
                  "Coastal Flood Advisory Until {h} PM",
                  "Weekend Outlook: Clearing Skies, Highs Near {t}°",
                  "Wind Gusts to {n} mph Along the Coast"),
    },
    "shop": {
        "match": ("amazon", "target", "walmart", "ebay", "etsy", "bestbuy",
                  "homedepot", "lowes", "wayfair", "ikea", "costco", "shop"),
        "color": ("#e47911", "#232f3e"),
        "sections": ("deals", "home", "kitchen", "garden", "electronics",
                     "furniture", "orders"),
        "peers": ("www.amazon.com", "www.target.com", "www.homedepot.com",
                  "www.wayfair.com", "www.etsy.com"),
        "heads": ("{n}-Piece Patio Set, Weather-Resistant",
                  "Cordless Drill Kit with {n} Batteries",
                  "Moving Boxes, Pack of {n}",
                  "Smart Doorbell with HD Video",
                  "Coastal Area Rug, {n}x{k} ft",
                  "Stainless Coffee Maker, {n}-Cup"),
    },
    "social": {
        "match": ("reddit", "facebook", "instagram", "twitter", "x.com",
                  "tiktok", "pinterest", "linkedin", "nextdoor", "youtube"),
        "color": ("#ff4500", "#1a1a1b"),
        "sections": ("popular", "home", "explore", "watch", "groups",
                     "notifications"),
        "peers": ("www.reddit.com", "www.youtube.com", "www.facebook.com",
                  "www.instagram.com", "nextdoor.com"),
        "heads": ("Anyone know a good plumber near {place}?",
                  "Just closed on our first house!",
                  "{n} Hours in {place}: What to See",
                  "Is it a good time to sell? (long post)",
                  "Found this old map of the harbor",
                  "Weekend farmers market photos"),
    },
    "mail": {
        "match": ("mail", "outlook", "office", "live.com", "proton"),
        "color": ("#0f6cbd", "#242424"),
        "sections": ("inbox", "sent", "drafts", "archive", "calendar",
                     "contacts"),
        "peers": ("outlook.office.com", "mail.google.com", "www.office.com"),
        "heads": ("Re: Showing on Saturday",
                  "Your statement is ready",
                  "Order #{k}{n}{n} has shipped",
                  "Inspection report attached",
                  "Invitation: Closing call @ {h} PM",
                  "Weekly digest: {n} new listings"),
    },
}
GENERIC = {
    "color": ("#2f6b8a", "#13233a"),
    "sections": ("products", "solutions", "blog", "support", "about",
                 "contact"),
    "peers": ("www.wikipedia.org", "www.reddit.com", "www.npr.org",
              "www.weather.com", "www.amazon.com"),
    "heads": ("Introducing Our {nth} Generation Platform",
              "{n} Tips to Get More Done This Week",
              "Customer Story: How {place} Teams Work Faster",
              "Release Notes, Version {n}.{k}",
              "Getting Started in {n} Steps"),
}
SEARCH_HOSTS = ("google.", "bing.", "duckduckgo.", "search.", "yahoo.")

PLACES = ("Harborview", "Salem", "Marblehead", "Gloucester", "Rockport",
          "Beverly", "Newburyport", "Portsmouth", "Kittery", "Mystic",
          "Bar Harbor", "Camden", "Provincetown", "Plymouth", "Cohasset")
WORDS = ("the", "and", "to", "of", "a", "in", "for", "is", "on", "that",
         "with", "as", "it", "at", "by", "this", "from", "are", "be", "or",
         "home", "market", "buyers", "harbor", "local", "price", "week",
         "town", "coast", "service", "update", "new", "plan", "today",
         "families", "school", "street", "rates", "season", "view", "water",
         "community", "report", "office", "value", "listing", "inspection",
         "closing", "weekend", "neighborhood", "storm", "ferry", "board")
MONTHS = ("January", "February", "March", "April", "May", "June", "July",
          "August", "September", "October", "November", "December")
NTH = ("second", "third", "fourth", "fifth", "sixth")


def theme_for(host):
    h = host.lower()
    for name, t in THEMES.items():
        if any(m in h for m in t["match"]):
            return name, t
    return "generic", GENERIC


def site_name(host):
    """'www.harborviewrealty.com' -> 'Harborviewrealty'."""
    parts = [p for p in host.lower().split(".")
             if p not in ("www", "m", "mobile", "com", "org", "net", "co",
                          "uk", "io", "us", "gov", "edu")]
    base = parts[-1] if parts else host
    return base[:1].upper() + base[1:]


def rng_for(*key):
    return random.Random(hashlib.sha256("|".join(key).encode()).digest())


def headline(r, t):
    return r.choice(t["heads"]).format(
        n=r.randint(2, 12), k=r.randint(3, 9), r="%.2f" % r.uniform(5.6, 7.2),
        place=r.choice(PLACES), month=r.choice(MONTHS), nth=r.choice(NTH),
        t=r.randint(38, 84), p=r.randint(10, 80), h=r.randint(1, 9))


def sentence(r):
    w = [r.choice(WORDS) for _ in range(r.randint(8, 22))]
    s = " ".join(w)
    return s[:1].upper() + s[1:] + "."


def slug(text):
    return re.sub(r"[^a-z0-9]+", "-", text.lower()).strip("-")[:60]


# ------------------------------------------------------------- assets
def asset_names(host):
    """Hashed asset paths, stable per host (a 'build' of the site)."""
    h = hashlib.sha1(host.encode()).hexdigest()
    return {"css": "/static/css/main.%s.css" % h[:8],
            "js": "/static/js/app.%s.js" % h[8:16],
            "vendor": "/static/js/vendor.%s.js" % h[16:24],
            "font": "/static/fonts/sans.%s.woff2" % h[24:32]}


def png(w, h, seed, noise):
    """A valid RGB PNG: a two-colour gradient scene with fine grain.
    `noise` > 0 adds 2 bits of grain to every pixel, which is what makes
    the file photo-sized (photos don't compress)."""
    r = random.Random(seed)
    # Sky over water or land, in calm colours.
    c1 = [r.randint(120, 200), r.randint(160, 215), r.randint(190, 240)]
    c2 = [r.randint(50, 130), r.randint(85, 150), r.randint(60, 150)]
    horizon = r.randint(h // 3, 2 * h // 3)
    rows = []
    mask = int.from_bytes(b"\x03" * (w * 3), "big")
    for y in range(h):
        t = y / max(1, h - 1)
        base = bytes(int(c1[i] * (1 - t) + c2[i] * t) for i in range(3))
        if y > horizon:
            base = bytes(max(0, b - 35) for b in base)
        row = base * w
        if noise:
            n = len(row)
            row = (int.from_bytes(row, "big") ^ (int.from_bytes(
                r.randbytes(n), "big") & mask)).to_bytes(n, "big")
        rows.append(b"\x00" + row)
    raw = zlib.compress(b"".join(rows), 6)

    def chunk(tag, data):
        c = struct.pack(">I", len(data)) + tag + data
        return c + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)
    return (b"\x89PNG\r\n\x1a\n" +
            chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0)) +
            chunk(b"IDAT", raw) + chunk(b"IEND", b""))


def css(host, t):
    main, dark = t["color"]
    r = rng_for(host, "css")
    base = """:root{--brand:%s;--ink:%s;--muted:#5f6b7a;--line:#e3e7ee}
*{box-sizing:border-box}body{margin:0;font:15px/1.5 "Segoe UI",Roboto,Helvetica,Arial,sans-serif;color:var(--ink);background:#f6f8fb}
a{color:var(--brand);text-decoration:none}a:hover{text-decoration:underline}
header.top{background:var(--ink);color:#fff;position:sticky;top:0;z-index:5}
header.top .wrap{display:flex;align-items:center;gap:22px;height:58px}
header.top .logo{font-weight:800;font-size:22px;color:#fff;letter-spacing:-.5px}
header.top nav a{color:#dfe6f0;margin-right:16px;font-size:14px;text-transform:capitalize}
header.top form{margin-left:auto;display:flex}header.top input{border:0;border-radius:18px 0 0 18px;padding:7px 14px;width:260px}
header.top button{border:0;border-radius:0 18px 18px 0;background:var(--brand);color:#fff;padding:7px 14px;cursor:pointer}
.wrap{max-width:1180px;margin:0 auto;padding:0 20px}
.hero{position:relative;margin:22px 0;border-radius:10px;overflow:hidden;background:#cfd8e3}
.hero img{width:100%%;height:320px;object-fit:cover;display:block}
.hero .cap{position:absolute;left:0;right:0;bottom:0;padding:26px 28px;background:linear-gradient(transparent,rgba(0,0,0,.65));color:#fff}
.hero .cap h1{margin:0 0 6px;font-size:30px;line-height:1.2}.hero .cap a{color:#fff}
.grid{display:grid;grid-template-columns:repeat(auto-fill,minmax(260px,1fr));gap:20px;margin:20px 0 34px}
.card{background:#fff;border:1px solid var(--line);border-radius:10px;overflow:hidden}
.card img{width:100%%;height:160px;object-fit:cover;display:block;background:#dde3ea}
.card .body{padding:12px 14px 16px}.card h3{margin:0 0 6px;font-size:17px;line-height:1.3}
.card h3 a{color:var(--ink)}.card p{margin:0;color:var(--muted);font-size:14px}
.tag{display:inline-block;font-size:11px;font-weight:700;text-transform:uppercase;color:var(--brand);margin-bottom:4px}
article.post{background:#fff;border:1px solid var(--line);border-radius:10px;padding:28px 36px;margin:22px 0}
article.post h1{font-size:32px;line-height:1.2;margin:0 0 8px}.byline{color:var(--muted);font-size:13px;margin-bottom:18px}
article.post img{width:100%%;border-radius:8px;margin:12px 0}
.layout{display:grid;grid-template-columns:1fr 300px;gap:24px}aside .box{background:#fff;border:1px solid var(--line);border-radius:10px;padding:14px 16px;margin:22px 0}
aside h4{margin:0 0 8px}aside li{margin:6px 0}
.results{max-width:720px;margin:22px 0}.result{margin:0 0 22px}.result .u{color:#1e7b34;font-size:13px}
.result h3{margin:2px 0;font-size:19px;font-weight:500}.result p{margin:0;color:var(--muted)}
footer{background:#0d1622;color:#9fb0c3;padding:30px 0;margin-top:30px;font-size:13px}footer a{color:#c9d6e5;margin-right:14px}
@media(max-width:760px){.layout{grid-template-columns:1fr}header.top form,header.top nav{display:none}.hero img{height:200px}article.post{padding:18px}}
""" % (main, dark)
    # Real bundles are mostly utility classes; pad to a realistic size.
    pad = []
    for i in range(r.randint(900, 2400)):
        pad.append(".u-%x{margin:%dpx %dpx;padding:%dpx;color:#%06x}" % (
            i, r.randint(0, 24), r.randint(0, 24), r.randint(0, 16),
            r.getrandbits(24)))
    return (base + "\n".join(pad) + "\n").encode()


def js(host, which):
    r = rng_for(host, which)
    if which == "vendor":
        blob = ",".join('"%s"' % r.randbytes(r.randint(20, 60)).hex()
                        for _ in range(r.randint(1500, 4000)))
        return ("/*! vendor bundle */\n!function(){var t=[%s];"
                "window.__v=t.length}();\n" % blob).encode()
    # The app bundle does what sites do after load: a feed request and an
    # analytics beacon now and then while the page stays open.
    code = """/*! app */
(function(){
  function beacon(ev){try{navigator.sendBeacon("/api/collect",JSON.stringify({e:ev,p:location.pathname,t:Date.now()}));}catch(e){}}
  addEventListener("load",function(){beacon("view");
    fetch("/api/feed?p="+encodeURIComponent(location.pathname)).catch(function(){});});
  var n=0;setInterval(function(){if(!document.hidden&&n++<20)beacon("ping");},45000);
  addEventListener("scroll",function(){if(!window.__s){window.__s=1;beacon("scroll");}},{passive:true});
})();
"""
    pad = ";".join("var _%x=function(a,b){return a*%d+b}" % (i, r.randint(1, 999))
                   for i in range(r.randint(1500, 5000)))
    return (code + pad + ";\n").encode()


# -------------------------------------------------------------- pages
def page(host, title, body, t, desc=""):
    a = asset_names(host)
    name = site_name(host)
    nav = "".join('<a href="/%s/">%s</a>' % (s, s.replace("-", " "))
                  for s in t["sections"])
    r = rng_for(host, "state", title)
    # Many sites ship their page data as a JSON blob; it's much of the size.
    state = json.dumps({"page": title, "items": [
        {"id": r.getrandbits(40), "t": sentence(r), "s": r.randint(1, 9999)}
        for _ in range(r.randint(60, 240))]})
    return ("""<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>%(title)s | %(name)s</title>
<meta name="description" content="%(desc)s">
<link rel="icon" href="/favicon.ico">
<link rel="preload" href="%(font)s" as="font" type="font/woff2" crossorigin>
<link rel="stylesheet" href="%(css)s">
<script defer src="%(vendor)s"></script><script defer src="%(js)s"></script>
</head><body>
<header class="top"><div class="wrap"><a class="logo" href="/">%(name)s</a>
<nav>%(nav)s</nav>
<form action="/search" method="get"><input name="q" type="search" placeholder="Search %(name)s" aria-label="Search"><button>Search</button></form>
</div></header>
<main class="wrap">%(body)s</main>
<footer><div class="wrap"><a href="/about/">About</a><a href="/help/">Help</a><a href="/privacy/">Privacy</a><a href="/terms/">Terms</a>
<p>&copy; 2026 %(name)s. All rights reserved.</p></div></footer>
<script id="__STATE__" type="application/json">%(state)s</script>
</body></html>
""" % {"title": html.escape(title), "name": html.escape(name),
       "desc": html.escape(desc or title), "nav": nav, "body": body,
       "css": a["css"], "js": a["js"], "vendor": a["vendor"],
       "font": a["font"], "state": state.replace("</", "<\\/")}).encode()


def card(r, host, t, section=None):
    sec = section or r.choice(t["sections"])
    h = headline(r, t)
    href = "/%s/%s-%d" % (sec, slug(h), r.randint(10000, 999999))
    return ('<div class="card"><a href="%s"><img loading="lazy" src="/img/%x.png" alt=""></a>'
            '<div class="body"><span class="tag">%s</span><h3><a href="%s">%s</a></h3>'
            '<p>%s</p></div></div>' % (href, r.getrandbits(32), sec.replace("-", " "),
                                       href, html.escape(h), html.escape(sentence(r))))


def home(host, t, section=None):
    r = rng_for(host, "home", section or "")
    lead = headline(r, t)
    lead_href = "/%s/%s-%d" % (section or r.choice(t["sections"]), slug(lead),
                               r.randint(10000, 999999))
    cards = "".join(card(r, host, t, section) for _ in range(r.randint(9, 18)))
    peers = "".join('<li><a href="https://%s/">%s</a></li>' % (p, site_name(p))
                    for p in t["peers"] if p != host)
    body = ('<div class="hero"><img src="/img/%x.png" alt=""><div class="cap">'
            '<h1><a href="%s">%s</a></h1><p>%s</p></div></div>'
            '<div class="layout"><div class="grid">%s</div>'
            '<aside><div class="box"><h4>Around the web</h4><ul>%s</ul></div></aside></div>'
            % (r.getrandbits(32), lead_href, html.escape(lead),
               html.escape(sentence(r)), cards, peers))
    title = (section or "home").replace("-", " ").title() if section else \
        "Home"
    return page(host, title, body, t)


def article(host, t, path):
    r = rng_for(host, "article", path)
    words = path.rstrip("/").rsplit("/", 1)[-1].rsplit("-", 1)[0]
    title = words.replace("-", " ").title() if words else headline(r, t)
    paras = []
    for i in range(r.randint(6, 14)):
        paras.append("<p>%s</p>" % " ".join(sentence(r)
                                            for _ in range(r.randint(3, 7))))
        if i == 2:
            paras.append('<img loading="lazy" src="/img/%x.png" alt="">'
                         % r.getrandbits(32))
    related = "".join('<li><a href="/%s/%s-%d">%s</a></li>' % (
        r.choice(t["sections"]), slug(h), r.randint(10000, 999999),
        html.escape(h)) for h in (headline(r, t) for _ in range(6)))
    body = ('<div class="layout"><article class="post"><h1>%s</h1>'
            '<div class="byline">By %s &middot; %s %d, 2026</div>'
            '<img src="/img/%x.png" alt="">%s</article>'
            '<aside><div class="box"><h4>Related</h4><ul>%s</ul></div>'
            '<div class="box"><h4>Elsewhere</h4><ul>%s</ul></div></aside></div>'
            % (html.escape(title),
               r.choice(("Staff", "A. Morgan", "J. Ellis", "R. Patel",
                         "K. Brooks", "T. Nguyen")),
               r.choice(MONTHS), r.randint(1, 28), r.getrandbits(32),
               "".join(paras), related,
               "".join('<li><a href="https://%s/">%s</a></li>'
                       % (p, site_name(p)) for p in t["peers"][:4])))
    return page(host, title, body, t, desc=sentence(r))


def search_home(host, t):
    name = site_name(host)
    body = ('<div style="text-align:center;padding:110px 0 160px">'
            '<div style="font-size:64px;font-weight:800;color:var(--brand);'
            'letter-spacing:-2px">%s</div><form action="/search" method="get" '
            'style="margin:26px auto;max-width:560px;display:flex">'
            '<input name="q" type="search" autofocus aria-label="Search" '
            'style="flex:1;padding:13px 20px;border:1px solid #cfd6df;'
            'border-radius:26px 0 0 26px;font-size:16px">'
            '<button style="border:0;border-radius:0 26px 26px 0;'
            'background:var(--brand);color:#fff;padding:0 22px">Search</button>'
            '</form></div>' % html.escape(name))
    return page(host, name, body, t)


def search(host, t, q):
    r = rng_for(host, "search", q)
    qt = q.strip() or "harborview"
    _, qtheme = theme_for(qt.replace(" ", ""))
    if qtheme is GENERIC:
        # Pick a theme from the words people search for here.
        for word, name in (("mortgage", "finance"), ("rate", "finance"),
                           ("home", "realestate"), ("house", "realestate"),
                           ("realty", "realestate"), ("weather", "weather"),
                           ("news", "news"), ("score", "sports"),
                           ("buy", "shop")):
            if word in qt.lower():
                qtheme = THEMES[name]
                break
    hosts = list(qtheme["peers"]) + list(t["peers"])
    res = []
    for _ in range(10):
        h2 = r.choice(hosts)
        head = headline(r, qtheme)
        sec = r.choice(qtheme["sections"])
        url = "https://%s/%s/%s-%d" % (h2, sec, slug(head),
                                       r.randint(10000, 999999))
        res.append('<div class="result"><div class="u">%s</div><h3><a href="%s">%s'
                   '</a></h3><p>%s</p></div>' % (
                       html.escape(h2 + " › " + sec), url, html.escape(head),
                       html.escape(sentence(r) + " " + sentence(r))))
    body = ('<div class="results"><p class="byline">About %s results for '
            '<b>%s</b></p>%s</div>' % ("{:,}".format(r.randint(10**5, 10**8)),
                                      html.escape(qt), "".join(res)))
    return page(host, qt + " - Search", body, t)


# ------------------------------------------------------------ dispatch
_cache = {}
_order = []
_lock = threading.Lock()
CACHE_MAX = 400


def _cached(key, make):
    with _lock:
        v = _cache.get(key)
    if v is not None:
        return v
    v = make()
    with _lock:
        _cache[key] = v
        _order.append(key)
        while len(_order) > CACHE_MAX:
            _cache.pop(_order.pop(0), None)
    return v


def is_browser(headers):
    ua = headers.get("user-agent", "")
    return ua.startswith("Mozilla/") or "Dalvik" in ua


def respond(host, path, method, headers):
    """(status, content_type, body, extra_headers) or None to fall back."""
    host = (host or "").lower().split(":")[0]
    if not host or re.match(r"^[\d.]+$", host):
        return None
    if not is_browser(headers):
        return None
    sp = urllib.parse.urlsplit(path)
    p, qs = sp.path or "/", urllib.parse.parse_qs(sp.query)
    tname, t = theme_for(host)
    static = "Cache-Control: public, max-age=31536000, immutable\r\n"
    a = asset_names(host)
    if p == a["css"]:
        body, ct, extra = _cached((host, "css"), lambda: css(host, t)), \
            "text/css; charset=utf-8", static
    elif p in (a["js"], a["vendor"]):
        which = "vendor" if p == a["vendor"] else "app"
        body, ct, extra = _cached((host, which), lambda: js(host, which)), \
            "application/javascript; charset=utf-8", static
    elif p == a["font"] or p.endswith((".woff2", ".woff")):
        body = _cached((host, "font"), lambda: rng_for(host, "font").randbytes(
            rng_for(host, "fs").randint(18000, 42000)))
        ct, extra = "font/woff2", static
    elif p == "/favicon.ico" or p.endswith("apple-touch-icon.png"):
        body = _cached((host, "ico"), lambda: png(32, 32, host, 0.0))
        ct, extra = "image/png", "Cache-Control: public, max-age=86400\r\n"
    elif p.endswith((".png", ".jpg", ".jpeg", ".webp", ".gif")):
        def mk():
            r = rng_for(host, p)
            w, h = r.choice(((480, 270), (400, 300), (560, 315), (640, 360)))
            return png(w, h, host + p, 1)
        body = _cached((host, p), mk)
        ct, extra = "image/png", static
    elif p.endswith((".css", ".js", ".svg", ".map", ".txt", ".pdf",
                     ".mp4", ".m3u8", ".ts")):
        return None
    elif p in ("/search", "/results", "/s") or (p == "/" and "q" in qs) or \
            (any(s in host for s in SEARCH_HOSTS) and "q" in qs):
        q = (qs.get("q") or qs.get("query") or [""])[0]
        body = _cached((host, "search", q), lambda: search(host, t, q))
        ct, extra = "text/html; charset=utf-8", ""
    elif p.count("/") >= 2 and not p.endswith("/"):
        body = _cached((host, p), lambda: article(host, t, p))
        ct, extra = "text/html; charset=utf-8", ""
    elif p == "/" and any(s in host for s in SEARCH_HOSTS):
        body = _cached((host, "shome"), lambda: search_home(host, t))
        ct, extra = "text/html; charset=utf-8", ""
    else:
        sec = p.strip("/").split("/")[0] or None
        body = _cached((host, "home", sec), lambda: home(host, t, sec))
        ct, extra = "text/html; charset=utf-8", ""
    if ct.startswith(("text/", "application/javascript")) and \
            "gzip" in headers.get("accept-encoding", ""):
        raw = body
        body = _cached(("gz", hashlib.sha1(raw).digest()),
                       lambda: gzip.compress(raw, 6))
        extra += "Content-Encoding: gzip\r\nVary: Accept-Encoding\r\n"
    return "200 OK", ct, body, extra
