#!/usr/bin/env python3
"""windows-profiles.py CA.pem OUTDIR -- WLAN profiles for the lab networks."""
import os
import subprocess
import sys

ca, out = sys.argv[1:3]
fp = subprocess.check_output(
    ["openssl", "x509", "-in", ca, "-noout", "-fingerprint", "-sha1"],
    text=True).split("=")[1].strip().replace(":", " ").lower() + " "
P = "http://www.microsoft.com/provisioning/"


def write(name, ssid, auth, tail, enc="AES"):
    onex = "true" if "<OneX" in tail else "false"
    with open(os.path.join(out, name + ".xml"), "w") as f:
        f.write(f"""<?xml version="1.0"?>
<WLANProfile xmlns="http://www.microsoft.com/networking/WLAN/profile/v1"><name>{name}</name>
<SSIDConfig><SSID><name>{ssid}</name></SSID></SSIDConfig>
<connectionType>ESS</connectionType><connectionMode>manual</connectionMode>
<MSM><security><authEncryption><authentication>{auth}</authentication><encryption>{enc}</encryption><useOneX>{onex}</useOneX></authEncryption>{tail}</security></MSM></WLANProfile>
""")


def psk(name, ssid, auth):
    write(name, ssid, auth,
          "<sharedKey><keyType>passPhrase</keyType><protected>false</protected>"
          "<keyMaterial>wpa-lab-passphrase</keyMaterial></sharedKey>")


def method(t):
    c = f'xmlns="{P}EapCommon"'
    return (f"<EapMethod><Type {c}>{t}</Type><VendorId {c}>0</VendorId>"
            f"<VendorType {c}>0</VendorType><AuthorId {c}>0</AuthorId></EapMethod>")


def server(root):
    return ("<ServerValidation><DisableUserPromptForServerValidation>true"
            "</DisableUserPromptForServerValidation>"
            f"<ServerNames>radius.lab.test</ServerNames><TrustedRootCA>{root}"
            "</TrustedRootCA></ServerValidation>")


def eap(t, body):
    return (method(t) + f'<Config xmlns="{P}EapHostConfig">'
            f'<Eap xmlns="{P}BaseEapConnectionPropertiesV1">'
            f"<Type>{t}</Type>{body}</Eap></Config>")


def peap(root):
    return eap(25, f'<EapType xmlns="{P}MsPeapConnectionPropertiesV1">{server(root)}'
               "<FastReconnect>false</FastReconnect><InnerEapOptional>false</InnerEapOptional>"
               f'<Eap xmlns="{P}BaseEapConnectionPropertiesV1"><Type>26</Type>'
               f'<EapType xmlns="{P}MsChapV2ConnectionPropertiesV1">'
               "<UseWinLogonCredentials>false</UseWinLogonCredentials></EapType></Eap>"
               "<EnableQuarantineChecks>false</EnableQuarantineChecks>"
               "<RequireCryptoBinding>false</RequireCryptoBinding></EapType>")


tls = eap(13, f'<EapType xmlns="{P}EapTlsConnectionPropertiesV1"><CredentialsSource>'
          "<CertificateStore><SimpleCertSelection>true</SimpleCertSelection></CertificateStore>"
          f"</CredentialsSource>{server(fp)}<DifferentUsername>false</DifferentUsername></EapType>")


def ent(name, ssid, mode, cfg, auth="WPA2", enc="AES"):
    # No PMK caching, so every connect is a full login.
    write(name, ssid, auth, "<PMKCacheMode>disabled</PMKCacheMode>"
          '<OneX xmlns="http://www.microsoft.com/networking/OneX/v1">'
          f"<cacheUserData>true</cacheUserData><authMode>{mode}</authMode><EAPConfig>"
          f'<EapHostConfig xmlns="{P}EapHostConfig">{cfg}</EapHostConfig></EAPConfig></OneX>', enc)


psk("wpalab-WPA2", "Lab-WPA2", "WPA2PSK")
psk("wpalab-Mixed-WPA2", "Lab-Mixed", "WPA2PSK")
psk("wpalab-Mixed-WPA3", "Lab-Mixed", "WPA3SAE")
psk("wpalab-WPA3", "Lab-WPA3", "WPA3SAE")
psk("wpalab-WPA3-H2E", "Lab-WPA3-H2E", "WPA3SAE")
for tag in ("WPA2", "Mixed", "WPA3"):
    ent(f"wpalab-ENT-{tag}-PEAP", f"Lab-ENT-{tag}", "user", peap(fp))
    ent(f"wpalab-ENT-{tag}-TLS", f"Lab-ENT-{tag}", "machine", tls)
# "WPA3" is the 192-bit mode's original name, and the only one Windows 10
# knows; Windows 11 takes it as WPA3ENT192.
ent("wpalab-ENT-192-TLS", "Lab-ENT-192", "machine", tls, "WPA3", "GCMP256")
ent("wpalab-ENT-BadPassword", "Lab-ENT-WPA2", "user", peap(fp))
ent("wpalab-ENT-BadCA", "Lab-ENT-WPA2", "user", peap("00 " * 20))
