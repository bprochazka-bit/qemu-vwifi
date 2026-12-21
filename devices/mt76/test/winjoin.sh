#!/bin/bash
# Join the winvm.sh guest to SSID $1 (WPA2 passphrase $2, or "open"), then DHCP/ping/HTTP to $3; remove the profile after.
SSID=$1 PSK=$2 GW=$3
if [ "$PSK" = open ]; then SEC='<authEncryption><authentication>open</authentication><encryption>none</encryption><useOneX>false</useOneX></authEncryption>'
else SEC="<authEncryption><authentication>WPA2PSK</authentication><encryption>AES</encryption><useOneX>false</useOneX></authEncryption><sharedKey><keyType>passPhrase</keyType><protected>false</protected><keyMaterial>$PSK</keyMaterial></sharedKey>"; fi
python3 /tmp/mt7612u/win/winps.py "
\$x = '<?xml version=\"1.0\"?><WLANProfile xmlns=\"http://www.microsoft.com/networking/WLAN/profile/v1\"><name>$SSID</name><SSIDConfig><SSID><name>$SSID</name></SSID></SSIDConfig><connectionType>ESS</connectionType><connectionMode>manual</connectionMode><MSM><security>$SEC</security></MSM></WLANProfile>'
\$i = (Get-NetAdapter | ? InterfaceDescription -like '802.11ac*').Name
\$f = 'C:\\Windows\\Temp\\nxp.xml'; Set-Content -Path \$f -Value \$x; netsh wlan add profile filename=\$f | Out-Null; Remove-Item \$f
netsh wlan connect name=$SSID interface=\"\$i\"
for (\$n = 0; \$n -lt 30; \$n++) { Start-Sleep 1; \$a = Get-NetIPAddress -InterfaceAlias \$i -AddressFamily IPv4 -EA 0 | ? PrefixOrigin -eq Dhcp; if (\$a) { break } }
netsh wlan show interfaces | Select-String 'State|SSID|Channel|Cipher|Receive rate|Transmit rate'
\"dhcp after \$n s: \$(\$a.IPAddress)\"
\$p = Test-Connection $GW -Count 20 -EA 0; \"ping \$((\$p | measure).Count)/20 avg \$((\$p | measure ResponseTime -Average).Average) ms\"
try { \$r = Invoke-WebRequest -UseBasicParsing -TimeoutSec 5 http://$GW/; \"http \$(\$r.StatusCode) \$(\$r.RawContentLength)B\" } catch { \"http failed: \$_\" }
netsh wlan disconnect interface=\"\$i\" | Out-Null; netsh wlan delete profile name=$SSID | Out-Null
" 180
