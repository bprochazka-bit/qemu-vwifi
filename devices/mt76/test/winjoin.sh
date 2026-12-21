#!/bin/bash
# Join the winvm.sh guest to SSID $1 (WPA2 passphrase $2, or "open"), then DHCP/ping/HTTP to $3;
# remove the profile after.  $4 (optional): a static IPv4 for the adapter (/24) instead of DHCP,
# set before the join and reset to DHCP after.  KEEP=1 in the environment: stay connected (and keep
# the profile and address); run with KEEP unset, or winleave.sh, to clean up.
SSID=$1 PSK=$2 GW=$3 STATIC=$4
if [ "$PSK" = open ]; then SEC='<authEncryption><authentication>open</authentication><encryption>none</encryption><useOneX>false</useOneX></authEncryption>'
else SEC="<authEncryption><authentication>WPA2PSK</authentication><encryption>AES</encryption><useOneX>false</useOneX></authEncryption><sharedKey><keyType>passPhrase</keyType><protected>false</protected><keyMaterial>$PSK</keyMaterial></sharedKey>"; fi
python3 /tmp/mt7612u/win/winps.py "
\$x = '<?xml version=\"1.0\"?><WLANProfile xmlns=\"http://www.microsoft.com/networking/WLAN/profile/v1\"><name>$SSID</name><SSIDConfig><SSID><name>$SSID</name></SSID></SSIDConfig><connectionType>ESS</connectionType><connectionMode>manual</connectionMode><MSM><security>$SEC</security></MSM></WLANProfile>'
\$i = (Get-NetAdapter | ? InterfaceDescription -like '802.11ac*').Name
\$f = 'C:\\Windows\\Temp\\nxp.xml'; Set-Content -Path \$f -Value \$x; netsh wlan add profile filename=\$f | Out-Null; Remove-Item \$f
if ('$STATIC') { netsh interface ip set address name=\"\$i\" static $STATIC 255.255.255.0 | Out-Null }
netsh wlan connect name=$SSID interface=\"\$i\"
for (\$n = 0; \$n -lt 30; \$n++) { Start-Sleep 1; \$a = Get-NetIPAddress -InterfaceAlias \$i -AddressFamily IPv4 -EA 0 | ? { \$_.PrefixOrigin -eq \$(if ('$STATIC') { 'Manual' } else { 'Dhcp' }) -and \$_.AddressState -eq 'Preferred' }; if (\$a -and (netsh wlan show interfaces | Select-String ' connected')) { break } }
netsh wlan show interfaces | Select-String 'State|SSID|Channel|Cipher|Receive rate|Transmit rate'
\"address after \$n s: \$(\$a.IPAddress)\"
# ping.exe, not Test-Connection: the cmdlet gives up after one failure
\$p = ping -n 20 -w 1000 $GW; \"ping \$(((\$p | Select-String 'Received = (\\d+)').Matches.Groups[1].Value))/20, \$((\$p | Select-String 'Average' | Out-String).Trim())\"
try { \$r = Invoke-WebRequest -UseBasicParsing -TimeoutSec 5 http://$GW/; \"http \$(\$r.StatusCode) \$(\$r.RawContentLength)B\" } catch { \"http failed: \$_\" }
if (-not '$KEEP') {
netsh wlan disconnect interface=\"\$i\" | Out-Null; netsh wlan delete profile name=$SSID | Out-Null
if ('$STATIC') { netsh interface ip set address name=\"\$i\" dhcp | Out-Null }
}
" 180
