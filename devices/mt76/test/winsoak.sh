#!/bin/bash
# Connect the winvm.sh guest to NX-MT76Open, ping 10.77.0.1 in the background for $1 s,
# sample link state + device counters every 10 s, then show losses and WLAN events.
SECS=${1:-120}
W="python3 /tmp/mt7612u/win/winps.py"
$W "
\$x = '<?xml version=\"1.0\"?><WLANProfile xmlns=\"http://www.microsoft.com/networking/WLAN/profile/v1\"><name>NX-MT76Open</name><SSIDConfig><SSID><name>NX-MT76Open</name></SSID></SSIDConfig><connectionType>ESS</connectionType><connectionMode>manual</connectionMode><MSM><security><authEncryption><authentication>open</authentication><encryption>none</encryption><useOneX>false</useOneX></authEncryption></security></MSM></WLANProfile>'
\$i = (Get-NetAdapter | ? InterfaceDescription -like '802.11ac*').Name
Set-Content C:\\Windows\\Temp\\nxp.xml \$x; netsh wlan add profile filename=C:\\Windows\\Temp\\nxp.xml | Out-Null; Remove-Item C:\\Windows\\Temp\\nxp.xml
netsh wlan connect name=NX-MT76Open interface=\"\$i\" | Out-Null; Start-Sleep 6
Start-Process -WindowStyle Hidden cmd -ArgumentList '/c ping -n $SECS -w 900 10.77.0.1 > C:\\Windows\\Temp\\ping.txt'
'started'" 60
T0=$(date +%s)
for t in $(seq 10 10 $((SECS + 10))); do
  sleep 10
  st=$($W "(netsh wlan show interfaces | Select-String '^\s+State').ToString().Trim()" 30 | tr -d '\r\n')
  c=$(python3 /tmp/mt7612u/stats.py /tmp/mt7612u/win/qmp.sock | awk '/tx-frames|rx-frames|mcu-cmds|rx-dropped/{printf "%s=%s ", $1, $2}')
  echo "$((`date +%s` - T0))s $st $c"
done
$W "\$o = Get-Content C:\\Windows\\Temp\\ping.txt; \"replies: \$((\$o | Select-String 'Reply from' | measure).Count)  timeouts: \$((\$o | Select-String 'timed out' | measure).Count)\"
\$first = (\$o | Select-String 'timed out' | select -first 1).LineNumber; \"first timeout at line \$first\"
Get-WinEvent -LogName Microsoft-Windows-WLAN-AutoConfig/Operational -MaxEvents 12 | ? TimeCreated -gt (Get-Date).AddSeconds(-$((SECS + 60))) | sort TimeCreated | % { '{0:HH:mm:ss} {1} {2}' -f \$_.TimeCreated, \$_.Id, ((\$_.Message -split \"\`n\" | ? { \$_ -match 'Reason|Network|Connection mode' }) -join ' | ') }
netsh wlan disconnect interface=\"\$((Get-NetAdapter | ? InterfaceDescription -like '802.11ac*').Name)\" | Out-Null; netsh wlan delete profile name=NX-MT76Open | Out-Null" 120
