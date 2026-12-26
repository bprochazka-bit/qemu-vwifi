<# Windows client trials against the wpa-lab AP. See README.md.
   trials.ps1 -Setup | -Cleanup | -Set personal|enterprise [-N 5]
   Uses the vwifi adapter; other Wi-Fi cards in the machine are left alone. #>
param([switch]$Setup, [switch]$Cleanup, [ValidateSet('personal','enterprise')][string]$Set, [int]$N = 5)
$ProgressPreference = 'SilentlyContinue'
$here = Split-Path -Parent $MyInvocation.MyCommand.Path

$card = Get-NetAdapter | Where-Object InterfaceDescription -match 'vwifi' | Select-Object -First 1
if (-not $card) { 'no vwifi adapter found'; exit 1 }
$on = "interface=$($card.Name)"
# This adapter's part of `netsh wlan show interfaces`.
function Status {
    $mine = $false
    netsh wlan show interfaces | ForEach-Object {
        if ($_ -match '^\s+Name\s+: (.*?)\s*$') { $mine = $matches[1] -eq $card.Name }
        if ($mine) { $_ }
    }
}

if ($Setup) {
    Import-Certificate "$here\ca.cer" -CertStoreLocation Cert:\LocalMachine\Root | Out-Null
    Import-PfxCertificate "$here\client.p12" -CertStoreLocation Cert:\LocalMachine\My `
        -Password (ConvertTo-SecureString labtest -AsPlainText -Force) | Out-Null
    'lab CA and client certificate installed'; exit
}
if ($Cleanup) {
    certutil -delstore Root 'Vwifi Lab Test CA' | Out-Null
    certutil -delstore My 'labuser@lab.test' | Out-Null
    Get-ChildItem "$here\wpalab-*.xml" | ForEach-Object { netsh wlan delete profile name="$($_.BaseName)" $on | Out-Null }
    'lab certificates and profiles removed'; exit
}
if (-not $Set) { 'give -Setup, -Cleanup or -Set'; exit 1 }

Add-Type @"
using System; using System.Runtime.InteropServices;
public static class WpaLab {
  [DllImport("wlanapi.dll")] public static extern uint WlanOpenHandle(uint v, IntPtr r, out uint n, out IntPtr h);
  [DllImport("wlanapi.dll", CharSet=CharSet.Unicode)] public static extern uint WlanSetProfileEapXmlUserData(IntPtr h, ref Guid g, string p, uint f, string x, IntPtr r);
}
"@
function Field($lines, $name) {
    $l = $lines | Select-String "^\s+$name\s" | Select-Object -First 1
    if ($l) { ("$l" -split ':', 2)[1].Trim() } else { '' }
}
$guid = [Guid]$card.InterfaceGuid
$v = 0; $h = [IntPtr]::Zero; [void][WpaLab]::WlanOpenHandle(2, [IntPtr]::Zero, [ref]$v, [ref]$h)

function Set-Login($prof, $password) {
    $p = 'http://www.microsoft.com/provisioning/'
    $x = "<EapHostUserCredentials xmlns='${p}EapHostUserCredentials' xmlns:c='${p}EapCommon'><EapMethod><c:Type>25</c:Type><c:AuthorId>0</c:AuthorId></EapMethod>" +
         "<Credentials xmlns:b='${p}BaseEapUserPropertiesV1' xmlns:e='${p}MsPeapUserPropertiesV1' xmlns:m='${p}MsChapV2UserPropertiesV1'><b:Eap><b:Type>25</b:Type><e:EapType><e:RoutingIdentity>labuser</e:RoutingIdentity>" +
         "<b:Eap><b:Type>26</b:Type><m:EapType><m:Username>labuser</m:Username><m:Password>$password</m:Password><m:LogonDomain></m:LogonDomain></m:EapType></b:Eap></e:EapType></b:Eap></Credentials></EapHostUserCredentials>"
    # 1: for all users
    $r = [WpaLab]::WlanSetProfileEapXmlUserData($h, [ref]$guid, $prof, 1, $x, [IntPtr]::Zero)
    if ($r) { "  could not store the login for ${prof}: error $r" }
}

$fails = 0
function Trial($prof, $ssid, [bool]$expect = $true) {
    $count = if ($expect) { $N } else { 1 }
    $ok = 0; $shown = ''
    netsh wlan add profile filename="$here\$prof.xml" user=all $on | Out-Null
    if ($prof -like '*BadPassword') { Set-Login $prof 'wrong' }
    elseif ($prof -match 'PEAP|BadCA') { Set-Login $prof 'Lab-Password-1' }
    for ($k = 0; $k -lt $count; $k++) {
        netsh wlan disconnect $on | Out-Null; Start-Sleep 3
        netsh wlan connect name=$prof ssid=$ssid $on | Out-Null
        for ($t = 0; $t -lt 25; $t++) { Start-Sleep 1; $i = Status; if ((Field $i 'State') -eq 'connected') { break } }
        if ((Field $i 'State') -ne 'connected') { continue }
        $shown = "$(Field $i 'Authentication') $(Field $i 'Cipher')"
        # DHCP can take a few seconds on a network just joined, and until
        # it is done ping fails at once rather than timing out.
        for ($t = 0; $t -lt 10; $t++) { if (ping -n 1 -w 1000 192.168.7.1 | Select-String 'TTL=') { break }; Start-Sleep 1 }
        if (@(ping -n 4 192.168.7.1 | Select-String 'TTL=').Count -ge 3) { $ok++ }
    }
    $good = if ($expect) { $ok -eq $count } else { $ok -eq 0 }
    if (-not $good) { $script:fails++ }
    '{0}  {1,-26} {2}/{3}{4}  {5}' -f $(if ($good) { 'PASS' } else { 'FAIL' }), $prof, $ok, $count, $(if (-not $expect) { ' (must be refused)' }), $shown
}

if ($Set -eq 'personal') {
    Trial wpalab-WPA2 Lab-WPA2; Trial wpalab-Mixed-WPA2 Lab-Mixed; Trial wpalab-Mixed-WPA3 Lab-Mixed
    Trial wpalab-WPA3 Lab-WPA3; Trial wpalab-WPA3-H2E Lab-WPA3-H2E
} else {
    foreach ($s in 'WPA2', 'Mixed', 'WPA3') { Trial "wpalab-ENT-$s-PEAP" "Lab-ENT-$s"; Trial "wpalab-ENT-$s-TLS" "Lab-ENT-$s" }
    Trial wpalab-ENT-192-TLS Lab-ENT-192
    Trial wpalab-ENT-BadPassword Lab-ENT-WPA2 $false; Trial wpalab-ENT-BadCA Lab-ENT-WPA2 $false
}
netsh wlan disconnect $on | Out-Null
if ($fails) { "$fails failed"; exit 1 } else { 'all passed' }
