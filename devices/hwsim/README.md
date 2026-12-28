# vwifi-hwsim

Joins a guest's `mac80211_hwsim` radio to a vwifi medium. Built for Android
phones (Cuttlefish on crosvm), which carry that driver already: no guest
driver, no image change. It is a vhost-user backend for virtio device 29 and
takes the place of Cuttlefish's own `wmediumd`.

    vwifi-hwsim -n phone1 /run/x/hwsim.sock /run/vwifi/lab.sock
    launch_cvd --vhost_user_mac80211_hwsim=/run/x/hwsim.sock \
               --ap_kernel_image= --ap_rootfs_image= ...

Start it before the guest; it waits for the next guest when one leaves.
`SIGUSR1` prints counters. Run it unprivileged: it parses what the guest
writes. Nyxus runs it as `nyxus-android-link@NAME`.

What it does beyond passing frames on: draws retries against the hub's link
reports and tells the guest the true outcome; holds the guest back by the
airtime of what it sends; answers aggregates with a BlockAck; maps HT/VHT
transmit rates to medium rate codes.

Limits: the driver takes legacy receive rates only, so HT/VHT ones are shown
as the nearest legacy rate; frames over 2304 bytes are dropped (counted);
other stations' airtime is not seen, as the hub's air reports are per channel
and this peer listens to all; two radios in one guest do not hear each other.

Tests: `make test-hwsim` (plays the VMM and guest driver against the real hub,
with damaged messages and rings; set `HWSIM_BIN` to try an ASan build).
