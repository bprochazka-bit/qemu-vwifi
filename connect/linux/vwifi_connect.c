/*
 * vwifi-connect — join a machine to a remote vwifi medium over TCP and
 *                 expose a local emulated Wi-Fi card.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * One command does the whole job that, on the host, takes vwifi-ctl plus
 * vwifi-host-relay:
 *
 *   1. create a radio on the vwifi_host.ko module (an mac80211 wiphy with
 *      its own wlanX and /dev/<name> data chardev);
 *   2. open a TCP connection to a remote vwifi-medium (its -t port);
 *   3. register as a single radio with a hello carrying FLAG_NODE, so the
 *      hub channel-filters and physics-models us like any local node
 *      rather than treating the TCP peer as an inter-hub trunk;
 *   4. pump framed messages both ways between the chardev and the socket;
 *   5. tear the radio down again on exit.
 *
 * Once it is running, the machine has a real wireless interface on the
 * remote medium: scan, sniff (monitor mode), associate and run hostapd /
 * wpa_supplicant against it with the ordinary tools.
 *
 * The relay half is deliberately the same length-prefixed byte pump as
 * vwifi-host-relay; the difference is the transport (TCP, not a Unix
 * socket), the self-registration hello, and the radio lifecycle around it.
 *
 * Usage:
 *   sudo vwifi-connect --server HOST:PORT [options]
 *
 * Build:
 *   make vwifi-connect
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <poll.h>
#include <time.h>
#include <dirent.h>
#include <limits.h>
#include <stdbool.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <net/if.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <arpa/inet.h>   /* htonl/ntohl */

#include "vwifi.h"
#include "vwifi_host_ioctl.h"

#define CTL_DEV          "/dev/" VWIFI_CTL_NAME
#define SYS_NET          "/sys/class/net"
#define IFNAME_MAX       (IFNAMSIZ - 1)   /* kernel caps names at 15 chars */
#define NODE_ID_CAP      31               /* hub rejects id >= 32 bytes */
#define READ_BUF_SIZE    (4 + VWIFI_MAX_MSG)
#define RECONNECT_WAIT_MS 2000

/* ------------------------------------------------------------------ state */

static volatile sig_atomic_t g_running = 1;

/* Set once the radio exists, so the signal-driven teardown knows to run. */
static char  g_radio_dev[VWIFI_RADIO_NAME_MAX];   /* "" until created */
static bool  g_keep = false;                      /* --keep: don't destroy */

static void sig_handler(int sig)
{
    (void)sig;
    g_running = 0;
}

static void msleep(long ms)
{
    struct timespec ts = { ms / 1000, (ms % 1000) * 1000000L };
    nanosleep(&ts, NULL);
}

/* ------------------------------------------------------------- byte pump */

/* Read exactly `count` bytes. 0 on success, -1 on EOF/error. */
static int read_exact(int fd, void *buf, size_t count)
{
    size_t done = 0;
    while (done < count) {
        ssize_t n = read(fd, (char *)buf + done, count - done);
        if (n <= 0) {
            if (n < 0 && errno == EINTR)
                continue;
            return -1;
        }
        done += (size_t)n;
    }
    return 0;
}

/* Write exactly `count` bytes. 0 on success, -1 on error. */
static int write_exact(int fd, const void *buf, size_t count)
{
    size_t done = 0;
    while (done < count) {
        ssize_t n = write(fd, (const char *)buf + done, count - done);
        if (n <= 0) {
            if (n < 0 && errno == EINTR)
                continue;
            return -1;
        }
        done += (size_t)n;
    }
    return 0;
}

/* TX: the chardev read() returns one complete wire message (length prefix
 * included) per call; forward it verbatim to the hub. */
static int forward_chardev_to_hub(int chrdev_fd, int hub_fd)
{
    uint8_t buf[READ_BUF_SIZE];
    ssize_t n = read(chrdev_fd, buf, sizeof(buf));
    if (n <= 0) {
        if (n < 0 && (errno == EAGAIN || errno == EINTR))
            return 0;
        return -1;
    }
    if (n < (ssize_t)(4 + VWIFI_HDR_SIZE_MIN)) {
        fprintf(stderr, "vwifi-connect: chardev->hub short read (%zd)\n", n);
        return 0;
    }
    return write_exact(hub_fd, buf, (size_t)n);
}

/* RX: the hub is a stream, so reframe by the length prefix, then write the
 * complete message (prefix included) to the chardev. */
static int forward_hub_to_chardev(int hub_fd, int chrdev_fd)
{
    uint8_t buf[READ_BUF_SIZE];
    uint32_t len_be, payload_len;

    if (read_exact(hub_fd, &len_be, 4) < 0)
        return -1;
    payload_len = ntohl(len_be);
    if (payload_len < VWIFI_HDR_SIZE_MIN ||
        payload_len > VWIFI_HDR_SIZE + VWIFI_MAX_FRAME) {
        fprintf(stderr, "vwifi-connect: hub->chardev bad length %u\n",
                payload_len);
        return -1;
    }
    if (read_exact(hub_fd, buf + 4, payload_len) < 0)
        return -1;
    memcpy(buf, &len_be, 4);
    return write_exact(chrdev_fd, buf, 4 + payload_len);
}

/* ------------------------------------------------------- hub connection */

/* Resolve HOST:PORT and open a TCP connection. -1 on failure. */
static int connect_hub_tcp(const char *host, const char *port)
{
    struct addrinfo hints, *res, *rp;
    int fd = -1;

    memset(&hints, 0, sizeof(hints));
    hints.ai_family = AF_UNSPEC;
    hints.ai_socktype = SOCK_STREAM;

    int rc = getaddrinfo(host, port, &hints, &res);
    if (rc != 0) {
        fprintf(stderr, "vwifi-connect: resolve %s:%s: %s\n",
                host, port, gai_strerror(rc));
        return -1;
    }
    for (rp = res; rp; rp = rp->ai_next) {
        fd = socket(rp->ai_family, rp->ai_socktype, rp->ai_protocol);
        if (fd < 0)
            continue;
        if (connect(fd, rp->ai_addr, rp->ai_addrlen) == 0)
            break;
        close(fd);
        fd = -1;
    }
    freeaddrinfo(res);

    if (fd < 0) {
        fprintf(stderr, "vwifi-connect: connect %s:%s: %s\n",
                host, port, strerror(errno));
        return -1;
    }
    int one = 1;
    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    return fd;
}

/*
 * Send the hello/registration message, declaring us a single radio.
 * Wire format (abi/vwifi.h): [uint32 len (net)][uint32 MAGIC (host)]
 *                            [node_id\0][uint8 flags]
 */
static int send_hello(int fd, const char *node_id)
{
    uint8_t buf[4 + 4 + NODE_ID_CAP + 1 + 1];
    size_t idlen = strlen(node_id);
    if (idlen > NODE_ID_CAP)
        idlen = NODE_ID_CAP;

    uint32_t magic = VWIFI_HELLO_MAGIC;                 /* host byte order */
    uint32_t paylen = 4 + (uint32_t)idlen + 1 + 1;      /* magic+id+NUL+flags */
    uint32_t len_be = htonl(paylen);

    size_t off = 0;
    memcpy(buf + off, &len_be, 4); off += 4;
    memcpy(buf + off, &magic, 4);  off += 4;
    memcpy(buf + off, node_id, idlen); off += idlen;
    buf[off++] = '\0';
    buf[off++] = VWIFI_HELLO_FLAG_NODE;

    return write_exact(fd, buf, off);
}

/* ------------------------------------------------------ radio lifecycle */

static int parse_mac(const char *s, uint8_t mac[6])
{
    unsigned int m[6];
    if (sscanf(s, "%02x:%02x:%02x:%02x:%02x:%02x",
               &m[0], &m[1], &m[2], &m[3], &m[4], &m[5]) != 6)
        return -1;
    for (int i = 0; i < 6; i++)
        mac[i] = (uint8_t)m[i];
    return 0;
}

/* /sys/class/net/<if>/phy80211/name -> out. 0 on success. */
static int netdev_phy(const char *iface, char *out, size_t outlen)
{
    char path[PATH_MAX];
    snprintf(path, sizeof(path), SYS_NET "/%s/phy80211/name", iface);
    FILE *f = fopen(path, "r");
    if (!f)
        return -1;
    if (!fgets(out, outlen, f)) {
        fclose(f);
        return -1;
    }
    fclose(f);
    out[strcspn(out, "\n")] = '\0';
    return 0;
}

/* Find the netdev backing `phy`. 0 on success. */
static int find_iface_for_phy(const char *phy, char *iface, size_t iflen)
{
    DIR *d = opendir(SYS_NET);
    if (!d)
        return -1;
    struct dirent *e;
    int found = -1;
    while ((e = readdir(d))) {
        char thisphy[64];
        if (e->d_name[0] == '.')
            continue;
        if (strlen(e->d_name) > IFNAME_MAX)
            continue;
        if (netdev_phy(e->d_name, thisphy, sizeof(thisphy)) != 0)
            continue;
        if (!strcmp(thisphy, phy)) {
            snprintf(iface, iflen, "%s", e->d_name);
            found = 0;
            break;
        }
    }
    closedir(d);
    return found;
}

/* Rename `cur` -> `newname` (link must be down) and bring it up. */
static int rename_iface(const char *cur, const char *newname)
{
    struct ifreq ifr;
    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    int ret = -1;
    if (fd < 0) {
        perror("vwifi-connect: socket");
        return -1;
    }

    memset(&ifr, 0, sizeof(ifr));
    snprintf(ifr.ifr_name, IFNAMSIZ, "%s", cur);
    if (ioctl(fd, SIOCGIFFLAGS, &ifr) < 0) {
        perror("vwifi-connect: SIOCGIFFLAGS");
        goto out;
    }
    if (ifr.ifr_flags & IFF_UP) {
        ifr.ifr_flags &= ~IFF_UP;
        if (ioctl(fd, SIOCSIFFLAGS, &ifr) < 0) {
            perror("vwifi-connect: SIOCSIFFLAGS(down)");
            goto out;
        }
    }

    memset(&ifr, 0, sizeof(ifr));
    snprintf(ifr.ifr_name, IFNAMSIZ, "%s", cur);
    snprintf(ifr.ifr_newname, IFNAMSIZ, "%s", newname);
    if (ioctl(fd, SIOCSIFNAME, &ifr) < 0) {
        fprintf(stderr, "vwifi-connect: rename %s -> %s: %s\n",
                cur, newname, strerror(errno));
        goto out;
    }

    memset(&ifr, 0, sizeof(ifr));
    snprintf(ifr.ifr_name, IFNAMSIZ, "%s", newname);
    if (ioctl(fd, SIOCGIFFLAGS, &ifr) == 0) {
        ifr.ifr_flags |= IFF_UP;
        if (ioctl(fd, SIOCSIFFLAGS, &ifr) < 0)
            perror("vwifi-connect: SIOCSIFFLAGS(up)");
    }
    ret = 0;
out:
    close(fd);
    return ret;
}

/* Bring an interface down (best-effort, used on teardown). */
static void iface_down(const char *name)
{
    struct ifreq ifr;
    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0)
        return;
    memset(&ifr, 0, sizeof(ifr));
    snprintf(ifr.ifr_name, IFNAMSIZ, "%s", name);
    if (ioctl(fd, SIOCGIFFLAGS, &ifr) == 0 && (ifr.ifr_flags & IFF_UP)) {
        ifr.ifr_flags &= ~IFF_UP;
        ioctl(fd, SIOCSIFFLAGS, &ifr);
    }
    close(fd);
}

/* Run a command (argv NULL-terminated), returning its exit status or -1.
 * Used for the optional monitor-mode convenience so we don't link nl80211. */
static int run(char *const argv[])
{
    pid_t pid = fork();
    if (pid < 0)
        return -1;
    if (pid == 0) {
        execvp(argv[0], argv);
        _exit(127);
    }
    int status;
    if (waitpid(pid, &status, 0) < 0)
        return -1;
    return WIFEXITED(status) ? WEXITSTATUS(status) : -1;
}

/* Put `iface` into monitor mode via `iw` and bring it up. Best-effort. */
static void set_monitor(const char *iface)
{
    char *down[] = { "ip", "link", "set", (char *)iface, "down", NULL };
    char *mon[]  = { "iw", "dev", (char *)iface, "set", "type", "monitor", NULL };
    char *up[]   = { "ip", "link", "set", (char *)iface, "up", NULL };
    run(down);
    if (run(mon) != 0) {
        fprintf(stderr, "vwifi-connect: warning: could not set %s to monitor "
                "mode (is 'iw' installed?)\n", iface);
        char *up2[] = { "ip", "link", "set", (char *)iface, "up", NULL };
        run(up2);
        return;
    }
    run(up);
    fprintf(stderr, "vwifi-connect: %s is in monitor mode\n", iface);
}

/*
 * Create the radio via /dev/vwifi-ctl. Fills phy_out. Returns 0, or 1 on a
 * fatal error (prints its own message). On success g_radio_dev holds the
 * chardev basename, so teardown can destroy it.
 */
static int create_radio(const char *dev, const char *mac,
                        char *phy_out, size_t phy_len)
{
    struct vwifi_ioc_create req;
    memset(&req, 0, sizeof(req));
    snprintf(req.name, sizeof(req.name), "%s", dev);
    if (mac && parse_mac(mac, req.mac) != 0) {
        fprintf(stderr, "vwifi-connect: invalid MAC '%s'\n", mac);
        return 1;
    }

    int fd = open(CTL_DEV, O_RDWR);
    if (fd < 0) {
        fprintf(stderr, "vwifi-connect: open(%s): %s\n", CTL_DEV,
                strerror(errno));
        fprintf(stderr, "vwifi-connect: is the vwifi_host module loaded? "
                "(try --load, or: sudo modprobe vwifi_host)\n");
        return 1;
    }
    int rc = ioctl(fd, VWIFI_IOC_CREATE_RADIO, &req);
    close(fd);
    if (rc < 0) {
        fprintf(stderr, "vwifi-connect: create radio '%s': %s\n",
                dev, strerror(errno));
        return 1;
    }

    snprintf(g_radio_dev, sizeof(g_radio_dev), "%s", req.name);
    snprintf(phy_out, phy_len, "%s", req.phy);
    fprintf(stderr, "vwifi-connect: radio '%s' id=%u phy=%s "
            "mac=%02x:%02x:%02x:%02x:%02x:%02x dev=/dev/%s\n",
            req.name, req.radio_id, req.phy,
            req.mac_out[0], req.mac_out[1], req.mac_out[2],
            req.mac_out[3], req.mac_out[4], req.mac_out[5], req.name);
    return 0;
}

/* Destroy the radio created earlier (if any, and unless --keep). */
static void destroy_radio(void)
{
    if (g_radio_dev[0] == '\0' || g_keep)
        return;

    struct vwifi_ioc_destroy req;
    memset(&req, 0, sizeof(req));
    snprintf(req.name, sizeof(req.name), "%s", g_radio_dev);

    int fd = open(CTL_DEV, O_RDWR);
    if (fd < 0) {
        fprintf(stderr, "vwifi-connect: open(%s) for destroy: %s\n",
                CTL_DEV, strerror(errno));
        return;
    }
    if (ioctl(fd, VWIFI_IOC_DESTROY_RADIO, &req) < 0)
        fprintf(stderr, "vwifi-connect: destroy radio '%s': %s\n",
                g_radio_dev, strerror(errno));
    else
        fprintf(stderr, "vwifi-connect: radio '%s' destroyed\n", g_radio_dev);
    close(fd);
    g_radio_dev[0] = '\0';
}

/* -------------------------------------------------------------- pumping */

/*
 * Pump frames between the chardev and one hub connection until either side
 * breaks or we are asked to stop. Returns 0 if we are shutting down, 1 if
 * the hub connection dropped (caller may reconnect).
 */
static int pump(int chrdev_fd, int hub_fd)
{
    struct pollfd pfds[2];
    while (g_running) {
        pfds[0].fd = chrdev_fd; pfds[0].events = POLLIN; pfds[0].revents = 0;
        pfds[1].fd = hub_fd;    pfds[1].events = POLLIN; pfds[1].revents = 0;

        int nready = poll(pfds, 2, 1000);
        if (nready < 0) {
            if (errno == EINTR)
                continue;
            perror("vwifi-connect: poll");
            return 1;
        }
        if (nready == 0)
            continue;

        if (pfds[0].revents & POLLIN) {
            if (forward_chardev_to_hub(chrdev_fd, hub_fd) < 0) {
                fprintf(stderr, "vwifi-connect: chardev->hub broken\n");
                return 1;
            }
        }
        if (pfds[1].revents & POLLIN) {
            if (forward_hub_to_chardev(hub_fd, chrdev_fd) < 0) {
                fprintf(stderr, "vwifi-connect: hub->chardev broken\n");
                return 1;
            }
        }
        if ((pfds[0].revents | pfds[1].revents) & (POLLERR | POLLHUP)) {
            fprintf(stderr, "vwifi-connect: connection lost\n");
            return 1;
        }
    }
    return 0;
}

/* ----------------------------------------------------------------- main */

static void usage(const char *prog)
{
    fprintf(stderr,
        "Usage: %s --server HOST:PORT [options]\n"
        "\n"
        "Join this machine to a remote vwifi medium over TCP and expose a\n"
        "local emulated Wi-Fi interface (scan, sniff, associate with the\n"
        "ordinary tools once it is up).\n"
        "\n"
        "  --server HOST:PORT  remote vwifi-medium TCP endpoint (its -t port). Required.\n"
        "  --ifname NAME       netdev name to use, brought up (default: vwm0)\n"
        "  --dev NAME          data-chardev basename /dev/NAME (default: vc-<ifname>)\n"
        "  --mac AA:BB:..      radio MAC (default: derived from the name)\n"
        "  --node-id ID        identity on the medium (default: <ifname>@<hostname>)\n"
        "  --monitor           put the interface in monitor mode after bring-up\n"
        "  --load              modprobe vwifi_host first if /dev/vwifi-ctl is absent\n"
        "  --keep              leave the radio in place on exit (do not destroy)\n"
        "  --once              exit on first disconnect instead of reconnecting\n"
        "  -h, --help          this help\n"
        "\n"
        "Example:\n"
        "  sudo %s --server 192.168.1.50:5000 --ifname vwm0 --monitor\n",
        prog, prog);
}

int main(int argc, char *argv[])
{
    const char *server = NULL, *ifname = "vwm0", *dev = NULL;
    const char *mac = NULL, *node_id = NULL;
    bool monitor = false, load = false, once = false;

    for (int i = 1; i < argc; i++) {
        const char *a = argv[i];
        if (!strcmp(a, "--server") && i + 1 < argc)      server  = argv[++i];
        else if (!strcmp(a, "--ifname") && i + 1 < argc) ifname  = argv[++i];
        else if (!strcmp(a, "--dev") && i + 1 < argc)    dev     = argv[++i];
        else if (!strcmp(a, "--mac") && i + 1 < argc)    mac     = argv[++i];
        else if (!strcmp(a, "--node-id") && i + 1 < argc) node_id = argv[++i];
        else if (!strcmp(a, "--monitor"))                monitor = true;
        else if (!strcmp(a, "--load"))                   load    = true;
        else if (!strcmp(a, "--keep"))                   g_keep  = true;
        else if (!strcmp(a, "--once"))                   once    = true;
        else if (!strcmp(a, "-h") || !strcmp(a, "--help")) { usage(argv[0]); return 0; }
        else { fprintf(stderr, "vwifi-connect: unknown arg '%s'\n", a);
               usage(argv[0]); return 2; }
    }

    if (!server) {
        fprintf(stderr, "vwifi-connect: --server HOST:PORT is required\n");
        usage(argv[0]);
        return 2;
    }

    /* Split HOST:PORT on the last ':' so IPv6 literals in [..]:port work. */
    char host[256], port[16];
    {
        const char *colon = strrchr(server, ':');
        if (!colon || colon == server) {
            fprintf(stderr, "vwifi-connect: --server must be HOST:PORT\n");
            return 2;
        }
        size_t hlen = (size_t)(colon - server);
        const char *hstart = server;
        if (server[0] == '[' && colon > server && colon[-1] == ']') {
            hstart = server + 1;           /* strip [ ] around an IPv6 literal */
            hlen -= 2;
        }
        if (hlen >= sizeof(host)) {
            fprintf(stderr, "vwifi-connect: host too long\n");
            return 2;
        }
        memcpy(host, hstart, hlen);
        host[hlen] = '\0';
        snprintf(port, sizeof(port), "%s", colon + 1);
    }

    /* Default chardev basename: vc-<ifname>, within the module's cap. */
    char devbuf[VWIFI_RADIO_NAME_MAX];
    if (!dev) {
        snprintf(devbuf, sizeof(devbuf), "vc-%.*s",
                 (int)(sizeof(devbuf) - 4), ifname);
        dev = devbuf;
    }

    /* Default node id: <ifname>@<hostname>, capped to the hub's limit. */
    char nidbuf[NODE_ID_CAP + 1];
    if (!node_id) {
        char hn[64] = "host";
        gethostname(hn, sizeof(hn));
        hn[sizeof(hn) - 1] = '\0';
        snprintf(nidbuf, sizeof(nidbuf), "%s@%s", ifname, hn);
        node_id = nidbuf;
    }

    signal(SIGINT,  sig_handler);
    signal(SIGTERM, sig_handler);
    signal(SIGPIPE, SIG_IGN);

    /* Optionally load the module before we need its control node. */
    if (load && access(CTL_DEV, F_OK) != 0) {
        char *mod[] = { "modprobe", "vwifi_host", NULL };
        if (run(mod) != 0)
            fprintf(stderr, "vwifi-connect: warning: modprobe vwifi_host failed\n");
    }

    /* 1. Create the radio. */
    char phy[VWIFI_PHYNAME_MAX];
    if (create_radio(dev, mac, phy, sizeof(phy)) != 0)
        return 1;

    /* 2. Name the interface and bring it up (retry: sysfs can lag the ioctl). */
    char iface[IFNAMSIZ] = "";
    for (int i = 0; i < 40; i++) {
        if (find_iface_for_phy(phy, iface, sizeof(iface)) == 0)
            break;
        msleep(50);
    }
    if (iface[0] == '\0') {
        fprintf(stderr, "vwifi-connect: no netdev appeared for %s\n", phy);
        destroy_radio();
        return 1;
    }
    char want[IFNAMSIZ];
    snprintf(want, sizeof(want), "%.*s", IFNAME_MAX, ifname);
    if (strcmp(iface, want) != 0) {
        if (rename_iface(iface, want) == 0)
            snprintf(iface, sizeof(iface), "%s", want);
    } else {
        /* already named; just ensure it is up */
        char *up[] = { "ip", "link", "set", iface, "up", NULL };
        run(up);
    }
    if (monitor)
        set_monitor(iface);
    fprintf(stderr, "vwifi-connect: interface %s ready\n", iface);

    /* 3. Open the data chardev. */
    char chrdev_path[64];
    snprintf(chrdev_path, sizeof(chrdev_path), "/dev/%s", dev);
    int chrdev_fd = open(chrdev_path, O_RDWR);
    if (chrdev_fd < 0) {
        fprintf(stderr, "vwifi-connect: open(%s): %s\n",
                chrdev_path, strerror(errno));
        destroy_radio();
        return 1;
    }

    /* 4. Connect, register, pump -- reconnecting unless --once. */
    int ret = 0;
    while (g_running) {
        int hub_fd = connect_hub_tcp(host, port);
        if (hub_fd < 0) {
            if (once) { ret = 1; break; }
            fprintf(stderr, "vwifi-connect: retrying in %ds\n",
                    RECONNECT_WAIT_MS / 1000);
            for (int w = 0; w < RECONNECT_WAIT_MS / 100 && g_running; w++)
                msleep(100);
            continue;
        }
        if (send_hello(hub_fd, node_id) < 0) {
            fprintf(stderr, "vwifi-connect: hello failed\n");
            close(hub_fd);
            if (once) { ret = 1; break; }
            continue;
        }
        fprintf(stderr, "vwifi-connect: on medium %s:%s as '%s' "
                "(single radio) -- bridging %s\n",
                host, port, node_id, chrdev_path);

        int dropped = pump(chrdev_fd, hub_fd);
        close(hub_fd);
        if (!dropped)
            break;                 /* g_running went false: clean shutdown */
        if (once)
            break;
        fprintf(stderr, "vwifi-connect: reconnecting to %s:%s\n", host, port);
    }

    /* 5. Teardown. */
    fprintf(stderr, "vwifi-connect: shutting down\n");
    close(chrdev_fd);
    iface_down(iface);
    destroy_radio();
    return ret;
}
