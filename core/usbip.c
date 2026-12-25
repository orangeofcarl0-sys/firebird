/* Native USB/IP 1.1 server.
 *
 * Single-threaded: all socket and usbhost work happens in usbip_poll(),
 * which is called from the emulator's 100 Hz throttle event.  This keeps
 * every usbhost call on the CPU thread and avoids locking.
 */
#define _POSIX_C_SOURCE 200809L
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>

#include "emu.h"
#include "fidelity.h"
#include "usb.h"
#include "usbhost.h"
#include "usbip.h"

#define OP_REQ_DEVLIST 0x8005
#define OP_REP_DEVLIST 0x0005
#define OP_REQ_IMPORT  0x8003
#define OP_REP_IMPORT  0x0003
#define USBIP_VERSION  0x0111
#define CMD_SUBMIT 1
#define CMD_UNLINK 2
#define RET_SUBMIT 3
#define RET_UNLINK 4

#define MAX_URBS 64
#define RX_SIZE (128 * 1024)
#define TX_SIZE (256 * 1024)

struct urb {
    int used;
    int kind; /* 1=bulk in, 2=control in */
    uint32_t seq, devid, dir, ep;
    uint32_t len;
    uint8_t setup[8];
    uint8_t *out;
    uint64_t deadline;
};

static int listen_fd = -1;
static int client_fd = -1;
static uint8_t rx[RX_SIZE];
static size_t rxlen;
static uint8_t tx[TX_SIZE];
static size_t txlen;
static int imported;
static int device_attached; /* we drove usb_host_attach + enumeration */
static struct urb urbs[MAX_URBS];
static uint8_t dev_desc[64], cfg_desc[512];
static uint32_t dev_len, cfg_len;
/* Last successfully enumerated device descriptor, kept across unplug so
 * DEVLIST/IMPORT can still report the real IDs before re-enumeration. */
static uint8_t known_dev[18];
static uint32_t known_dev_len;
static uint64_t next_enum_ms;

/* Extra connections while a device is imported: USB/IP tools may ask for
 * DEVLIST at any time.  Without this they would sit in the listen backlog
 * until the owner disconnects.  Only DEVLIST is served here; a second
 * IMPORT is rejected as busy. */
#define MAX_AUX 2
struct aux_conn {
    int fd;
    uint8_t buf[8];
    size_t len;
    uint64_t deadline;
};
static struct aux_conn aux[MAX_AUX];

static uint32_t be32(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8) | p[3];
}

static uint16_t be16(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
}

static void put32(uint8_t *p, uint32_t v)
{
    p[0] = v >> 24; p[1] = v >> 16; p[2] = v >> 8; p[3] = v;
}

static uint64_t now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

static void set_nonblock(int fd)
{
    fcntl(fd, F_SETFL, fcntl(fd, F_GETFL) | O_NONBLOCK);
}

static void flush_tx(void)
{
    size_t off = 0;
    while (client_fd >= 0 && off < txlen) {
        ssize_t n = send(client_fd, tx + off, txlen - off, MSG_NOSIGNAL);
        if (n > 0) {
            off += (size_t)n;
        } else if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            break;
        } else {
            close(client_fd);
            client_fd = -1;
            break;
        }
    }
    if (off) {
        memmove(tx, tx + off, txlen - off);
        txlen -= off;
    }
}

static void queue_bytes(const void *data, size_t len)
{
    if (txlen + len > sizeof(tx))
        flush_tx();
    if (txlen + len > sizeof(tx))
        return;
    memcpy(tx + txlen, data, len);
    txlen += len;
}

static void queue_ret(uint32_t command, uint32_t seq, uint32_t devid,
                      uint32_t dir, uint32_t ep, int32_t status,
                      const uint8_t *data, uint32_t len)
{
    fidelity_trace("usbip_ret",
                   "cmd=%u seq=%u dir=%u ep=%u status=%d len=%u",
                   command, seq, dir, ep, status, len);
    uint8_t h[48];
    memset(h, 0, sizeof(h));
    put32(h + 0, command);
    put32(h + 4, seq);
    put32(h + 8, devid);
    put32(h + 12, dir);
    put32(h + 16, ep);
    put32(h + 20, (uint32_t)status);
    put32(h + 24, len);
    queue_bytes(h, sizeof(h));
    if (len)
        queue_bytes(data, len);
}

static void usb_device(uint8_t *out)
{
    memset(out, 0, 312);
    const char *path = "/sys/devices/platform/vhci_hcd.0/usb1/1-1";
    const char *busid = "1-1";
    memcpy(out, path, strlen(path));
    memcpy(out + 256, busid, strlen(busid));
    put32(out + 288, 1);   /* busnum */
    put32(out + 292, 2);   /* devnum */
    put32(out + 296, 2);   /* full speed: 64-byte bulk is valid */
    {
        const uint8_t *dd = dev_len >= 14 ? dev_desc
                          : known_dev_len >= 14 ? known_dev : NULL;
        if (dd) {
            /* USB/IP 1.1 carries these as big-endian u16. */
            out[300] = dd[9]; out[301] = dd[8];   /* idVendor */
            out[302] = dd[11]; out[303] = dd[10]; /* idProduct */
            out[304] = dd[13]; out[305] = dd[12]; /* bcdDevice */
            out[306] = dd[4]; out[307] = dd[5];
            out[308] = dd[6];
        }
    }
    out[309] = 1; /* bConfigurationValue */
    out[310] = 1; /* bNumConfigurations */
    out[311] = 1; /* bNumInterfaces */
}

static uint32_t interface_desc(uint8_t *out)
{
    uint32_t i = 0, n = 0;
    while (i + 2 <= cfg_len) {
        uint32_t blen = cfg_desc[i];
        if (blen < 2 || i + blen > cfg_len)
            break;
        if (cfg_desc[i + 1] == 4 && blen >= 9) {
            out[n++] = cfg_desc[i + 5];
            out[n++] = cfg_desc[i + 6];
            out[n++] = cfg_desc[i + 7];
            out[n++] = 0;
            i += blen;
            while (i + 2 <= cfg_len && cfg_desc[i + 1] == 5)
                i += cfg_desc[i];
            continue;
        }
        i += blen;
    }
    return n;
}

static size_t build_devlist(uint8_t *out)
{
    size_t n;
    out[0] = USBIP_VERSION >> 8; out[1] = USBIP_VERSION;
    out[2] = OP_REP_DEVLIST >> 8; out[3] = OP_REP_DEVLIST;
    put32(out + 4, 0);      /* status */
    put32(out + 8, 1);      /* ndev */
    n = 12;
    usb_device(out + n);
    n += 312;
    {
        /* usb_device() reports one interface; the protocol requires one
         * usbip_usb_interface record per interface even before the config
         * descriptor is known. */
        uint32_t nif = interface_desc(out + n);
        if (nif < 4) {
            memset(out + n, 0, 4);
            nif = 4;
        }
        n += nif;
    }
    return n;
}

static size_t build_import(uint8_t *out, uint32_t status)
{
    out[0] = USBIP_VERSION >> 8; out[1] = USBIP_VERSION;
    out[2] = OP_REP_IMPORT >> 8; out[3] = OP_REP_IMPORT;
    put32(out + 4, status);
    if (status)
        return 8;
    usb_device(out + 8);
    return 8 + 312;
}

static void reply_devlist(void)
{
    uint8_t buf[512];
    size_t n = build_devlist(buf);
    queue_bytes(buf, n);
}

static void reply_import(void)
{
    uint8_t buf[320];
    size_t n = build_import(buf, 0);
    queue_bytes(buf, n);
}

static uint8_t *string_desc(uint8_t index, uint32_t *len)
{
    static uint8_t buf[128];
    const char *s = "";
    if (index == 0) s = "en-US";
    else if (index == 1) s = "TI-Nspire";
    else if (index == 2) s = "Texas Instruments";
    else if (index == 3) s = "0000000000";
    uint32_t n = 2;
    for (const char *p = s; *p && n + 2 < sizeof(buf); p++) {
        buf[n++] = (uint8_t)*p;
        buf[n++] = 0;
    }
    buf[0] = n;
    buf[1] = 3;
    *len = n;
    return buf;
}

static struct urb *alloc_urb(void)
{
    for (int i = 0; i < MAX_URBS; i++) {
        if (!urbs[i].used) {
            memset(&urbs[i], 0, sizeof(urbs[i]));
            urbs[i].used = 1;
            return &urbs[i];
        }
    }
    return NULL;
}

static void free_urb(struct urb *u)
{
    if (u->out)
        free(u->out);
    u->used = 0;
    u->out = NULL;
}

static void handle_control(struct urb *u)
{
    uint8_t bm = u->setup[0], req = u->setup[1];
    uint16_t value = u->setup[2] | (u->setup[3] << 8);
    uint16_t length = u->setup[6] | (u->setup[7] << 8);
    uint8_t out[4096];
    uint32_t n = 0;
    int standard = (bm & 0x60) == 0;

    if (standard) {
        if (req == 6) {
            uint8_t type = value >> 8;
            if (type == 1) {
                n = dev_len; memcpy(out, dev_desc, n);
            } else if (type == 2) {
                n = cfg_len; memcpy(out, cfg_desc, n);
            } else if (type == 3) {
                uint8_t *s = string_desc(value & 0xFF, &n);
                memcpy(out, s, n);
            } else {
                queue_ret(RET_SUBMIT, u->seq, u->devid, u->dir, u->ep,
                          -32, NULL, 0);
                free_urb(u);
                return;
            }
            if (n > length) n = length;
            queue_ret(RET_SUBMIT, u->seq, u->devid, u->dir, u->ep, 0, out, n);
        } else if (req == 0) {
            out[0] = out[1] = 0;
            queue_ret(RET_SUBMIT, u->seq, u->devid, u->dir, u->ep, 0, out, 2);
        } else if (req == 8) {
            out[0] = 1;
            queue_ret(RET_SUBMIT, u->seq, u->devid, u->dir, u->ep, 0, out, 1);
        } else if (req == 10) {
            out[0] = 0;
            queue_ret(RET_SUBMIT, u->seq, u->devid, u->dir, u->ep, 0, out, 1);
        } else {
            queue_ret(RET_SUBMIT, u->seq, u->devid, u->dir, u->ep, 0, NULL, 0);
        }
        free_urb(u);
        return;
    }

    /* Vendor/class request: forward to the emulated OS. */
    usbhost_control_setup(u->setup);
    if (u->dir == 0 && u->len && u->out) {
        usbhost_ep0_send_out(u->out, u->len);
        queue_ret(RET_SUBMIT, u->seq, u->devid, u->dir, u->ep, 0, NULL, 0);
        free_urb(u);
        return;
    }
    if (u->dir == 1 && length) {
        u->kind = 2;
        u->deadline = now_ms() + 1000;
        return;
    }
    queue_ret(RET_SUBMIT, u->seq, u->devid, u->dir, u->ep, 0, NULL, 0);
    free_urb(u);
}

static void submit_urb(uint32_t seq, uint32_t devid, uint32_t dir,
                       uint32_t ep, uint32_t flags, uint32_t buflen,
                       const uint8_t *setup, const uint8_t *data)
{
    (void)flags;
    struct urb *u = alloc_urb();
    if (!u) {
        queue_ret(RET_SUBMIT, seq, devid, dir, ep, -12, NULL, 0);
        return;
    }
    u->seq = seq; u->devid = devid; u->dir = dir; u->ep = ep; u->len = buflen;
    memcpy(u->setup, setup, 8);
    fidelity_trace("usbip_submit",
                   "seq=%u dir=%u ep=%u len=%u setup=%02x%02x%02x%02x%02x%02x%02x%02x",
                   seq, dir, ep, buflen,
                   setup[0], setup[1], setup[2], setup[3],
                   setup[4], setup[5], setup[6], setup[7]);

    if (ep == 0) {
        handle_control(u);
        return;
    }
    if (ep >= 1 && ep < 4 && dir == 0) {
        if (buflen) {
            u->out = malloc(buflen);
            if (!u->out) {
                queue_ret(RET_SUBMIT, seq, devid, dir, ep, -12, NULL, 0);
                free_urb(u);
                return;
            }
            memcpy(u->out, data, buflen);
            if (fb_fidelity.usb_out_backpressure && !(usb.epsr & (1u << ep))) {
                /* Real controller NAKs an OUT until the device DCD has
                 * primed the endpoint; keep the URB pending instead of
                 * silently completing it against an unprimed endpoint. */
                u->kind = 3;
                uint32_t tmo = fb_fidelity.usb_urb_timeout_ms
                                   ? fb_fidelity.usb_urb_timeout_ms : 30000;
                u->deadline = now_ms() + tmo;
                fidelity_trace("usb_out_wait_prime",
                               "seq=%u ep=%u len=%u timeout_ms=%u",
                               seq, ep, buflen, tmo);
                return;
            }
            int bst = usbhost_bulk_out_ep(ep, u->out, buflen);
            queue_ret(RET_SUBMIT, seq, devid, dir, ep, bst, NULL, 0);
        } else {
            int bst = usbhost_bulk_out_ep(ep, NULL, 0);
            queue_ret(RET_SUBMIT, seq, devid, dir, ep, bst, NULL, 0);
        }
        free_urb(u);
        return;
    }
    if (ep >= 1 && ep < 4 && dir == 1) {
        u->kind = 1;
        u->deadline = now_ms() + 2000;
        return;
    }
    queue_ret(RET_SUBMIT, seq, devid, dir, ep, -32, NULL, 0);
    free_urb(u);
}

static void service_pending(void)
{
    uint8_t data[4096];
    uint32_t n;
    uint64_t now = now_ms();
    for (int i = 0; i < MAX_URBS; i++) {
        struct urb *u = &urbs[i];
        if (!u->used || !u->kind)
            continue;
        if (u->kind == 1) {
            if (usbhost_bulk_in(data, &n)) {
                if (n > u->len) n = u->len;
                queue_ret(RET_SUBMIT, u->seq, u->devid, u->dir, u->ep, 0, data, n);
                free_urb(u);
            } else if (now > u->deadline) {
                queue_ret(RET_SUBMIT, u->seq, u->devid, u->dir, u->ep, -110, NULL, 0);
                free_urb(u);
            }
        } else if (u->kind == 2) {
            if (usbhost_ep0_read(data, &n)) {
                uint16_t length = u->setup[6] | (u->setup[7] << 8);
                if (n > length) n = length;
                queue_ret(RET_SUBMIT, u->seq, u->devid, u->dir, u->ep, 0, data, n);
                free_urb(u);
            } else if (now > u->deadline) {
                queue_ret(RET_SUBMIT, u->seq, u->devid, u->dir, u->ep, -110, NULL, 0);
                free_urb(u);
            }
        } else if (u->kind == 3) {
            if (usb.epsr & (1u << u->ep)) {
                int bst = usbhost_bulk_out_ep(u->ep, u->out, u->len);
                queue_ret(RET_SUBMIT, u->seq, u->devid, u->dir, u->ep,
                          bst, NULL, 0);
                fidelity_trace("usb_out_delivered",
                               "seq=%u ep=%u len=%u status=%d",
                               u->seq, u->ep, u->len, bst);
                free_urb(u);
            } else if (now > u->deadline) {
                queue_ret(RET_SUBMIT, u->seq, u->devid, u->dir, u->ep,
                          -110, NULL, 0);
                fidelity_trace("usb_out_timeout",
                               "seq=%u len=%u", u->seq, u->len);
                free_urb(u);
            }
        }
    }
}

void usbip_notify_prime(void)
{
    if (client_fd < 0)
        return;
    int sent = 0;
    for (int i = 0; i < MAX_URBS; i++) {
        struct urb *u = &urbs[i];
        if (!u->used || u->kind != 3)
            continue;
        if (!(usb.epsr & (1u << u->ep)))
            continue;
        int bst = usbhost_bulk_out_ep(u->ep, u->out, u->len);
        queue_ret(RET_SUBMIT, u->seq, u->devid, u->dir, u->ep,
                  bst, NULL, 0);
        fidelity_trace("usb_out_delivered", "seq=%u ep=%u len=%u status=%d",
                       u->seq, u->ep, u->len, bst);
        free_urb(u);
        sent = 1;
    }
    if (sent)
        flush_tx();
}

static void start_enumeration(void)
{
    dev_len = cfg_len = 0;
    usbhost_start_enum();
    device_attached = 1;
    next_enum_ms = now_ms() + 1000;
}

static void parse_client(void)
{
    size_t off = 0;
    while (1) {
        if (!imported) {
            if (rxlen - off < 8)
                break;
            uint16_t code = ((uint16_t)rx[off + 2] << 8) | rx[off + 3];
            if (code == OP_REQ_DEVLIST) {
                reply_devlist();
                off += 8;
            } else if (code == OP_REQ_IMPORT) {
                if (rxlen - off < 40)
                    break;
                if (!device_attached) {
                    fprintf(stderr, "usbip: imported, attaching device\n");
                    start_enumeration();
                }
                /* Do not acknowledge IMPORT until the emulated OS has
                 * answered our own enumeration; otherwise the kernel
                 * starts GET_DESCRIPTOR while dev_desc is still empty and
                 * fails with -EPROTO. */
                if (!dev_len)
                    break;
                reply_import();
                imported = 1;
                off += 40;
            } else {
                off += 8;
            }
            continue;
        }
        if (rxlen - off < 48)
            break;
        uint32_t cmd = be32(rx + off);
        uint32_t seq = be32(rx + off + 4);
        uint32_t devid = be32(rx + off + 8);
        uint32_t dir = be32(rx + off + 12);
        uint32_t ep = be32(rx + off + 16);
        if (cmd == CMD_UNLINK) {
            uint32_t target = be32(rx + off + 20);
            for (int i = 0; i < MAX_URBS; i++) {
                if (urbs[i].used && urbs[i].seq == target) {
                    free_urb(&urbs[i]);
                    break;
                }
            }
            queue_ret(RET_UNLINK, seq, 0, 0, 0, 0, NULL, 0);
            off += 48;
            continue;
        }
        if (cmd != CMD_SUBMIT) {
            off += 48;
            continue;
        }
        uint32_t flags = be32(rx + off + 20);
        uint32_t buflen = be32(rx + off + 24);
        const uint8_t *setup = rx + off + 40;
        if (dir == 0 && buflen) {
            if (rxlen - off < 48 + buflen)
                break;
            submit_urb(seq, devid, dir, ep, flags, buflen, setup, rx + off + 48);
            off += 48 + buflen;
        } else {
            submit_urb(seq, devid, dir, ep, flags, buflen, setup, NULL);
            off += 48;
        }
    }
    if (off) {
        memmove(rx, rx + off, rxlen - off);
        rxlen -= off;
    }
}

void usbip_start(int port)
{
    if (port <= 0)
        return;
    listen_fd = socket(AF_INET, SOCK_STREAM, 0);
    if (listen_fd < 0)
        return;
    int one = 1;
    setsockopt(listen_fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    struct sockaddr_in addr = {};
    addr.sin_family = AF_INET;
    addr.sin_port = htons((uint16_t)port);
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    if (bind(listen_fd, (struct sockaddr *)&addr, sizeof(addr)) < 0 ||
        listen(listen_fd, 4) < 0) {
        close(listen_fd);
        listen_fd = -1;
        return;
    }
    set_nonblock(listen_fd);
    for (int i = 0; i < MAX_AUX; i++)
        aux[i].fd = -1;
    fprintf(stderr, "usbip: listening on :%d\n", port);
}

static void drop_client(void)
{
    if (client_fd >= 0)
        close(client_fd);
    client_fd = -1;
    imported = 0;
    rxlen = txlen = 0;
    for (int i = 0; i < MAX_URBS; i++)
        if (urbs[i].used)
            free_urb(&urbs[i]);
    if (device_attached) {
        /* A USB/IP client going away is a real unplug from the emulated
         * device's point of view: assert B-session end so the OS USB ISR
         * runs its disconnect path (and, on the CX, powers down). */
        usb_host_detach();
        usbhost_reset();
        device_attached = 0;
        dev_len = cfg_len = 0;
        fprintf(stderr, "usbip: client gone, device unplugged (BSEIS)\n");
    }
}

void usbip_stop(void)
{
    drop_client();
    for (int i = 0; i < MAX_AUX; i++) {
        if (aux[i].fd >= 0)
            close(aux[i].fd);
        aux[i].fd = -1;
    }
    if (listen_fd >= 0)
        close(listen_fd);
    listen_fd = -1;
}

void usbip_status(char *buf, int len)
{
    snprintf(buf, len, "client=%d imported=%d attached=%d dev=%u cfg=%u state=%s",
             client_fd, imported, device_attached, dev_len, cfg_len,
             usbhost_state_name());
}

static void aux_close(struct aux_conn *a)
{
    if (a->fd >= 0)
        close(a->fd);
    a->fd = -1;
    a->len = 0;
}

/* Serve DEVLIST (and reject IMPORT) on extra connections while the device
 * is imported.  Replies are tiny, so a single send() is enough. */
static void aux_poll(void)
{
    uint64_t now = now_ms();

    if (client_fd >= 0) {
        for (;;) {
            int fd = accept(listen_fd, NULL, NULL);
            int slot = -1;
            if (fd < 0)
                break;
            for (int i = 0; i < MAX_AUX; i++)
                if (aux[i].fd < 0) {
                    slot = i;
                    break;
                }
            if (slot < 0) {
                close(fd);
                continue;
            }
            set_nonblock(fd);
            aux[slot].fd = fd;
            aux[slot].len = 0;
            aux[slot].deadline = now + 3000;
        }
    }

    for (int i = 0; i < MAX_AUX; i++) {
        struct aux_conn *a = &aux[i];
        if (a->fd < 0)
            continue;
        while (a->len < sizeof(a->buf)) {
            ssize_t n = recv(a->fd, a->buf + a->len, sizeof(a->buf) - a->len, 0);
            if (n > 0) {
                a->len += (size_t)n;
                continue;
            }
            if (n == 0) {
                aux_close(a);
                break;
            }
            if (errno == EAGAIN || errno == EWOULDBLOCK)
                break;
            aux_close(a);
            break;
        }
        if (a->fd < 0)
            continue;
        if (a->len >= 8) {
            uint16_t code = be16(a->buf + 2);
            if (code == OP_REQ_DEVLIST) {
                uint8_t out[512];
                size_t n = build_devlist(out);
                (void)send(a->fd, out, n, MSG_NOSIGNAL);
            } else if (code == OP_REQ_IMPORT) {
                uint8_t out[8];
                size_t n = build_import(out, 1); /* busy */
                (void)send(a->fd, out, n, MSG_NOSIGNAL);
            }
            aux_close(a);
        } else if (now > a->deadline) {
            aux_close(a);
        }
    }
}

void usbip_poll(void)
{
    if (listen_fd < 0)
        return;

    aux_poll();

    if (client_fd < 0) {
        client_fd = accept(listen_fd, NULL, NULL);
        if (client_fd < 0)
            return;
        set_nonblock(client_fd);
        imported = 0;
        rxlen = txlen = 0;
        memset(urbs, 0, sizeof(urbs));
        fprintf(stderr, "usbip: client connected\n");
        /* Attach only on IMPORT: a DEVLIST-only client must not disturb
         * the running device. */
    }

    /* Read whatever the client sent. */
    while (rxlen < sizeof(rx)) {
        ssize_t n = recv(client_fd, rx + rxlen, sizeof(rx) - rxlen, 0);
        if (n > 0) {
            rxlen += (size_t)n;
        } else if (n == 0) {
            drop_client();
            return;
        } else if (errno == EAGAIN || errno == EWOULDBLOCK) {
            break;
        } else {
            drop_client();
            return;
        }
    }

    parse_client();

    /* Keep re-enumerating until the emulated OS answers.  After an unplug
     * the CX OS may sit powered off until ON is pressed, so this can take
     * a while; retry once a second. */
    if (device_attached && !dev_len) {
        if (usbhost_state() == USBHOST_READY) {
            uint32_t n;
            const uint8_t *d = usbhost_dev_desc(&n);
            dev_len = n;
            memcpy(dev_desc, d, n);
            if (n >= 14) {
                known_dev_len = n > sizeof(known_dev) ? sizeof(known_dev) : n;
                memcpy(known_dev, d, known_dev_len);
            }
            d = usbhost_cfg_desc(&n);
            cfg_len = n;
            memcpy(cfg_desc, d, n);
            fprintf(stderr, "usbip: enumerated dev=%u cfg=%u\n", dev_len, cfg_len);
        } else if (usbhost_state() == USBHOST_ERROR ||
                   usbhost_state() == USBHOST_IDLE) {
            /* ERROR: the OS did not answer in time.  IDLE: an emulator
             * reset (boot1/boot2/OS startup) reset the USB block after we
             * attached, so restart the host enumeration. */
            if (now_ms() > next_enum_ms) {
                fprintf(stderr, "usbip: enumeration not ready (%s), retrying\n",
                        usbhost_state_name());
                usbhost_reset();
                usbhost_start_enum();
                next_enum_ms = now_ms() + 1000;
            }
        }
    }

    if (dev_len)
        service_pending();
    flush_tx();
}
