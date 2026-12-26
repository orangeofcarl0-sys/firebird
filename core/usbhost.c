#include <stdio.h>
#include <string.h>

#include "emu.h"
#include "fidelity.h"
#include "usb.h"
#include "usbhost.h"

/* Timing is counted in 10 ms polls (throttle event). */
#define USBHOST_DELAY_TICKS 5
#define USBHOST_TIMEOUT_TICKS 200

static usbhost_state_t state = USBHOST_IDLE;
static unsigned ticks;
static unsigned wait_ticks;
static uint8_t last_setup[8];

static uint8_t dev_desc[64];
static uint32_t dev_desc_len;
static uint8_t cfg_desc[512];
static uint32_t cfg_desc_len;
static uint8_t ep0_tmp[2048];
static uint32_t ep0_tmp_len;
static bool host_mode;
/* Control-read status stage: after the host consumes the device's IN data
 * it sends a zero-length OUT packet on EP0.  Hardware completes the RX
 * status dTD when firmware primes it, so keep the ZLP pending until EPPRIME
 * finds the endpoint ready. */
static bool ep0_status_out_pending;
#define USBHOST_BULK_EPS 4
static struct {
    uint8_t data[2048];
    uint32_t len;
    bool valid;
} pending_out[USBHOST_BULK_EPS];

#define RXQ_FRAMES 16
struct rx_frame {
    uint8_t data[2048];
    uint32_t len;
};
static struct rx_frame rxq[RXQ_FRAMES];
static unsigned rx_head, rx_tail;
static struct rx_frame ep0q[RXQ_FRAMES];
static unsigned ep0_head, ep0_tail;

static const char *state_names[] = {
    "idle", "attach", "reset-on", "reset-off", "set-address",
    "get-dev-desc8", "get-dev-desc", "get-config-desc", "set-config",
    "ready", "error"
};

static void send_setup(uint8_t bmRequestType, uint8_t bRequest,
                       uint16_t wValue, uint16_t wIndex, uint16_t wLength)
{
    usb_setup s;
    s.bmRequestType = bmRequestType;
    s.bRequest = bRequest;
    s.wValue = wValue;
    s.wIndex = wIndex;
    s.wLength = wLength;
    memcpy(last_setup, &s, 8);
    usb_receive_setup_packet(0, &s);
}

void usbhost_reset(void)
{
    state = USBHOST_IDLE;
    ticks = wait_ticks = 0;
    dev_desc_len = cfg_desc_len = ep0_tmp_len = 0;
    host_mode = false;
    ep0_status_out_pending = false;
    rx_head = rx_tail = 0;
    ep0_head = ep0_tail = 0;
    memset(pending_out, 0, sizeof(pending_out));
}

bool usbhost_start_enum(void)
{
    if (state != USBHOST_IDLE && state != USBHOST_READY && state != USBHOST_ERROR)
        return false;

    usbhost_reset();
    host_mode = true;
    usb_host_attach();
    usb_bus_reset_on();
    state = USBHOST_ATTACH;
    ticks = 0;
    return true;
}

static void next_state(usbhost_state_t s)
{
    state = s;
    ticks = 0;
    wait_ticks = 0;
}

void usbhost_poll(void)
{
    if (state == USBHOST_IDLE || state == USBHOST_READY || state == USBHOST_ERROR)
        return;

    ticks++;
    if (ticks < USBHOST_DELAY_TICKS)
        return;

    switch (state) {
        case USBHOST_ATTACH:
            usb_bus_reset_off();
            next_state(USBHOST_RESET_OFF);
            break;

        case USBHOST_RESET_OFF:
            send_setup(0x00, 5, 1, 0, 0); /* SET_ADDRESS(1) */
            next_state(USBHOST_SET_ADDRESS);
            break;

        case USBHOST_SET_ADDRESS:
            send_setup(0x80, 6, 0x0100, 0, 8); /* GET_DESCRIPTOR(device, 8) */
            next_state(USBHOST_GET_DEV_DESC8);
            break;

        case USBHOST_GET_DEV_DESC8:
        case USBHOST_GET_DEV_DESC:
        case USBHOST_GET_CONFIG_DESC:
            if (++wait_ticks > USBHOST_TIMEOUT_TICKS) {
                state = USBHOST_ERROR;
                return;
            }
            break;

        case USBHOST_SET_CONFIG:
            if (++wait_ticks > USBHOST_TIMEOUT_TICKS) {
                state = USBHOST_READY;
                return;
            }
            break;

        default:
            break;
    }
}

bool usbhost_ep0_in(int ep, const void *buf, uint32_t size)
{
    if (ep != 0)
        return false;

    if (state != USBHOST_GET_DEV_DESC8 &&
        state != USBHOST_GET_DEV_DESC &&
        state != USBHOST_GET_CONFIG_DESC) {
        if (!host_mode)
            return false;
        unsigned next = (ep0_head + 1) % RXQ_FRAMES;
        if (next == ep0_tail)
            ep0_tail = (ep0_tail + 1) % RXQ_FRAMES;
        if (size > sizeof(ep0q[ep0_head].data))
            size = sizeof(ep0q[ep0_head].data);
        memcpy(ep0q[ep0_head].data, buf, size);
        ep0q[ep0_head].len = size;
        ep0_head = next;
        return true;
    }

    if (size > sizeof(ep0_tmp))
        size = sizeof(ep0_tmp);
    memcpy(ep0_tmp, buf, size);
    ep0_tmp_len = size;
    /* Data stage consumed: the host will send the control-read status ZLP
     * once the device primes EP0 RX. */
    ep0_status_out_pending = true;

    switch (state) {
        case USBHOST_GET_DEV_DESC8: {
            uint32_t n = size > 8 ? 8 : size;
            memcpy(dev_desc, ep0_tmp, n);
            dev_desc_len = n;
            send_setup(0x80, 6, 0x0100, 0, 64);
            next_state(USBHOST_GET_DEV_DESC);
            break;
        }
        case USBHOST_GET_DEV_DESC: {
            uint32_t n = size;
            if (n >= 1 && ep0_tmp[0] < n && ep0_tmp[0] >= 8)
                n = ep0_tmp[0];
            if (n > sizeof(dev_desc))
                n = sizeof(dev_desc);
            memcpy(dev_desc, ep0_tmp, n);
            dev_desc_len = n;
            send_setup(0x80, 6, 0x0200, 0, 255);
            next_state(USBHOST_GET_CONFIG_DESC);
            break;
        }
        case USBHOST_GET_CONFIG_DESC: {
            uint32_t n = size;
            if (n >= 4) {
                uint32_t total = ep0_tmp[2] | (ep0_tmp[3] << 8);
                if (total >= 9 && total < n)
                    n = total;
            }
            if (n > sizeof(cfg_desc))
                n = sizeof(cfg_desc);
            memcpy(cfg_desc, ep0_tmp, n);
            cfg_desc_len = n;
            send_setup(0x00, 9, 1, 0, 0); /* SET_CONFIGURATION(1) */
            next_state(USBHOST_SET_CONFIG);
            break;
        }
        default:
            break;
    }
    return true;
}

bool usbhost_ep_in(int ep, const void *buf, uint32_t size)
{
    if (!host_mode || ep < 1 || ep >= USBHOST_BULK_EPS)
        return false;

    unsigned next = (rx_head + 1) % RXQ_FRAMES;
    if (next == rx_tail) {
        /* Queue full: drop the oldest frame. */
        rx_tail = (rx_tail + 1) % RXQ_FRAMES;
    }
    if (size > sizeof(rxq[rx_head].data))
        size = sizeof(rxq[rx_head].data);
    memcpy(rxq[rx_head].data, buf, size);
    rxq[rx_head].len = size;
    rx_head = next;
    return true;
}

bool usbhost_try_send_ep(int ep)
{
    if (!host_mode || ep < 0 || ep >= USBHOST_BULK_EPS)
        return false;
    if (ep == 0) {
        if (!ep0_status_out_pending || !(usb.epsr & 1u))
            return false;
        ep0_status_out_pending = false;
        fidelity_trace("usb_ep0_status_out", "size=0");
        usb_receive_packet(0, NULL, 0);
        return true;
    }
    if (!pending_out[ep].valid || !(usb.epsr & (1u << ep)))
        return false;
    usb_receive_packet(ep, pending_out[ep].data, pending_out[ep].len);
    pending_out[ep].valid = false;
    return true;
}

bool usbhost_try_send(void)
{
    return usbhost_try_send_ep(1);
}

int usbhost_bulk_out_ep(int ep, const void *data, uint32_t size)
{
    if (!host_mode || ep < 1 || ep >= USBHOST_BULK_EPS)
        return -32;
    if (size > sizeof(pending_out[ep].data))
        return -32;
    if (usb.epsr & (1u << ep))
        return usb_receive_packet(ep, data, size);
    /* Endpoint not primed yet: queue one packet and deliver it on EPPRIME. */
    if (data && size)
        memcpy(pending_out[ep].data, data, size);
    pending_out[ep].len = size;
    pending_out[ep].valid = true;
    return 0;
}

int usbhost_bulk_out(const void *data, uint32_t size)
{
    return usbhost_bulk_out_ep(1, data, size);
}

bool usbhost_bulk_in(uint8_t *buf, uint32_t *size)
{
    if (rx_tail == rx_head)
        return false;
    *size = rxq[rx_tail].len;
    memcpy(buf, rxq[rx_tail].data, rxq[rx_tail].len);
    rx_tail = (rx_tail + 1) % RXQ_FRAMES;
    return true;
}

uint32_t usbhost_rx_count(void)
{
    return (rx_head + RXQ_FRAMES - rx_tail) % RXQ_FRAMES;
}

bool usbhost_ep0_out(int ep, const void *buf, uint32_t size)
{
    (void)ep;
    (void)buf;
    (void)size;
    return false;
}

bool usbhost_control_setup(const void *setup8)
{
    memcpy(last_setup, setup8, 8);
    usb_receive_setup_packet(0, setup8);
    return true;
}

bool usbhost_ep0_send_out(const void *data, uint32_t size)
{
    if (!host_mode || !(usb.epsr & 1))
        return false;
    if (size > 2048)
        return false;
    return usb_receive_packet(0, data, size) == 0;
}

bool usbhost_ep0_read(uint8_t *buf, uint32_t *size)
{
    if (ep0_tail == ep0_head)
        return false;
    *size = ep0q[ep0_tail].len;
    memcpy(buf, ep0q[ep0_tail].data, ep0q[ep0_tail].len);
    ep0_tail = (ep0_tail + 1) % RXQ_FRAMES;
    return true;
}

usbhost_state_t usbhost_state(void)
{
    return state;
}

const char *usbhost_state_name(void)
{
    return state_names[state];
}

const uint8_t *usbhost_dev_desc(uint32_t *len)
{
    *len = dev_desc_len;
    return dev_desc;
}

const uint8_t *usbhost_cfg_desc(uint32_t *len)
{
    *len = cfg_desc_len;
    return cfg_desc;
}

uint32_t usbhost_last_setup(void)
{
    uint32_t v;
    memcpy(&v, last_setup, 4);
    return v;
}

void usbhost_dump(void)
{
    uint32_t i;
    emuprintf("usbhost state=%s dev=%u cfg=%u\n",
              usbhost_state_name(), dev_desc_len, cfg_desc_len);
    emuprintf("  dev:");
    for (i = 0; i < dev_desc_len; i++)
        emuprintf(" %02x", dev_desc[i]);
    emuprintf("\n  cfg:");
    for (i = 0; i < cfg_desc_len; i++)
        emuprintf(" %02x", cfg_desc[i]);
    emuprintf("\n");
}
