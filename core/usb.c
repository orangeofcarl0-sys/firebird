#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include "emu.h"
#include "fidelity.h"
#include "usb.h"
#include "usbhost.h"
#include "usbip.h"
#include "usblink.h"
#include "interrupt.h"
#include "mem.h"

extern void usblink_receive(int ep, uint8_t *buf, uint32_t size);
extern void usblink_complete_send(int ep);

usb_state usb;

struct usb_qh { // Queue head
    uint32_t flags;
    uint32_t current_td;
    struct usb_td { // Transfer descriptor
        uint32_t next_td;
        uint32_t flags;
        uint32_t bufptr[5];
    } overlay;
    uint32_t reserved;
    struct usb_setup setup;
};

static void usb_int_check() {
    int_set(INT_USB, (usb.usbsts & usb.usbintr) | ((usb.otgsc >> 24) & (usb.otgsc >> 16)));
}

void usb_reset() {
    memset(&usb, 0, sizeof usb);
    usb.usbcmd = 0x80000;
    usb.portsc = 0xEC000004;
    usb.otgsc = 0x0F20; // 1120 if nothing plugged in
    usb.epcr[0] = 0x800080; // EPCR0 reset value (control endpoint)
    usb_int_check();
    usblink_reset();
    usbhost_reset();
}

/* Host attach/detach: B-session valid/invalid, as seen by the OS device ISR. */
void usb_host_attach() {
    fidelity_trace("usb_host_attach", "");
    usb.otgsc &= ~0x10;       /* clear B-session end value */
    usb.otgsc |= 0x800;       /* BSV = 1 */
    usb.otgsc &= ~0x100000;   /* clear BSEIS */
    usb.otgsc |= 0x80000;     /* BSVIS */
    usb_int_check();
}

void usb_host_detach() {
    fidelity_trace("usb_host_detach", "");
    usb.otgsc &= ~0x800;      /* B-session no longer valid */
    usb.otgsc |= 0x10;        /* B-session end value */
    usb.otgsc |= 0x100000;    /* BSEIS */
    usb.portsc &= ~1;         /* CCS = 0 */
    usb.usbsts |= 0x100;      /* suspend/disconnect */
    usb.usbsts |= 0x04;       /* port change detect */
    usb.epsr = 0;
    usb_int_check();
}

void usb_bus_reset_on() {
    usb.portsc &= ~1;
    usb.portsc |= 0x0C000100;
    usb.deviceaddr = 0;
    usb.usbsts |= 0x40;
    usb.epsr = 0;
    usb_int_check();
}

void usb_bus_reset_off() {
    usb.portsc &= ~0x0C000100;
    usb.portsc |= 1;
    usb.usbsts |= 4;
    usb_int_check();
}

static bool usb_prime(struct usb_qh *qh, uint32_t epbit) {
    uint32_t tda = qh->overlay.next_td;
    /* ChipIdea device mode accepts a prime only when the endpoint direction
     * is not already primed and the dTD is active.  Ignoring redundant or
     * inactive primes mirrors hardware instead of overwriting the active
     * QH overlay; firmware bugs that double-prime remain visible in trace. */
    if (usb.epsr & epbit) {
        fidelity_trace("usb_prime_ignored", "epbit=%x reason=primed", epbit);
        return false;
    }
    /* Boot loaders such as boot2 1.4 prime an endpoint with the overlay
     * next-dTD pointer terminated and the active dTD address in the QH
     * current-dTD field.  Only fall back when that current dTD is aligned
     * and active, so a stale completed TD is never re-primed. */
    if (tda == 1) {
        uint32_t cur = qh->current_td;
        if (cur && !(cur & 0x1F)) {
            struct usb_td *cur_td = (struct usb_td *)(intptr_t)phys_mem_ptr(cur, 0x1C);
            if (cur_td && (cur_td->flags & 0x80)) {
                tda = cur;
                fidelity_trace("usb_prime_current_td",
                               "epbit=%x td=%08x flags=%08x",
                               epbit, tda, cur_td->flags);
            }
        }
    }
    if (!tda || (tda & 0x1F)) {
        fidelity_trace("usb_prime_ignored",
                       "epbit=%x reason=bad_td ptr=%08x", epbit, tda);
        return false;
    }
    struct usb_td *td = (struct usb_td *)(intptr_t)phys_mem_ptr(tda, 0x1C);
    if (!td) {
        fidelity_trace("usb_prime_ignored",
                       "epbit=%x reason=unmapped_td ptr=%08x", epbit, tda);
        return false;
    }
    if (!(td->flags & 0x80)) {
        fidelity_trace("usb_prime_ignored",
                       "epbit=%x reason=inactive td=%08x flags=%08x",
                       epbit, tda, td->flags);
        return false;
    }

    qh->current_td = tda;
    memcpy(&qh->overlay, td, 0x1C);
    usb.epsr |= epbit;
    return true;
}

static uint64_t usb_td_error_count;

static void usb_complete(struct usb_qh *qh, uint32_t epbit, uint32_t size) {
    uint32_t tda = qh->current_td;
    if (tda & 0x1F)
        error("USB: TD not 32-byte aligned");
    struct usb_td *td = (struct usb_td *)(intptr_t)phys_mem_ptr(tda, 0x1C);
    if (!td)
        error("USB: bad TD");

    uint32_t err_flags = 0;
    if (epbit == 2 && fb_fidelity.usb_td_error_after &&
        ++usb_td_error_count > fb_fidelity.usb_td_error_after) {
        err_flags = (fb_fidelity.usb_td_error_flags
                        ? fb_fidelity.usb_td_error_flags : 0x40) & 0xFF;
    }
    td->flags &= ~0xFF; // clear status bits
    if (err_flags) {
        /* Fault injection: halt the dTD with error status instead of a
         * normal completion; total-bytes is left unchanged. */
        td->flags |= err_flags;
        fidelity_trace("usb_td_error",
                       "epbit=%x size=%u flags=%08x err=%02x count=%llu",
                       epbit, size, qh->overlay.flags, err_flags,
                       (unsigned long long)usb_td_error_count);
    } else {
        td->flags -= size << 16;
        fidelity_trace("usb_td_complete", "epbit=%x size=%u flags=%08x",
                       epbit, size, qh->overlay.flags);
    }
    usb.epsr &= ~epbit;
    usb.epcomplete |= epbit;
    if (err_flags) {
        usb.usbsts |= 0x02; /* USB error interrupt status */
        usb_int_check();
    }
    if (qh->overlay.flags & 0x8000) { // IOC (interrupt on complete)
        usb.usbsts |= 1;
        usb_int_check();
    }
}

void usb_receive_setup_packet(int endpoint, const void *packet) {
    const uint8_t *s = (const uint8_t *)packet;
    fidelity_trace("usb_setup",
                   "ep=%d bm=%02x req=%02x val=%04x idx=%04x len=%u",
                   endpoint, s[0], s[1],
                   (unsigned)(s[2] | (s[3] << 8)),
                   (unsigned)(s[4] | (s[5] << 8)),
                   (unsigned)(s[6] | (s[7] << 8)));
    struct usb_qh *qh = (struct usb_qh *)(intptr_t)phys_mem_ptr(usb.eplistaddr + (endpoint * 0x80), 0x30);
    if (!qh)
        error("USB: bad QH");
    memcpy(&qh->setup, packet, 8);
    //printf("Receive setup packet\n");
    usb.epsetupsr |= 1 << endpoint;
    if (qh->flags & 0x8000) { // IOS (interrupt on setup)
        usb.usbsts |= 1;
        usb_int_check();
    }
}

int usb_receive_packet(int endpoint, const void *packet, uint32_t size) {
    if (!(usb.epsr & (1 << endpoint))) {
        fidelity_trace("usb_unprimed_drop", "ep=%d size=%u", endpoint, size);
        printf("USB: can't receive packet, endpoint not primed\n");
        return -32;
    }
    struct usb_qh *qh = (struct usb_qh *)(intptr_t)phys_mem_ptr(usb.eplistaddr + (endpoint * 0x80), 0x30);
    if (!qh)
        error("USB: bad QH");
    uint32_t maxsize = qh->overlay.flags >> 16 & 0x7FFF;
    //printf("USB: receiving %d, max %d\n", size, maxsize);
    if (size > maxsize) {
        printf("USB: too big\n");
        return -32;
    }
    if (size) {
        // assumes contiguous buffer
        void *buf = (void *)(intptr_t)phys_mem_ptr(qh->overlay.bufptr[0], size);
        if (!buf)
            error("USB: bad buffer");
        memcpy(buf, packet, size);
    }
    usb_complete(qh, 1 << endpoint, size);
    if (endpoint == 1 && fb_fidelity.usb_td_error_after &&
        usb_td_error_count > fb_fidelity.usb_td_error_after)
        return -32;
    return 0;
}

/* B0000000 (and B4000000?): USB */
uint8_t usb_read_byte(uint32_t addr) {
    //printf("[usb readb %08x]\n", addr);
    if ((addr & 0x1FF) == 0x100) return 0x40; // CAPLENGTH: operational registers start at +40
    return bad_read_byte(addr);
}
uint16_t usb_read_half(uint32_t addr) {
    //printf("[usb readh %08x]\n", addr);
    if ((addr & 0x1FF) == 0x102) return 0x0100; // HCIVERSION: EHCI 1.0
    return bad_read_half(addr);
}
uint32_t usb_read_word(uint32_t addr) {
    //printf("[usb read  %08x]\n", addr);
    switch (addr & 0x1FF) {
        /* Module identification registers */
        case 0x000: return 0x0042FA05; // ID: revision 0x42, ID 5
        case 0x004: return 0x000002C5; // HWGENERAL
        case 0x008: return 0x10020001; // HWHOST
        case 0x00C: return 0x00000009; // HWDEVICE
        case 0x010: return 0x80050708; // HWTXBUF
        case 0x014: return 0x00000508; // HWRXBUF

            /* Capability registers */
        case 0x100: return 0x01000040; // CAPLENGTH and HCIVERSION
        case 0x104: return 0x00010011; // HCSPARAMS: Port indicator control, port power control, 1 port
        case 0x108: return 0x00000006; // HCCPARAMS: Asynchronous schedule park, programmable frame list
        case 0x10C: return 0x00000000; // HCSP-PORTROUTE

        case 0x120: return 0x00000001; // DCIVERSION: 0.1
        case 0x124: return 0x00000184; // DCCPARAMS: Host capable, device capable, 4 endpoints

            /* Operational registers */
        case 0x140: return usb.usbcmd;
        case 0x144: return usb.usbsts;
        case 0x148: return usb.usbintr;
        case 0x154: return usb.deviceaddr;
        case 0x158: return usb.eplistaddr;
        case 0x184: return usb.portsc;
        case 0x1A4: return usb.otgsc;
        case 0x1A8: return usb.usbmode; // USBMODE
        case 0x1AC: return usb.epsetupsr;
        case 0x1B0: return 0; // EPPRIME
        case 0x1B4: return 0; // EPFLUSH
        case 0x1B8: return usb.epsr;
        case 0x1BC: return usb.epcomplete;
        case 0x1C0: return usb.epcr[0]; // EPCR0
        case 0x1C4: return usb.epcr[1]; // EPCR1
        case 0x1C8: return usb.epcr[2]; // EPCR2
        case 0x1CC: return usb.epcr[3]; // EPCR3
    }
    return bad_read_word(addr);
}
void usb_write_word(uint32_t addr, uint32_t value) {
    //printf("[usb write %08x %08x]\n", addr, value);
    fidelity_trace("usb_regw", "off=%03x value=%08x", addr & 0x1FF, value);
    switch (addr & 0x1FF) {
        /* Device/host timer registers */
        case 0x080: return; // used by diags
        case 0x084: return; // used by diags

            /* Operational registers */
        case 0x140: // USBCMD
            if (value & 2) {
                //printf("usb reset\n");
                usb_reset();
                return;
            }
            usb.usbcmd = value;
            return;
        case 0x144: // USBSTS
            usb.usbsts &= ~value;
            usb_int_check();
            return;
        case 0x148: // USBINTR
            usb.usbintr = value & 0x030101D7;
            usb_int_check();
            return;
        case 0x154: // DEVICEADDR
            usb.deviceaddr = value & 0xFE000000;
            return;
        case 0x158: // EPLISTADDR
            usb.eplistaddr = value & 0xFFFFF800;
            return;
        case 0x184: // PORTSC
            return;
        case 0x1A4: // OTGSC
            usb.otgsc = (usb.otgsc & ~0x7F00003B) | (value & 0x7F00003B);
            usb.otgsc &= ~(value & 0x007F0000);
            usb_int_check();
            return;
        case 0x1A8: // USBMODE
            usb.usbmode = value;
            fidelity_trace("usb_usbmode", "value=%08x", value);
            return;
        case 0x1AC: // EPSETUPSR
            usb.epsetupsr &= ~value;
            return;
        case 0x1B0: { // EPPRIME
            fidelity_trace("usb_epprime", "value=%08x", value);
            int ep;
            static uint64_t usb_rx_prime_count;
            for (ep = 0; ep < 4; ep++) {
                if (value & (1 << ep)) {
                    //printf("Priming endpoint %d for receive\n", ep);
                    struct usb_qh *qh = (struct usb_qh *)(intptr_t)phys_mem_ptr(usb.eplistaddr + (ep * 0x80), 0x30);
                    if (!qh)
                        error("USB: bad QH");
                    if (ep == 1 && fb_fidelity.usb_prime_drop_after &&
                        ++usb_rx_prime_count >
                            fb_fidelity.usb_prime_drop_after) {
                        fidelity_trace("usb_prime_dropped",
                                       "ep=%d count=%llu", ep,
                                       (unsigned long long)usb_rx_prime_count);
                        continue;
                    }
                    if (usb_prime(qh, 1 << ep)) {
                        fidelity_trace("usb_qh_rx",
                                       "ep=%d cap=%08x ov_next=%08x ov_flags=%08x buf=%08x,%08x,%08x,%08x,%08x epcr=%08x usbmode=%08x",
                                       ep, qh->flags, qh->overlay.next_td,
                                       qh->overlay.flags, qh->overlay.bufptr[0],
                                       qh->overlay.bufptr[1], qh->overlay.bufptr[2],
                                       qh->overlay.bufptr[3], qh->overlay.bufptr[4],
                                       usb.epcr[ep], usb.usbmode);

                        usblink_complete_send(ep);
                        usbhost_try_send_ep(ep);
                    }
                }
                if (value & (0x10000 << ep)) {
                    //printf("Priming endpoint %d for transmit\n", ep);
                    struct usb_qh *qh = (struct usb_qh *)(intptr_t)phys_mem_ptr(usb.eplistaddr + (ep * 0x80) + 0x40, 0x30);
                    if (!qh)
                        error("USB: bad QH");

                    do {
                        if (!usb_prime(qh, 0x10000 << ep))
                            break;
                        fidelity_trace("usb_qh_tx",
                                       "ep=%d cap=%08x ov_next=%08x ov_flags=%08x buf0=%08x epcr=%08x usbmode=%08x",
                                       ep, qh->flags, qh->overlay.next_td,
                                       qh->overlay.flags, qh->overlay.bufptr[0],
                                       usb.epcr[ep], usb.usbmode);

                        uint32_t size = qh->overlay.flags >> 16 & 0x7FFF;
                        uint8_t *buf = (uint8_t*)(intptr_t)phys_mem_ptr(qh->overlay.bufptr[0], size);
                        if (ep == 0 && buf && size > 0 && size <= 64) {
                            char hex[3 * 64 + 1];
                            uint32_t i;
                            for (i = 0; i < size; i++)
                                snprintf(hex + i * 3, 4, "%02x ", buf[i]);
                            hex[size * 3] = '\0';
                            fidelity_trace("usb_ep0_tx", "len=%u data=%s", size, hex);
                        }
                        if (!usbhost_ep0_in(ep, buf, size) &&
                            !usbhost_ep_in(ep, buf, size))
                            usblink_receive(ep, buf, size);

                        usb_complete(qh, 0x10000 << ep, size);
                        /* A control-read data stage is followed by the host
                         * status OUT ZLP; complete it now if firmware already
                         * primed EP0 RX, otherwise it is delivered on prime. */
                        if (ep == 0)
                            usbhost_try_send_ep(0);
                    } while(!(qh->overlay.next_td & 1));
                }
            }
            usbip_notify_prime();
            return;
        }
        case 0x1B4: // EPFLUSH
            fidelity_trace("usb_epflush", "value=%08x", value);
            usb.epsr &= ~value;
            // anything else that needs to be done? :/
            return;
        case 0x1BC: // EPCOMPLETE
            usb.epcomplete &= ~value;
            return;
        case 0x1C0: // EPCR0
        case 0x1C4: // EPCR1
        case 0x1C8: // EPCR2
        case 0x1CC: // EPCR3
            usb.epcr[(addr >> 2) & 3] = value;
            fidelity_trace("usb_epcr", "n=%u value=%08x", (addr >> 2) & 3, value);
            return;
    }
    bad_write_word(addr, value);
}

bool usb_suspend(emu_snapshot *snapshot)
{
    return snapshot_write(snapshot, &usb, sizeof(usb));
}

bool usb_resume(const emu_snapshot *snapshot)
{
    return snapshot_read(snapshot, &usb, sizeof(usb));
}
