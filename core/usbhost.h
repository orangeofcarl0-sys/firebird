/* Minimal USB host-side state machine for the emulated Nspire device.
 *
 * This is the P1 prototype: drive the emulated device controller through
 * attach/bus-reset/SET_ADDRESS/GET_DESCRIPTOR/SET_CONFIGURATION and capture
 * the EP0 responses.  It deliberately talks only to the existing usb.c
 * endpoint interface, so the emulated OS remains the device stack. */
#ifndef _H_USBHOST
#define _H_USBHOST

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    USBHOST_IDLE = 0,
    USBHOST_ATTACH,
    USBHOST_RESET_ON,
    USBHOST_RESET_OFF,
    USBHOST_SET_ADDRESS,
    USBHOST_GET_DEV_DESC8,
    USBHOST_GET_DEV_DESC,
    USBHOST_GET_CONFIG_DESC,
    USBHOST_SET_CONFIG,
    USBHOST_READY,
    USBHOST_ERROR
} usbhost_state_t;

void usbhost_reset(void);
bool usbhost_start_enum(void);
void usbhost_poll(void);
/* Called from usb.c when the device primed an IN endpoint with data. */
bool usbhost_ep0_in(int ep, const void *buf, uint32_t size);
bool usbhost_ep_in(int ep, const void *buf, uint32_t size);
/* Called from usb.c when the host-side data stage is needed. */
bool usbhost_ep0_out(int ep, const void *buf, uint32_t size);
/* Raw control transfers for the host-visible transport (USB/IP). */
bool usbhost_control_setup(const void *setup8);
bool usbhost_ep0_send_out(const void *data, uint32_t size);
bool usbhost_ep0_read(uint8_t *buf, uint32_t *size);

/* Raw bulk OUT endpoints (OS4.5 uses EP1 OUT; boot2 1.4 uses EP2 OUT). */
int usbhost_bulk_out_ep(int ep, const void *data, uint32_t size);
int usbhost_bulk_out(const void *data, uint32_t size);
bool usbhost_try_send_ep(int ep);
bool usbhost_try_send(void);
/* Returns the next captured IN frame, or false if the queue is empty. */
bool usbhost_bulk_in(uint8_t *buf, uint32_t *size);
uint32_t usbhost_rx_count(void);

usbhost_state_t usbhost_state(void);
const char *usbhost_state_name(void);
const uint8_t *usbhost_dev_desc(uint32_t *len);
const uint8_t *usbhost_cfg_desc(uint32_t *len);
uint32_t usbhost_last_setup(void);
void usbhost_dump(void);

#ifdef __cplusplus
}
#endif

#endif
