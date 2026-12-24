/* Native USB/IP 1.1 server for the emulated Nspire device. */
#ifndef _H_USBIP
#define _H_USBIP

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void usbip_start(int port);
void usbip_poll(void);
void usbip_notify_prime(void);
void usbip_stop(void);
void usbip_status(char *buf, int len);

#ifdef __cplusplus
}
#endif

#endif
