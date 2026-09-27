/*
 * The Switch 2 Pro Controller identity on USB: all five of its interfaces, as
 * one class. Registered by puck_usb.c when usb.pro2 is set. See switch2_usb.c.
 */

#ifndef SWITCH2_USB_H
#define SWITCH2_USB_H

#include <stdbool.h>
#include <zephyr/usb/usbd.h>

/* The class instance name puck_usb.c registers. */
#define SWITCH2_USB_CLASS_NAME "ns2_pro2"

/*
 * What a host did with the identity, this boot and the boot before. Bound to
 * console key 's'. The identity has no console of its own, since the real
 * device has none, so this is read afterwards from dongle mode.
 */
void switch2_usb_dump(void);

/* Whether a host has configured this identity since boot. The probation
 * timer in puck_usb.c asks, and gives up on the identity if not.
 */
bool switch2_usb_configured(void);

/*
 * Register the vendor requests a console asks on endpoint 0. Call before
 * usbd_init(). See the handshake in switch2_usb.c.
 */
int switch2_usb_register_vreqs(struct usbd_context *ctx);

/*
 * Put the real controller's audio endpoint addresses back into the
 * descriptors a host reads. Call after usbd_init(), once the stack has
 * assigned endpoints, and before usbd_enable(). See switch2_usb.c.
 */
void switch2_usb_mask_iso(void);

/* Note in the record that probation ran out, before the reboot. */
void switch2_usb_gave_up(void);

/* A bus-level event, by enum usbd_msg_type, recorded alongside the rest. */
void switch2_usb_bus_event(int type);

#endif /* SWITCH2_USB_H */
