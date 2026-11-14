/*
 * The puck's USB identity: a Valve Steam Controller dongle (28DE:1304) with one
 * HID interface per bond slot, plus the CDC console.
 */

#ifndef PUCK_USB_H
#define PUCK_USB_H

/* One HID interface per bond slot. A real dongle exposes four and Steam treats
 * each as an independent controller, interface N owning slot N.
 */
#define PUCK_HID_SLOTS 4

/*
 * Build and start the USB device. Must run before anything tries to use the
 * console, and replaces Zephyr's cdc_acm_serial auto-init (which is disabled in
 * prj.conf because it hardcodes its own VID/PID and registers only CDC).
 */
int puck_usb_init(void);

/* True if THIS boot came up as a Pro Controller. Ask this rather than re-reading
 * NVS: the stored request is consumed at init while the mode is one-shot.
 */
bool puck_usb_is_pro(void);

/* True if THIS boot came up as the Pro Controller 2, rather than the Switch 1
 * one. Implies puck_usb_is_pro().
 */
bool puck_usb_is_pro2(void);

/*
 * TEST: leave the bus and come back as the right Joy-Con (jc) or the Pro
 * Controller 2, without a reboot. Pro Controller 2 boots only; safe from
 * any thread, the work runs on the system work queue.
 */
void puck_usb_reattach(bool jc);

/* True if this boot brought up the four Valve dongle interfaces (DONGLE and
 * COMBO). Gate anything that sends to Steam on this.
 */
bool puck_usb_has_dongle(void);

/* True if this boot must hand the radio to RF, meaning anything that forwards the
 * controller onward, which is every mode except the dongle.
 */
bool puck_usb_needs_rf(void);

/* True if this boot is a Joy-Con pair: the Joy-Con pair type, or the same
 * on a PC (PUCK_USB_MODE_DUAL_PC in switch2_store.h).
 */
bool puck_usb_is_dual(void);

/*
 * A console is awake and reading this pad. A sleeping Switch 2 restarts the
 * puck and never configures the new boot, so being configured this boot on
 * a bus that is not suspended means awake.
 */
bool puck_usb_console_awake(void);

/* A host has configured the device since the last bus reset. */
bool puck_usb_configured(void);

/* The host has suspended the bus. */
bool puck_usb_suspended(void);

/* The USB mode this boot took, PUCK_USB_MODE_* in switch2_store.h. */
uint8_t puck_usb_mode_now(void);

/* Leave the bus (false) or come back (true), powered throughout: what the
 * host sees of the controller turning off and on. From thread context.
 */
void puck_usb_present(bool on);

/*
 * A Pro Controller boot stays off the bus until its controller answers, so a
 * console sees no pad with the controller off. Call before puck_usb_init().
 * Only a saved Pro Controller type with a controller bonded is held, not the
 * Joy-Con pair. puck_usb_present(true) attaches.
 */
void puck_usb_hold_at_boot(bool hold);

/* This boot is held off the bus and has not attached yet. */
bool puck_usb_held(void);

/* Print this boot's USB identity and the previous one. Bound to console key 's'. */
void puck_usb_dump_mode(void);

#endif /* PUCK_USB_H */
