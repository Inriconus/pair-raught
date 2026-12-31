/*
 * The Switch 2 Pro Controller identity on USB: all five of its interfaces, as
 * one class. Registered by puck_usb.c when usb.pro2 is set. See switch2_usb.c.
 */

#ifndef SWITCH2_USB_H
#define SWITCH2_USB_H

#include <stdbool.h>
#include <zephyr/usb/usbd.h>

#include "puck_input.h"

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

/*
 * A TEST: answer as a right Joy-Con 2, which the console gives the Joy-Con
 * mouse, in place of the Pro Controller 2. Only while off the bus: the
 * console asks once per connection. See puck_usb_reattach().
 */
void switch2_usb_set_jc(bool jc);

/* Save the diagnostic records held while BLE shared the radio. */
void switch2_usb_flush(void);

/* Whether this identity is answering as the right Joy-Con. */
bool switch2_usb_jc(void);

/* Fresh Steam Controller input, so send a report now. */
void switch2_usb_input_ready(void);

/* The wake test, wake.unlock 2 or 3. Press B over USB with the BLE unlock's
 * timing, switch2_usb_unlock_ms() in all.
 */
void switch2_usb_unlock_start(void);
uint32_t switch2_usb_unlock_ms(void);

/* The same, after delay_ms in place of wake.delay. */
void switch2_usb_unlock_start_in(uint32_t delay_ms);

/* Whether B is down right now in that sequence, for every USB type. */
bool switch2_usb_unlock_b(void);

/* The left Joy-Con's rumble, an output report 0x01 as BLE writes it, played
 * on the left side.
 */
void switch2_usb_rumble_left(const uint8_t *data, size_t len);

/*
 * The Steam Controller's three newest distinct motion samples, oldest
 * first, in the same frame: the accelerometer at 4096 to the g and the gyro
 * raw, for the dual test's BLE left Joy-Con, whose packed motion section
 * carries them in fields of its own. In the dual test the motion is the
 * left one's, and the right one reads still. False with no controller live.
 */
bool switch2_motion_left_samples(int16_t a[3][3], int16_t g[3][3]);

/* The Steam Controller's gyro counts per rad/s, 2000 degrees a second at full
 * scale. Five turns on a table measured 936.
 */
#define SC_GYRO_PER_RAD 938.7f

/* Sent turns are this much larger than the real ones. In a game, a real
 * Joy-Con and a real Pro Controller turned 4% and 2% further than 1:1 did.
 */
#define NS2_TURN_SCALE 1.033f

/* Turn an orientation, w x y z, by one sample. Gains of 10 are 1:1. */
void switch2_motion_turn(float q[4], const struct puck_imu *p,
			 uint32_t span_us, const uint8_t gain[3]);

/*
 * The 64 bytes this type would send now, for the live test. The pair's is
 * its right Joy-Con. Dongle mode only, where nothing else builds reports.
 */
void switch2_usb_preview(bool pair, uint8_t *report);

#endif /* SWITCH2_USB_H */
