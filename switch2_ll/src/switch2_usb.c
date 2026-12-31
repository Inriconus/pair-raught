/*
 * THE SWITCH 2 PRO CONTROLLER, as a USB device: all five of its interfaces.
 *
 * Copied from a real one. Its descriptors were read from a borrowed controller
 * and are kept in reference/procon2; the arrays in ns2_desc.h are generated from
 * that dump by reference/procon2/gen_desc.py, byte for byte. In short:
 *
 *   device     057E:2069, bcdDevice 0x0201, class EF/02/01 (a composite of
 *              interface associations), "Nintendo" / "Switch 2 Pro Controller"
 *   0  HID     interrupt in and out, 64 bytes; report descriptor with input
 *              reports 5 and 9 and output report 2
 *   1  vendor  bulk in and out, 64 bytes: the configuration interface
 *   2  audio   USB Audio 1.0 control
 *   3  audio   streaming out, the headphone jack, 48 kHz stereo 16-bit
 *   4  audio   streaming in, the microphone
 *
 * The console rejected HID alone and HID plus vendor during enumeration, so
 * this copies the whole shape. Two differences remain.
 *
 *   - The nRF52840's one isochronous pair is endpoint 8, but the descriptors
 *     still say 0x03 and 0x83 (see the deviation below). Audio is
 *     descriptors only.
 *   - No Microsoft OS descriptors, so Windows does not bind WinUSB to
 *     interface 1 by itself. The console does not use them.
 *
 * Vendor commands use the same framing switch2_gatt.c answers over BLE, and a
 * real controller's replies are in reference/procon2/init_replies.txt.
 *
 * This identity has no serial console, so what the host did is kept in NVS.
 * tools/bootsel.ps1 -Pro1 boots once with a console to read it.
 */

#include <zephyr/kernel.h>
#include <zephyr/usb/usbd.h>
#include <zephyr/usb/usbd_msg.h>
#include <zephyr/usb/class/hid.h>
#include <zephyr/drivers/usb/udc.h>
#include <hal/nrf_power.h>
#include <zephyr/sys/reboot.h>
#include <string.h>
#include <math.h>

#include "switch2_usb.h"
#include "switch2_store.h"
#include "puck_settings.h"
#include "switch2_gatt.h"
#include "switch2_memory.h"
#include "ns2_desc.h"
#include "ns2_replies.h"
#include "ns2_info.h"
#include "ns2_cal.h"
#include "ns2_motion.h"
#include "puck_input.h"
#include "switch_pro.h"
#include "switch_pro_usb.h"
#include "rf_link.h"
#include "puck_wake_timing.h"

#define NS2_EP_MPS	64

/* --- what the host did -------------------------------------------------- */

#define NS2_SEEN_VERSION	15
#define NS2_SETUP_SLOTS		6
#define NS2_ALT_SLOTS		4
#define NS2_BULK_SLOTS		12
#define NS2_BULK_KEEP		16
#define NS2_VREQ_SLOTS		4
#define NS2_FLASH_SLOTS		8
#define NS2_SEQ_SLOTS		80

struct ns2_seen {
	uint8_t version;
	uint8_t configured;		/* SET_CONFIGURATION, saturating */
	uint8_t n_setup;		/* requests routed to this class */
	uint8_t setup_slots;
	uint8_t setup[NS2_SETUP_SLOTS][8];
	uint8_t n_alt;			/* SET_INTERFACE */
	uint8_t alt_slots;
	uint8_t alt[NS2_ALT_SLOTS][2];	/* interface, alternate */
	uint8_t n_bulk;			/* vendor interface, bulk OUT */
	uint8_t bulk_slots;
	uint8_t bulk_len[NS2_BULK_SLOTS];
	uint8_t bulk_hdr[NS2_BULK_SLOTS][NS2_BULK_KEEP];
	uint8_t bulk_reply[NS2_BULK_SLOTS];	/* bytes answered, 0 = ignored */
	uint8_t bulk_rep[NS2_BULK_SLOTS][12];	/* the start of each answer */
	uint8_t features;		/* what 0x0C/0x04 last enabled */
	/* Flash reads, kept apart from the command ring: the console makes
	 * them early and they are where the stick calibration goes out.
	 */
	uint8_t n_flash;
	uint8_t flash_slots;
	struct {
		uint32_t addr;
		uint8_t want;		/* length the console asked for */
		uint8_t got;		/* length answered */
		uint8_t head[8];	/* start of the content */
	} flash[NS2_FLASH_SLOTS];
	uint8_t n_intr;			/* HID interface, interrupt OUT */
	uint8_t intr_len;
	uint8_t intr_hdr[8];
	/* the bus underneath, all saturating: a host that starts to
	 * enumerate and gives up looks nothing like one that never spoke
	 */
	uint8_t n_vbus;			/* VBUS appeared */
	uint8_t n_vbus_off;
	uint8_t n_reset;		/* bus reset, so enumeration began */
	uint8_t n_suspend;
	uint8_t n_resume;
	uint8_t n_error;
	uint8_t gave_up;		/* probation ran out and the identity was dropped */
	uint8_t n_in;			/* input reports sent, saturating */
	uint8_t n_in_err;
	uint8_t n_reply;		/* replies sent on bulk IN */
	uint8_t n_vreq;			/* vendor requests on endpoint 0 */
	uint8_t vreq[NS2_VREQ_SLOTS][8];
	/* Every command in the order it came, as command, subcommand and the
	 * first byte of its payload. The ring above keeps only the last
	 * twelve, which on this console is the pairing and not the startup.
	 */
	uint8_t n_seq;
	uint8_t seq[NS2_SEQ_SLOTS][3];
	/* The Joy-Con test, see g_jc: how many times the model switched, and
	 * the counters as they stood at the first switch, so what the console
	 * did after it is the difference. Each switch is in seq[] as EE/EE and
	 * the new model's report id, 08 or 09, while there is room.
	 */
	uint8_t switches;
	uint8_t sw_seq;
	uint8_t sw_reset;
	uint8_t sw_cfg;
	uint8_t sw_setup;
	uint8_t sw_alt;
	uint8_t sw_vreq;
	uint8_t sw_flash;
	uint16_t in_after;		/* input reports taken since the first */
};

static struct ns2_seen g_now = { .version = NS2_SEEN_VERSION };

/*
 * THE RIGHT JOY-CON. Set, every reply that names the model says right
 * Joy-Con 2, and the console turns on the mouse (features 0x37, not 0x27).
 * The report is the Joy-Con's 0x08.
 *
 * The console registers the model once per connection, so switching models
 * means reconnecting. See puck_usb_reattach().
 */
static bool g_jc;

static void ns2_mark_switch(uint8_t id);

void switch2_usb_set_jc(bool jc)
{
	if (jc != g_jc && g_now.configured) {
		ns2_mark_switch(jc ? 0x08 : 0x09);
	}
	g_jc = jc;
}

bool switch2_usb_jc(void)
{
	return g_jc;
}

#define NS2_SEQ_MARK	0xEE

static inline void bump(uint8_t *n)
{
	if (*n < 255) {
		(*n)++;
	}
}

/*
 * NEVER FROM THE USB PATH. A flash write blocks long enough that the console
 * gives up on its reply and retries. So the record is saved from the work
 * queue, a moment after the last change.
 */
static void ns2_save_fn(struct k_work *work)
{
	ARG_UNUSED(work);
	switch2_store_save_ns2(&g_now, sizeof(g_now));
}

static K_WORK_DELAYABLE_DEFINE(ns2_save_work, ns2_save_fn);

/*
 * Held for the whole of a Joy-Con pair boot, as the boot records are: a
 * save on a nearly full store erases a flash page, and the left Joy-Con
 * stalls while it does.
 */
static bool g_ns2_dirty;

static void ns2_save(void)
{
	if (puck_usb_is_dual()) {
		g_ns2_dirty = true;
	} else {
		k_work_reschedule(&ns2_save_work, K_MSEC(250));
	}
}

/* For the moments that cannot wait: the identity is about to be dropped,
 * or the puck is about to reboot.
 */
static void ns2_save_now(void)
{
	k_work_cancel_delayable(&ns2_save_work);
	g_ns2_dirty = false;
	switch2_store_save_ns2(&g_now, sizeof(g_now));
}

void switch2_usb_flush(void)
{
	if (g_ns2_dirty || k_work_delayable_is_pending(&ns2_save_work)) {
		ns2_save_now();
	}
	boot_record_flush();
}

/* The report switched to `id`: mark it, and keep the counters at the first. */
static void ns2_mark_switch(uint8_t id)
{
	if (!g_now.switches) {
		g_now.sw_seq = g_now.n_seq;
		g_now.sw_reset = g_now.n_reset;
		g_now.sw_cfg = g_now.configured;
		g_now.sw_setup = g_now.n_setup;
		g_now.sw_alt = g_now.n_alt;
		g_now.sw_vreq = g_now.n_vreq;
		g_now.sw_flash = g_now.n_flash;
		g_now.in_after = 0;
	}
	bump(&g_now.switches);
	if (g_now.n_seq < NS2_SEQ_SLOTS) {
		uint8_t *q = g_now.seq[g_now.n_seq++];

		q[0] = NS2_SEQ_MARK;
		q[1] = NS2_SEQ_MARK;
		q[2] = id;
	}
	ns2_save();
}

static bool seen_active(const struct ns2_seen *s)
{
	return s->version == NS2_SEEN_VERSION &&
	       (s->configured || s->n_setup || s->n_alt || s->n_bulk ||
		s->n_intr || s->n_reset || s->n_vbus || s->gave_up);
}

/*
 * A new cable means a new host, so the record that is stored becomes the
 * one before and this host starts with a clean one. Without this, carrying
 * the puck from a console back to a PC would leave the PC's requests where
 * the console's answer should be.
 */
static void ns2_rotate(void)
{
	/* Not on the stack: this runs on the system work queue when VBUS
	 * appears, whose stack is 1 KB, and the record is most of that.
	 */
	static struct ns2_seen old;

	if (switch2_store_load_ns2(&old, sizeof(old)) && seen_active(&old)) {
		switch2_store_save_ns2_prev(&old, sizeof(old));
	}

	memset(&g_now, 0, sizeof(g_now));
	g_now.version = NS2_SEEN_VERSION;
	ns2_save_now();
}

static void ns2_record_setup(const struct usb_setup_packet *setup)
{
	bump(&g_now.n_setup);
	if (g_now.setup_slots < NS2_SETUP_SLOTS) {
		memcpy(g_now.setup[g_now.setup_slots++], setup, 8);
		ns2_save();
	}
}

/*
 * THE WAY BACK IN. This identity has no console, so a host asks for the
 * bootloader with this signature in HID report 2, where a real one carries
 * amplitudes. See tools/bootsel.ps1.
 */
static const uint8_t NS2_BOOT_MAGIC[] = { 0x02, 'R', 'G', 'T', 'B', 'O', 'O', 'T' };
#define DFU_MAGIC_UF2_RESET	0x57

/*
 * And the way back to a puck that can talk. This identity has no console,
 * so a host that wants to read the record out asks for the Switch 1 Pro
 * Controller instead, which has one. Turn the identity back on from the
 * config page afterwards.
 */
static const uint8_t NS2_PRO1_MAGIC[] = { 0x02, 'R', 'G', 'T', 'P', 'R', 'O', '1' };

/*
 * And straight to the Steam dongle, one boot, for a puck whose controller
 * can no longer send the chord, such as one paired away to another puck.
 */
static const uint8_t NS2_DONGLE_MAGIC[] = { 0x02, 'R', 'G', 'T', 'D', 'N', 'G', 'L' };

static uint8_t g_poke_mode;

static void ns2_boot_fn(struct k_work *work)
{
	ARG_UNUSED(work);

	printk("usb: bootloader asked for over HID\n");
	switch2_usb_flush();
	nrf_power_gpregret_set(NRF_POWER, 0, DFU_MAGIC_UF2_RESET);
	NVIC_SystemReset();
}

static void ns2_mode_fn(struct k_work *work)
{
	ARG_UNUSED(work);

	printk("usb: asked over HID to come back as %s, one boot\n",
	       g_poke_mode == PUCK_USB_MODE_DONGLE ? "the Steam dongle"
						   : "a Pro Controller");
	switch2_store_save_usb_mode(g_poke_mode);
	switch2_usb_flush();
	k_sleep(K_MSEC(150));
	sys_reboot(SYS_REBOOT_COLD);
}

/* Not from the USB thread, so the report is acknowledged first. */
static K_WORK_DELAYABLE_DEFINE(ns2_boot, ns2_boot_fn);
static K_WORK_DELAYABLE_DEFINE(ns2_mode, ns2_mode_fn);

/*
 * RUMBLE: HID output report 0x02, the left motor at byte 1 and the right at
 * byte 0x11. Each is a header, 0x50 plus a sequence number, then five bytes
 * packing a high and a low band as 10-bit frequency and 10-bit amplitude:
 *
 *   [0] hf 0..7   [1] ha 0..5 << 2 | hf 8..9   [2] lf 0..3 << 4 | ha 6..9
 *   [3] la 0..1 << 6 | lf 4..9                  [4] la 2..9
 *
 * A motor's level is the louder band scaled to 16 bits for rf_link_rumble().
 * The console leaves the low band at 2 between effects, so that quiet counts
 * as off.
 */
static uint16_t ns2_motor_level(const uint8_t *b)
{
	uint16_t ha = ((b[1] >> 2) & 0x3F) | ((b[2] & 0x0F) << 6);
	uint16_t la = (b[3] >> 6) | (b[4] << 2);
	uint16_t amp = MAX(ha, la);

	return amp <= 2 ? 0 : (uint16_t)(amp << 6);
}

/* What the controller was last told, by any path below. The Joy-Con pair
 * sets each side from its own half, USB and BLE.
 */
static uint16_t g_rumble_l, g_rumble_r;
static K_MUTEX_DEFINE(g_rumble_lock);

static void ns2_rumble_side(int side, uint16_t level)
{
	uint16_t l, r;

	k_mutex_lock(&g_rumble_lock, K_FOREVER);
	l = side > 0 ? g_rumble_l : level;
	r = side < 0 ? g_rumble_r : level;
	/* the relay shares the poll, so only changes */
	if (l != g_rumble_l || r != g_rumble_r) {
		g_rumble_l = l;
		g_rumble_r = r;
		rf_link_rumble(0, l, r);
	}
	k_mutex_unlock(&g_rumble_lock);
}

static void ns2_rumble_set(uint16_t l, uint16_t r)
{
	k_mutex_lock(&g_rumble_lock, K_FOREVER);
	if (l != g_rumble_l || r != g_rumble_r) {
		g_rumble_l = l;
		g_rumble_r = r;
		rf_link_rumble(0, l, r);
	}
	k_mutex_unlock(&g_rumble_lock);
}

/* A Joy-Con's output report 0x01 carries its one motor where the Pro
 * Controller 2's 0x02 carries the left, so the right Joy-Con plays it on the
 * right.
 */
static void ns2_rumble(const uint8_t *data, size_t len)
{
	if (len >= 0x17 && data[0] == 0x02) {
		ns2_rumble_set(ns2_motor_level(&data[2]),
			       ns2_motor_level(&data[0x12]));
	} else if (len >= 7 && data[0] == 0x01 && g_jc) {
		ns2_rumble_side(1, ns2_motor_level(&data[2]));
	}
}

void switch2_usb_rumble_left(const uint8_t *data, size_t len)
{
	if (len >= 7) {
		ns2_rumble_side(-1, ns2_motor_level(&data[2]));
	}
}

/*
 * THE OTHER RUMBLE: 0x0A/0x02, "play vibration sample". The console's menus
 * play built-in effects by number instead of streaming report 0x02, and 00
 * stops one. Each is approximated as one level for a time.
 */
static void ns2_sample_stop_fn(struct k_work *work)
{
	ARG_UNUSED(work);
	ns2_rumble_set(0, 0);
}

static K_WORK_DELAYABLE_DEFINE(ns2_sample_stop, ns2_sample_stop_fn);

static void ns2_play_sample(uint8_t id)
{
	static const struct {
		uint16_t level;
		uint16_t ms;
	} fx[] = {
		[1] = { 16000, 1000 },	/* low buzz, about a second */
		[2] = { 12000, 600 },	/* the "search for controllers" tone */
		[3] = { 12000, 120 },	/* soft click-click, on connecting */
		[4] = { 12000, 500 },	/* rising beep-beep */
		[5] = { 20000, 150 },	/* 3, stronger */
		[6] = { 12000, 80 },	/* short beep */
		[7] = { 12000, 80 },	/* short, higher beep */
	};

	if (id == 0 || id >= ARRAY_SIZE(fx)) {
		k_work_cancel_delayable(&ns2_sample_stop);
		ns2_rumble_set(0, 0);
		return;
	}

	ns2_rumble_set(fx[id].level, fx[id].level);
	k_work_reschedule(&ns2_sample_stop, K_MSEC(fx[id].ms));
}

static void ns2_record_out(bool bulk, const uint8_t *data, size_t len)
{
	if (bulk) {
		/* A ring: the end of the conversation is where it stalls, so the
		 * newest commands are the ones worth keeping.
		 */
		unsigned s = g_now.n_bulk % NS2_BULK_SLOTS;

		bump(&g_now.n_bulk);
		if (g_now.bulk_slots < NS2_BULK_SLOTS) {
			g_now.bulk_slots++;
		}
		g_now.bulk_len[s] = (uint8_t)MIN(len, 255u);
		g_now.bulk_reply[s] = 0;
		memcpy(g_now.bulk_hdr[s], data, MIN(len, (size_t)NS2_BULK_KEEP));
		if (g_now.n_seq < NS2_SEQ_SLOTS && len >= 4) {
			uint8_t *q = g_now.seq[g_now.n_seq++];

			q[0] = data[0];
			q[1] = data[3];
			q[2] = len > 8 ? data[8] : 0;
		}
		ns2_save();
	} else {
		if (len >= sizeof(NS2_BOOT_MAGIC) &&
		    memcmp(data, NS2_BOOT_MAGIC, sizeof(NS2_BOOT_MAGIC)) == 0) {
			k_work_schedule(&ns2_boot, K_MSEC(50));
			return;
		}
		if (len >= sizeof(NS2_PRO1_MAGIC) &&
		    memcmp(data, NS2_PRO1_MAGIC, sizeof(NS2_PRO1_MAGIC)) == 0) {
			g_poke_mode = PUCK_USB_MODE_PRO1;
			k_work_schedule(&ns2_mode, K_MSEC(50));
			return;
		}
		if (len >= sizeof(NS2_DONGLE_MAGIC) &&
		    memcmp(data, NS2_DONGLE_MAGIC, sizeof(NS2_DONGLE_MAGIC)) == 0) {
			g_poke_mode = PUCK_USB_MODE_DONGLE;
			k_work_schedule(&ns2_mode, K_MSEC(50));
			return;
		}

		ns2_rumble(data, len);

		bump(&g_now.n_intr);
		if (g_now.n_intr == 1) {
			g_now.intr_len = (uint8_t)MIN(len, 255u);
			memcpy(g_now.intr_hdr, data, MIN(len, 8u));
			ns2_save();
		}
	}
}

void switch2_usb_bus_event(int type)
{
	uint8_t *c;

	switch (type) {
	case USBD_MSG_VBUS_READY:
		ns2_rotate();
		c = &g_now.n_vbus;
		break;
	case USBD_MSG_VBUS_REMOVED:
		c = &g_now.n_vbus_off;
		break;
	case USBD_MSG_RESET:
		c = &g_now.n_reset;
		break;
	case USBD_MSG_SUSPEND:
		c = &g_now.n_suspend;
		break;
	case USBD_MSG_RESUME:
		c = &g_now.n_resume;
		break;
	case USBD_MSG_UDC_ERROR:
	case USBD_MSG_STACK_ERROR:
		c = &g_now.n_error;
		break;
	default:
		return;
	}

	bump(c);
	/* only the first of each kind is written, since a host that keeps
	 * resetting would otherwise keep writing
	 */
	if (*c == 1) {
		ns2_save();
	}
}

/*
 * One line per printk, composed first. The console this is read on prints
 * radio traffic between lines, and a line built from a dozen printk calls
 * comes back shredded.
 */
static void hexcat(char *dst, size_t cap, const uint8_t *src, unsigned n)
{
	size_t at = strlen(dst);

	for (unsigned i = 0; i < n && at + 4 < cap; i++) {
		at += snprintk(dst + at, cap - at, " %02X", src[i]);
	}
}

static void ns2_print(const char *what, const struct ns2_seen *s)
{
	/* Not on the stack: the console thread has little of it, and the
	 * record this prints is itself a few hundred bytes.
	 */
	static char line[200];

	if (s->version != NS2_SEEN_VERSION) {
		printk("  %s: nothing recorded\n", what);
		return;
	}

	printk("  %s: cfg=%u vbus=%u/%u rst=%u sus=%u res=%u err=%u "
	       "setup=%u alt=%u bulk=%u reply=%u intr=%u in=%u inerr=%u "
	       "vreq=%u feat=0x%02X flash=%u%s\n",
	       what, s->configured, s->n_vbus, s->n_vbus_off, s->n_reset,
	       s->n_suspend, s->n_resume, s->n_error, s->n_setup, s->n_alt,
	       s->n_bulk, s->n_reply, s->n_intr, s->n_in, s->n_in_err,
	       s->n_vreq, s->features, s->n_flash,
	       s->gave_up ? " GAVE-UP" : "");

	for (unsigned i = 0; i < s->n_vreq && i < NS2_VREQ_SLOTS; i++) {
		const uint8_t *p = s->vreq[i];

		printk("      vendor 0x%02X 0x%02X  wValue 0x%04X  wLength %u\n",
		       p[0], p[1], p[2] | (p[3] << 8), p[6] | (p[7] << 8));
	}

	for (unsigned i = 0; i < s->setup_slots && i < NS2_SETUP_SLOTS; i++) {
		const uint8_t *p = s->setup[i];

		printk("      setup %02X %02X  wValue 0x%04X  wIndex 0x%04X  "
		       "wLength %u\n", p[0], p[1], p[2] | (p[3] << 8),
		       p[4] | (p[5] << 8), p[6] | (p[7] << 8));
	}

	for (unsigned i = 0; i < s->alt_slots && i < NS2_ALT_SLOTS; i++) {
		printk("      interface %u -> alternate %u\n", s->alt[i][0],
		       s->alt[i][1]);
	}

	for (unsigned i = 0; i < s->bulk_slots && i < NS2_BULK_SLOTS; i++) {
		snprintk(line, sizeof(line), "      in %3u |", s->bulk_len[i]);
		hexcat(line, sizeof(line), s->bulk_hdr[i], NS2_BULK_KEEP);
		strncat(line, "  out", sizeof(line) - strlen(line) - 1);
		snprintk(line + strlen(line), sizeof(line) - strlen(line),
			 " %3u |", s->bulk_reply[i]);
		hexcat(line, sizeof(line), s->bulk_rep[i], 12);
		printk("%s\n", line);
	}

	for (unsigned i = 0; i < s->flash_slots && i < NS2_FLASH_SLOTS; i++) {
		snprintk(line, sizeof(line), "      flash 0x%08X  asked %u  gave %u |",
			 (unsigned)s->flash[i].addr, s->flash[i].want,
			 s->flash[i].got);
		hexcat(line, sizeof(line), s->flash[i].head, 8);
		printk("%s\n", line);
	}

	for (unsigned i = 0; i < s->n_seq && i < NS2_SEQ_SLOTS; i += 8) {
		snprintk(line, sizeof(line), "      order %2u:", i + 1);
		for (unsigned j = i; j < i + 8 && j < s->n_seq; j++) {
			if (s->seq[j][0] == NS2_SEQ_MARK &&
			    s->seq[j][1] == NS2_SEQ_MARK) {
				snprintk(line + strlen(line),
					 sizeof(line) - strlen(line), " [->%02X]",
					 s->seq[j][2]);
				continue;
			}
			snprintk(line + strlen(line), sizeof(line) - strlen(line),
				 " %02X/%02X:%02X", s->seq[j][0], s->seq[j][1],
				 s->seq[j][2]);
		}
		printk("%s\n", line);
	}

	if (s->switches) {
		printk("      model switches=%u, since the first: commands=%u "
		       "rst=%u cfg=%u setup=%u alt=%u vreq=%u flash=%u in=%u%s\n",
		       s->switches, s->n_seq - s->sw_seq,
		       s->n_reset - s->sw_reset, s->configured - s->sw_cfg,
		       s->n_setup - s->sw_setup, s->n_alt - s->sw_alt,
		       s->n_vreq - s->sw_vreq, s->n_flash - s->sw_flash,
		       s->in_after,
		       s->n_seq >= NS2_SEQ_SLOTS ? "  (command log full)" : "");
	}

	if (s->n_intr) {
		snprintk(line, sizeof(line), "      HID out %u |", s->intr_len);
		hexcat(line, sizeof(line), s->intr_hdr, 8);
		printk("%s\n", line);
	}
}

/*
 * Probation ran out. Recorded before the reboot, so the next boot can say
 * whether a port that stayed quiet was one this ever ran on at all.
 */
void switch2_usb_gave_up(void)
{
	g_now.gave_up = 1;
	ns2_save_now();
}

bool switch2_usb_configured(void)
{
	return g_now.configured != 0;
}

/* Both stored sessions: the last host the identity met, and the one before
 * it. Read from another identity, where this class is not even registered,
 * so everything comes from the partition.
 */
void switch2_usb_dump(void)
{
	static struct ns2_seen s;

	printk("\n--- Pro Controller 2 identity ---\n");

	if (seen_active(&g_now)) {
		ns2_print("this boot", &g_now);
	}

	if (switch2_store_load_ns2(&s, sizeof(s))) {
		ns2_print("last host", &s);
	} else {
		printk("  last host: nothing recorded\n");
	}

	if (switch2_store_load_ns2_prev(&s, sizeof(s))) {
		ns2_print("the host before", &s);
	} else {
		printk("  the host before: nothing recorded\n");
	}

	/* What the console left in the calibration area at 0x1FC000, 16
	 * bytes a line. 128 bytes, the size ns2_ucal_load() reads.
	 */
	{
		static uint8_t cal[0x80];
		static char line[80];

		if (!switch2_store_load_ns2_cal(cal, sizeof(cal))) {
			printk("  user calibration: never written\n");
			return;
		}
		for (unsigned i = 0; i < sizeof(cal); i += 16) {
			snprintk(line, sizeof(line), "  cal 0x%06X |",
				 0x1FC000u + i);
			hexcat(line, sizeof(line), &cal[i], 16);
			printk("%s\n", line);
		}
	}
}

/* --- the vendor handshake on endpoint 0 ---------------------------------- */

/*
 * THE GATE. Straight after SET_CONFIGURATION a console asks the controller
 * who it is, with vendor requests on endpoint 0, and says nothing else
 * until they are answered:
 *
 *   C0 03, 64 bytes   identity: type, serial, vendor and product, colors
 *   C0 02, 16 bytes   state, ending in the controller's Bluetooth address
 *   40 04, wValue 0x0276, no data   acknowledged, meaning unknown
 *
 * Device-addressed vendor requests never reach a class, so they are answered
 * here. See reference/procon2/console_usb_session.txt.
 *
 * The serial and Bluetooth address are this puck's own, and the colors come
 * from the settings.
 */
#define NS2_ADDR_CONTROLLER_INFO	0x00013000UL
#define NS2_PID				0x2069

#define NS2_VREQ_IDENTITY	0x03
#define NS2_VREQ_STATE		0x02
#define NS2_VREQ_ACK		0x04

/* The right Joy-Con's answers, served for the g_jc test. See ns2_vreq_fill(). */
static uint8_t g_vreq_identity_jc[64];
static uint8_t g_vreq_state_jc[16];

static uint8_t g_vreq_identity[64] = {
	0x01, 0x00,
	/* serial, 14 bytes of ASCII, filled in at boot */
	'H', 'E', 'W', '0', '0', '0', '0', '0', '0', '0', '0', '0', '0', '0',
	0x00, 0x00,
	0x7E, 0x05, 0x69, 0x20,		/* 057E:2069, little endian */
	0x01, 0x06, 0x01,
	/* four color triples: body, buttons, and two more the console keeps */
	0x23, 0x23, 0x23, 0xA0, 0xA0, 0xA0, 0xE6, 0xE6, 0xE6, 0x32, 0x32, 0x32,
	0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
	0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
	0xFF, 0xFF, 0xFF,
};

static uint8_t g_vreq_state[16] = {
	/* the firmware version, from g_fw when it is sent */
	0x01, 0x01, 0x05, 0x00, 0x00, 0x00, 0x0C, 0x00, 0x00, 0x00,
	/* Bluetooth address, filled in at boot */
	0x9E, 0x2B, 0xAB, 0xAB, 0xA9, 0x3C,
};

/*
 * ONE IDENTITY, TOLD THE SAME WAY TWICE. The endpoint 0 reply and the flash
 * info block both carry a serial, a product id and the colors, and must
 * agree. Both come from the block, with the product id forced to the one
 * the descriptors claim. Serial at offset 2 (14 bytes), product id at 20,
 * colors at 25.
 */
/*
 * The flash a real Pro Controller 2 serves, stick calibration included.
 * The console reads these on startup and reads every raw axis through
 * them, so the Joy-Con blocks the BLE side holds left the sticks dead
 * while the buttons went on working.
 */
/*
 * The factory stick calibration: nine bytes at 0x130A8 and 0x130E8, inside
 * the 0x13080 and 0x130C0 blocks at offset 0x28, packed as three 12-bit
 * pairs. CENTER FIRST, then two ranges, unlike the Switch 1 left stick.
 *
 * The blocks go out as the real controller's, and our sticks are mapped into
 * its coordinates. A calibration of our own (center 2048, range 1800) left
 * the sticks dead on the console. NS2_STICK_REACH stays inside the smallest
 * range, so full deflection never overshoots.
 */
#define NS2_ADDR_CAL_PRIMARY	0x00013080UL
#define NS2_ADDR_CAL_SECONDARY	0x000130C0UL

#define NS2_STICK_REACH		1500

static const uint16_t NS2_STICK_CENTER[4] = {
	1962, 2198,		/* left X, Y, from 0x130A8 */
	2231, 2150,		/* right X, Y, from 0x130E8 */
};

static uint16_t ns2_axis(int16_t v, unsigned axis)
{
	int32_t c = NS2_STICK_CENTER[axis] +
		    ((int32_t)v * NS2_STICK_REACH) / 32768;

	return (uint16_t)CLAMP(c, 0, 4095);
}

/*
 * THE USER CALIBRATION AREA, 0x1FC000: motion at 0x00, the sticks at 0x40
 * and 0x60. The one part of flash the console writes, when it calibrates,
 * and reads back on every startup.
 *
 * Kept whole and persisted across replugs and reboots, and saved from the
 * work queue for the same reason as the record above.
 */
#define NS2_UCAL_ADDR	0x001FC000UL
#define NS2_UCAL_LEN	0x80

static uint8_t g_ucal[NS2_UCAL_LEN];

static void ns2_ucal_save_fn(struct k_work *work)
{
	ARG_UNUSED(work);
	switch2_store_save_ns2_cal(g_ucal, sizeof(g_ucal));
}

static K_WORK_DELAYABLE_DEFINE(ns2_ucal_save, ns2_ucal_save_fn);

static void ns2_ucal_load(void)
{
	if (!switch2_store_load_ns2_cal(g_ucal, sizeof(g_ucal))) {
		memset(g_ucal, 0xFF, sizeof(g_ucal));
	}
}

static bool ns2_in_ucal(uint32_t addr)
{
	return addr >= NS2_UCAL_ADDR && addr < NS2_UCAL_ADDR + NS2_UCAL_LEN;
}

/* Returns how many of `len` bytes were written, which is all of them unless
 * the write runs off the end of the area.
 */
static uint8_t ns2_ucal_write(uint32_t addr, const uint8_t *data, uint8_t len)
{
	uint8_t n;

	if (!ns2_in_ucal(addr)) {
		return 0;
	}
	n = (uint8_t)MIN((uint32_t)len, NS2_UCAL_ADDR + NS2_UCAL_LEN - addr);
	memcpy(&g_ucal[addr - NS2_UCAL_ADDR], data, n);
	k_work_reschedule(&ns2_ucal_save, K_MSEC(250));
	return n;
}

static uint8_t ns2_flash_read(uint32_t addr, uint8_t *out, uint8_t len)
{
	if (ns2_in_ucal(addr)) {
		uint8_t n = (uint8_t)MIN((uint32_t)len,
					 NS2_UCAL_ADDR + NS2_UCAL_LEN - addr);

		memcpy(out, &g_ucal[addr - NS2_UCAL_ADDR], n);
		return n;
	}

	/* For the g_jc test, the Joy-Con's pages are the BLE side's, which
	 * switch2_memory_build() serves when this finds nothing.
	 */
	if (g_jc) {
		return 0;
	}

	for (unsigned i = 0; i < ARRAY_SIZE(NS2_FLASH); i++) {
		uint8_t n;

		if (NS2_FLASH[i].addr != addr) {
			continue;
		}

		/* A real controller answers with the block, not with the length
		 * asked for: the console asks for 0x40 bytes at 0x13080 and the
		 * reply carries what is there.
		 */
		n = MIN(len, NS2_FLASH[i].len);
		memcpy(out, NS2_FLASH[i].data, n);

		return n;
	}

	return 0;
}

/* A right Joy-Con's info block gets the right one's colors. */
static void ns2_jc_colors(uint8_t *info, uint8_t len)
{
	if (len >= NS2_INFO_COLORS + 12) {
		memcpy(&info[NS2_INFO_COLORS], g_col.jc_r, 12);
	}
}

static void ns2_identity_block(uint8_t *info, uint8_t len)
{
	const uint8_t *addr = puck_addr();

	/* For the g_jc test, a right Joy-Con: the block the BLE side serves as one,
	 * whole, which a console has registered the puck with before.
	 */
	if (g_jc) {
		switch2_memory_build(NS2_ADDR_CONTROLLER_INFO, info, len);
		ns2_jc_colors(info, len);
		return;
	}

	/* A real Pro Controller 2's block, rather than the Joy-Con one the
	 * BLE side serves: the model bytes and the serial's prefix belong to
	 * the product the descriptors claim to be.
	 */
	memcpy(info, NS2_INFO_BLOCK, MIN(len, sizeof(NS2_INFO_BLOCK)));
	if (len > sizeof(NS2_INFO_BLOCK)) {
		memset(info + sizeof(NS2_INFO_BLOCK), 0xFF,
		       len - sizeof(NS2_INFO_BLOCK));
	}

	/*
	 * Only the TAIL of the serial is this puck's, so two of them on one
	 * console are not the same controller. The first six characters are
	 * left alone: a Nintendo serial carries the model in its prefix, and
	 * overwriting from the third character left 'HE' and ten digits,
	 * which names no product at all.
	 */
#define NS2_SERIAL_KEEP	6
	if (len >= NS2_INFO_SERIAL + 14) {
		for (unsigned i = 0; i < 14 - NS2_SERIAL_KEEP; i++) {
			uint8_t nib = (i & 1) ? (addr[5 - i / 2] & 0x0F)
					      : (addr[5 - i / 2] >> 4);

			info[NS2_INFO_SERIAL + NS2_SERIAL_KEEP + i] =
				'0' + (nib % 10);
		}
	}

	/*
	 * The Pro Controller 2's own four, body, buttons, highlight and grip,
	 * which ship as a real one's. The console draws the controller from
	 * them, and with highlight and grip set to the body color it drew one
	 * with no sticks on it.
	 */
	if (len >= NS2_INFO_COLORS + 12) {
		memcpy(&info[NS2_INFO_COLORS], g_col.pro2, 12);
	}
}

static void ns2_vreq_fill(void)
{
	uint8_t info[64];

	ns2_identity_block(info, sizeof(info));
	memcpy(&g_vreq_identity[2], &info[2], 14);	/* serial */
	memcpy(&g_vreq_identity[25], &info[25], 12);	/* the four colors */

	/* THE SAME ADDRESS THE PAIRING REPLY GIVES. In the capture the address
	 * here and the one SET_MAC answers with are the same six bytes, and
	 * they have to be: the console is identifying one controller. This used
	 * to report Zephyr's identity address while SET_MAC reported
	 * puck_addr(), so the console was told two different controllers.
	 */
	memcpy(&g_vreq_state[10], puck_addr(), 6);

	/* The same two answers as a right Joy-Con gives them, for g_jc:
	 * all of its block, product and model bytes included, and a
	 * Joy-Con's major version. The rest of the version is the setting's.
	 */
	switch2_memory_build(NS2_ADDR_CONTROLLER_INFO, g_vreq_identity_jc,
			     sizeof(g_vreq_identity_jc));
	ns2_jc_colors(g_vreq_identity_jc, sizeof(g_vreq_identity_jc));
	memcpy(g_vreq_state_jc, g_vreq_state, sizeof(g_vreq_state_jc));
	g_vreq_state_jc[0] = 0x02;
	g_vreq_state_jc[1] = 0x01;
	g_vreq_state_jc[2] = 0x04;
}

static int ns2_vreq_to_host(const struct usbd_context *const ctx,
			    const struct usb_setup_packet *const setup,
			    struct net_buf *const buf)
{
	const uint8_t *src;
	size_t len;

	ARG_UNUSED(ctx);

	switch (setup->bRequest) {
	case NS2_VREQ_IDENTITY:
		src = g_jc ? g_vreq_identity_jc : g_vreq_identity;
		len = sizeof(g_vreq_identity);
		break;
	case NS2_VREQ_STATE:
		/* It opens with the firmware version, so the setting's. */
		memcpy(g_vreq_state, g_fw.pro2, 3);
		memcpy(g_vreq_state_jc, g_fw.jc, 3);
		src = g_jc ? g_vreq_state_jc : g_vreq_state;
		len = sizeof(g_vreq_state);
		break;
	default:
		return -ENOTSUP;
	}

	bump(&g_now.n_vreq);
	if (g_now.n_vreq <= NS2_VREQ_SLOTS) {
		memcpy(g_now.vreq[g_now.n_vreq - 1], setup, 8);
		ns2_save();
	}

	net_buf_add_mem(buf, src, MIN(len, setup->wLength));
	return 0;
}

static int ns2_vreq_to_dev(const struct usbd_context *const ctx,
			   const struct usb_setup_packet *const setup,
			   const struct net_buf *const buf)
{
	ARG_UNUSED(ctx);
	ARG_UNUSED(buf);

	bump(&g_now.n_vreq);
	if (g_now.n_vreq <= NS2_VREQ_SLOTS) {
		memcpy(g_now.vreq[g_now.n_vreq - 1], setup, 8);
		ns2_save();
	}

	/* 40 04 0276 carries nothing and wants nothing back. */
	return 0;
}

USBD_VREQUEST_DEFINE(ns2_vreq_identity, NS2_VREQ_IDENTITY,
		     ns2_vreq_to_host, ns2_vreq_to_dev);
USBD_VREQUEST_DEFINE(ns2_vreq_state, NS2_VREQ_STATE,
		     ns2_vreq_to_host, ns2_vreq_to_dev);
USBD_VREQUEST_DEFINE(ns2_vreq_ack, NS2_VREQ_ACK,
		     ns2_vreq_to_host, ns2_vreq_to_dev);

int switch2_usb_register_vreqs(struct usbd_context *ctx)
{
	int err;

	ns2_vreq_fill();

	err = usbd_device_register_vreq(ctx, &ns2_vreq_identity);
	if (err) {
		return err;
	}
	err = usbd_device_register_vreq(ctx, &ns2_vreq_state);
	if (err) {
		return err;
	}
	return usbd_device_register_vreq(ctx, &ns2_vreq_ack);
}

/* --- descriptors -------------------------------------------------------- */

USBD_DESC_STRING_DEFINE(ns2_if_hid_str, "If_Hid", USBD_DUT_STRING_INTERFACE);
USBD_DESC_STRING_DEFINE(ns2_if_vendor_str, "Switch 2 Pro Controller",
			USBD_DUT_STRING_INTERFACE);

static struct usb_desc_header ns2_nil;

static const struct usb_desc_header *ns2_fs_desc[] = {
	NS2_DESC_LIST
	&ns2_nil,
};

/* Endpoint addresses as the stack assigned them. */
#define EP_ADDR(d)	((d)[2])

/*
 * THE DEVIATION, PAPERED OVER. The stack puts audio on endpoint 8, the
 * nRF52840's only isochronous pair, where a real controller uses 0x03 and
 * 0x83. Once the endpoints are configured the descriptors are patched back
 * to the real addresses. Only a host that selects alternate setting 1 would
 * notice, and neither Windows nor the console does.
 */
void switch2_usb_mask_iso(void)
{
	for (unsigned i = 0; i < NS2_DESC_COUNT; i++) {
		uint8_t *d = (uint8_t *)ns2_fs_desc[i];

		if (d[0] < 7 || d[1] != USB_DESC_ENDPOINT) {
			continue;
		}
		if ((d[3] & 0x03) != USB_EP_TYPE_ISO) {
			continue;
		}

		d[2] = (d[2] & 0x80) ? 0x83 : 0x03;
	}
}

/* --- the class ---------------------------------------------------------- */

#define NS2_ENABLED	0
#define NS2_BULK_BUSY	1
#define NS2_INTR_BUSY	2
#define NS2_IN_BUSY	3
#define NS2_BULKIN_BUSY	4

/*
 * How often input reports go out without fresh input, a real controller's
 * 4 ms. Fresh input from the Steam Controller sends one at once, see
 * switch2_usb_input_ready().
 */
#define NS2_IN_PERIOD_MS 4
/* In the fast RF loop each pass sends, so this only fills in for a stall */
#define NS2_IN_FAST_MS 12

struct ns2_data {
	atomic_t state;
	bool strings_added;
};

/* The class instance, for the work item that sends input reports. */
static struct usbd_class_data *g_c_data;
static void ns2_in_fn(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(ns2_in, ns2_in_fn);

static struct ns2_data ns2_data;

static int ns2_arm(struct usbd_class_data *const c_data, uint8_t ep, int busy_bit)
{
	struct ns2_data *data = usbd_class_get_private(c_data);
	struct net_buf *buf;
	int err;

	if (!atomic_test_bit(&data->state, NS2_ENABLED)) {
		return -EPERM;
	}
	if (atomic_test_and_set_bit(&data->state, busy_bit)) {
		return -EBUSY;
	}

	buf = usbd_ep_buf_alloc(c_data, ep, NS2_EP_MPS);
	if (buf == NULL) {
		atomic_clear_bit(&data->state, busy_bit);
		return -ENOMEM;
	}

	err = usbd_ep_enqueue(c_data, buf);
	if (err) {
		atomic_clear_bit(&data->state, busy_bit);
		net_buf_unref(buf);
	}
	return err;
}

/*
 * One input report as a console receives it, which is NOT the report the BLE
 * stream sends. From the capture, idle:
 *
 *   09 | 00 | 23 | 00 00 00 | B7 47 8C D4 48 86 | 30 00 00 ... 00
 *   id   seq  const  buttons   two sticks, 12 bits each   rest
 *
 * The template every report starts from, sticks at the captured rest.
 */
static const uint8_t NS2_REPORT_IDLE[64] = {
	0x09, 0x00, 0x23, 0x00, 0x00, 0x00,
	0xB7, 0x47, 0x8C, 0xD4, 0x48, 0x86, 0x30,
};

static uint8_t g_report_seq;

/*
 * What the console turned on with 0x0C/0x04. Two bits show in the
 * reports: bit 5 sets byte 12 to 0x38 where it was 0x30, and bit 2, the
 * IMU, adds the 30-byte motion block. The console turns on both at once.
 */
#define NS2_FEATURE_MOTION	0x20

static uint8_t g_features;

/*
 * The controller's state, in the shape report 0x09 wants.
 *
 * Buttons are switch_pro_buttons_grips() with the bits moved, so chords, HOME
 * and paddle targets behave the same in both identities.
 *
 *   byte 0   RStick Plus ZR R  X Y A B
 *   byte 1   LStick Minus ZL L  Up Left Right Down
 *   byte 2   .      .     .  C  GL GR Capture Home
 *
 * The sticks pack like the Switch 1 report, in ns2_axis() coordinates.
 */
static uint16_t jc_axis(int16_t v);

static void ns2_live_input(uint8_t *report)
{
	struct puck_input in;
	bool live = rf_link_slot_live(0) && puck_input_get(0, &in);
	uint32_t jc;
	uint16_t lx, ly, rx, ry;
	bool gl, gr;

	/* HOME is decided by a state machine that has to be ticked: a tap is a
	 * press that was released in time, a hold means something else. The
	 * Switch 1 identity ticks it from its own task, which does not run
	 * here, so without this HOME never fires in this identity.
	 */
	switch_pro_home_update(live ? &in : NULL);

	if (!live) {
		return;			/* nothing paired: the idle frame stands */
	}

	jc = switch_pro_buttons_grips(&in, &gl, &gr);
	if (g_jc) {
		/* The console read the Joy-Con's pages: centers of 2048 */
		lx = jc_axis(in.lx);
		ly = jc_axis(in.ly);
		rx = jc_axis(in.rx);
		ry = jc_axis(in.ry);
	} else {
		lx = ns2_axis(in.lx, 0);
		ly = ns2_axis(in.ly, 1);
		rx = ns2_axis(in.rx, 2);
		ry = ns2_axis(in.ry, 3);
		/* A touched pad stands in for its stick, where the thumb is. */
		if (g_cfg.pad_sticks && (in.buttons & TB_LPADT)) {
			lx = ns2_axis(in.lpx, 0);
			ly = ns2_axis(in.lpy, 1);
		}
		if (g_cfg.pad_sticks && (in.buttons & TB_RPADT)) {
			rx = ns2_axis(in.rpx, 2);
			ry = ns2_axis(in.rpy, 3);
		}
	}

	report[3] = (uint8_t)(
		((jc & JC_BTN_B) ? 0x01 : 0) |
		((jc & JC_BTN_A) ? 0x02 : 0) |
		((jc & JC_BTN_Y) ? 0x04 : 0) |
		((jc & JC_BTN_X) ? 0x08 : 0) |
		((jc & JC_BTN_R) ? 0x10 : 0) |
		((jc & JC_BTN_ZR) ? 0x20 : 0) |
		((jc & JC_BTN_PLUS) ? 0x40 : 0) |
		((jc & JC_BTN_RSTICK) ? 0x80 : 0));

	report[4] = (uint8_t)(
		((jc & JC_BTN_DOWN) ? 0x01 : 0) |
		((jc & JC_BTN_RIGHT) ? 0x02 : 0) |
		((jc & JC_BTN_LEFT) ? 0x04 : 0) |
		((jc & JC_BTN_UP) ? 0x08 : 0) |
		((jc & JC_BTN_L) ? 0x10 : 0) |
		((jc & JC_BTN_ZL) ? 0x20 : 0) |
		((jc & JC_BTN_MINUS) ? 0x40 : 0) |
		((jc & JC_BTN_LSTICK) ? 0x80 : 0));

	/* GL and GR are the Steam Controller's L4 and R4, the upper pair of
	 * back paddles, which sit where a Pro Controller 2's grip buttons do.
	 * C comes from whichever extra button is mapped to it.
	 */
	report[5] = (uint8_t)(
		((jc & JC_BTN_HOME) ? 0x01 : 0) |
		((jc & JC_BTN_CAPTURE) ? 0x02 : 0) |
		(gr ? 0x04 : 0) |
		(gl ? 0x08 : 0) |
		((jc & JC_BTN_C) ? 0x10 : 0));

	report[6] = (uint8_t)(lx & 0xFF);
	report[7] = (uint8_t)(((ly & 0x0F) << 4) | ((lx >> 8) & 0x0F));
	report[8] = (uint8_t)((ly >> 4) & 0xFF);
	report[9] = (uint8_t)(rx & 0xFF);
	report[10] = (uint8_t)(((ry & 0x0F) << 4) | ((rx >> 8) & 0x0F));
	report[11] = (uint8_t)((ry >> 4) & 0xFF);
}

/*
 * THE MOTION BLOCK, decoded from the 50,000 motion blocks in the Cynthion
 * capture. Undocumented anywhere else; the research notes call it an
 * unknown packed format. As a 240-bit little-endian number:
 *
 *   bits   0..11   a millisecond clock
 *   bits  12..14   milliseconds since the last report, 3 or 4 there
 *   bits  15..31   constant, 00 0C 00 in bytes 2..4
 *   bits  32..33   which component is left out, see ns2_put_quat()
 *   bit   34       zero
 *   bits  35..127  the orientation since the start, a unit quaternion as
 *                  three 31-bit ratios, 2^30 + r * 2^30, their low 6
 *                  bits zero
 *   bytes 16..19   accel X \  signed, 1 g = 2^28: a +/-8 g reading
 *   bytes 20..23   accel Y  | (4096 per g) shifted up by 16
 *   bytes 24..27   accel Z /
 *   bytes 28..29   slow and constant, kept from the captured still frame
 *
 * Checked over all 50,000, gravity holds still only when they are read as an
 * orientation. The left-out component never changes there. Its place was
 * found on a console, and the ratios in a Bluetooth capture where it does.
 *
 * AXES. The Steam Controller's own, right-handed.
 */
#define NS2_FEATURE_IMU		0x04

static void ns2_put_bits(uint8_t *m, unsigned lsb, unsigned width,
			 uint32_t v)
{
	for (unsigned i = 0; i < width; i++) {
		unsigned b = lsb + i;

		if ((v >> i) & 1u) {
			m[b / 8] |= (uint8_t)(1u << (b % 8));
		} else {
			m[b / 8] &= (uint8_t)~(1u << (b % 8));
		}
	}
}

/* Orientations kept to play back from */
#define NS2_HIST	8

/*
 * A stream's running state. One stream today, the USB reports; the pair's
 * BLE left Joy-Con builds its own packed motion (switch2_gatt.c).
 */
struct ns2_imu {
	uint32_t last_ms;
	uint32_t seq;		/* puck_input_imu_since() position */
	uint32_t last_ts;	/* the controller's clock at the last sample, 0 none */
	float q[4];		/* orientation since the start, w x y z */
	struct {
		uint32_t ts;
		float q[4];
	} hist[NS2_HIST];	/* the newest at n - 1 */
	uint32_t n;		/* how many so far, 0 none */
	int32_t off;		/* our clock less the controller's, us */
	uint8_t omit;		/* the component left out of the last report */
};

static struct ns2_imu g_imu_usb = {
	.q = { 1.0f },
};

/* Raw gyro counts per rad/s, measured against gravity */
#define NS2_GYRO_PER_RAD	820.0f

/* The controller's sample period, in its clock's us */
#define NS2_SAMPLE_US	4000u
#define NS2_SPAN_MAX_US	200000u

/* How far behind the samples play, enough to cover a lost one */
#define NS2_LAG_FAST_US	8000
#define NS2_LAG_US	18000

static void ns2_normalize(float q[4])
{
	float n = sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);

	for (int i = 0; i < 4; i++) {
		q[i] /= n;
	}
}

void switch2_motion_turn(float q[4], const struct puck_imu *p,
			 uint32_t span_us, const uint8_t gain[3])
{
	const float t = (float)span_us / 1e6f / NS2_GYRO_PER_RAD / 10.0f / 2.0f;
	const float x = p->gx * gain[0] * t;
	const float y = p->gy * gain[1] * t;
	const float z = p->gz * gain[2] * t;
	const float half = sqrtf(x * x + y * y + z * z);
	const float s = half > 1e-6f ? sinf(half) / half : 1.0f;
	const float d[4] = { cosf(half), x * s, y * s, z * s };
	const float a[4] = { q[0], q[1], q[2], q[3] };

	q[0] = a[0] * d[0] - a[1] * d[1] - a[2] * d[2] - a[3] * d[3];
	q[1] = a[0] * d[1] + a[1] * d[0] + a[2] * d[3] - a[3] * d[2];
	q[2] = a[0] * d[2] - a[1] * d[3] + a[2] * d[0] + a[3] * d[1];
	q[3] = a[0] * d[3] + a[1] * d[2] - a[2] * d[1] + a[3] * d[0];
	ns2_normalize(q);
}

static uint32_t ns2_now_us(void)
{
	return (uint32_t)k_ticks_to_us_floor64(k_uptime_ticks());
}

/* Keep the orientation at a sample, and follow the controller's clock by
 * the samples that arrive soonest.
 */
static void ns2_keep(struct ns2_imu *st, uint32_t ts, uint32_t now_us)
{
	int32_t off = (int32_t)(now_us - ts);
	int32_t late = (int32_t)((uint32_t)off - (uint32_t)st->off);

	if (st->n == 0 || late < 0 || late > (int32_t)NS2_SPAN_MAX_US) {
		st->off = off;
	} else {
		st->off = (int32_t)((uint32_t)st->off + (uint32_t)(late / 64));
	}
	st->hist[st->n % NS2_HIST].ts = ts;
	memcpy(st->hist[st->n % NS2_HIST].q, st->q, sizeof(st->q));
	st->n++;
}

/* The orientation a little while ago, between the two samples around it.
 * Samples come unevenly and reports do not line up with them.
 */
static void ns2_play(const struct ns2_imu *st, uint32_t now_us, float out[4])
{
	uint32_t at = now_us - (uint32_t)st->off -
		      (rf_link_fast() ? NS2_LAG_FAST_US : NS2_LAG_US);
	uint32_t kept = MIN(st->n, NS2_HIST);

	memcpy(out, st->q, sizeof(st->q));
	for (uint32_t k = 1; k <= kept; k++) {
		uint32_t i = (st->n - k) % NS2_HIST;
		int32_t past = (int32_t)(at - st->hist[i].ts);
		const float *a = st->hist[i].q;
		float b[4], f, dot = 0.0f;

		if (past < 0) {
			memcpy(out, a, sizeof(st->q));
			continue;
		}
		if (k == 1) {
			return;
		}
		uint32_t next = (i + 1) % NS2_HIST;

		memcpy(b, st->hist[next].q, sizeof(b));
		f = (float)past / (float)(st->hist[next].ts - st->hist[i].ts);
		for (int c = 0; c < 4; c++) {
			dot += a[c] * b[c];
		}
		for (int c = 0; c < 4; c++) {
			out[c] = a[c] * (1.0f - f) +
				 (dot < 0.0f ? -b[c] : b[c]) * f;
		}
		ns2_normalize(out);
		return;
	}
}

/* The largest component is left out and the next three follow it in order,
 * wrapping round, each divided by it. They reach 1 just as another becomes
 * the largest.
 */
static void ns2_put_quat(uint8_t *m, const float q[4], uint8_t *omit)
{
	unsigned o = *omit;

	for (unsigned i = 0; i < 4; i++) {
		if (fabsf(q[i]) > fabsf(q[o])) {
			o = i;
		}
	}
	*omit = (uint8_t)o;
	ns2_put_bits(m, 32, 2, o);
	for (unsigned k = 0; k < 3; k++) {
		float r = q[(o + 1 + k) & 3] / q[o];
		int32_t v = (int32_t)(r * 16777216.0f) + (1 << 24);

		ns2_put_bits(m, 35 + 31 * k, 31,
			     (uint32_t)CLAMP(v, 0, (1 << 25) - 1) << 6);
	}
}

/* mouse_pose: lying on the rail side and still, the Joy-Con's mouse mode. */
static void ns2_motion(uint8_t *m, bool mouse_pose, struct ns2_imu *st)
{
	struct puck_input in;
	struct puck_imu s[PUCK_IMU_HIST];
	uint32_t now = k_uptime_get_32();
	uint32_t dt = st->last_ms ? now - st->last_ms : NS2_IN_PERIOD_MS;
	int32_t a[3] = { 0, 0, 4096 };	/* flat and still when nothing is paired */
	int n = puck_input_imu_since(0, &st->seq, s, PUCK_IMU_HIST);
	uint32_t now_us = ns2_now_us();
	float out[4];

	/* The count field is three bits */
	st->last_ms = now;
	dt = CLAMP(dt, 1u, 7u);

	memcpy(m, NS2_MOTION[0], NS2_MOTION_LEN);

	if (mouse_pose) {
		a[0] = 4096;
		a[2] = 0;
		if (n) {
			st->last_ts = s[n - 1].ts;	/* none of it counts */
		}
		st->n = 0;
	} else if (rf_link_slot_live(0) && puck_input_get(0, &in)) {
		/* In the Joy-Con pair both halves move with the controller, as
		 * a pair in a grip does. Games aim with the right one.
		 */
		a[0] = in.ax / 4;
		a[1] = in.ay / 4;
		a[2] = in.az / 4;

		/* Each sample covers the time since the last, which makes up
		 * for lost ones.
		 */
		for (int i = 0; i < n; i++) {
			uint32_t span = s[i].ts - st->last_ts;

			if (!st->last_ts || span == 0 || span > NS2_SPAN_MAX_US) {
				span = NS2_SAMPLE_US;
				st->n = 0;
			}
			st->last_ts = s[i].ts ? s[i].ts : 1;
			switch2_motion_turn(st->q, &s[i], span, g_cfg.gyro_gain);
			ns2_keep(st, s[i].ts, now_us);
		}
	} else {
		st->last_ts = 0;
		st->n = 0;
	}
	ns2_play(st, now_us, out);

	ns2_put_bits(m, 0, 12, now);
	ns2_put_bits(m, 12, 3, dt);
	ns2_put_quat(m, out, &st->omit);
	sys_put_le32((uint32_t)(a[0] * 65536), &m[16]);
	sys_put_le32((uint32_t)(a[1] * 65536), &m[20]);
	sys_put_le32((uint32_t)(a[2] * 65536), &m[24]);
}

/*
 * ns2_motion()'s frame turned about X by the 10.2 degrees the Steam
 * Controller rests at on a desk, so the console's motion calibration sees
 * a flat Joy-Con and starts. The cos and sin, in Q15.
 */
#define REST_COS 32246
#define REST_SIN 5826

static int32_t rest_y(int32_t y, int32_t z)
{
	return (y * REST_COS + z * REST_SIN) >> 15;
}

static int32_t rest_z(int32_t y, int32_t z)
{
	return (z * REST_COS - y * REST_SIN) >> 15;
}

bool switch2_motion_left_samples(int16_t a[3][3], int16_t g[3][3])
{
	struct puck_imu s[3];

	if (!rf_link_slot_live(0) || puck_input_imu_recent(0, s, 3) < 3) {
		return false;
	}
	for (int i = 0; i < 3; i++) {
		const struct puck_imu *p = &s[2 - i];	/* oldest first */

		a[i][0] = (int16_t)(p->ax / 4);
		a[i][1] = (int16_t)(rest_y(p->ay, p->az) / 4);
		a[i][2] = (int16_t)(rest_z(p->ay, p->az) / 4);
		g[i][0] = p->gx;
		g[i][1] = (int16_t)rest_y(p->gy, p->gz);
		g[i][2] = (int16_t)rest_z(p->gy, p->gz);
	}
	return true;
}

/*
 * A RIGHT JOY-CON'S REPORT 0x08.
 *
 *   [1] counter  [2] power  [3] Stick Plus ZR R X Y A B  [4] SL SR . C . . . Home
 *   [5] 0x07  [6..8] stick  [9] flags  [10..13] mouse X, Y  [14] surface
 *   [15] NFC  [16] motion length  [17..] motion
 *
 * RB and RT are R and ZR, LB and LT are SL and SR, Capture is C. The left
 * trackpad drives the stick (the scroll wheel in mouse mode), and the right
 * trackpad is the mouse, its clicks ZR and R.
 *
 * PUT DOWN AND PICKED UP. While the right pad is in use the report says the
 * Joy-Con is on a surface (15 to 35), and otherwise lifted (0xFF). Always
 * on a surface, Star Fox never saw it put down again after a pose change.
 *
 * In use means touched or lifted under JC_MOUSE_TAIL_MS ago, so flicks and
 * clicks between swipes land. A thumb on the right stick ends it at once.
 */
#define JC_MOUSE_TAIL_MS	1500

static uint16_t jc_axis(int16_t v)
{
	int32_t c = 2048 + ((int32_t)v * NS2_STICK_REACH) / 32768;

	return (uint16_t)CLAMP(c, 0, 4095);
}

/* The live test is building a pair's report outside a pair boot */
static bool g_preview_pair;

static void jc_build_report(uint8_t *report, bool pose)
{
	struct puck_input in;
	bool live = rf_link_slot_live(0) && puck_input_get(0, &in);
	uint16_t x = 2048, y = 2048;

	memset(report, 0, 64);
	report[0] = 0x08;
	report[1] = g_report_seq++;
	report[2] = 0x23;		/* on USB power, as the Pro reports */
	report[5] = 0x07;
	report[9] = (g_features & NS2_FEATURE_MOTION) ? 0x38 : 0x30;
	report[14] = 0xFF;		/* the mouse, lifted: nothing paired */

	switch_pro_home_update(live ? &in : NULL);

	if (live) {
		uint32_t jc = switch_pro_buttons(&in);
		int dx, dy;
		uint8_t clicks;

		report[3] = (uint8_t)(
			((jc & JC_BTN_B) ? 0x01 : 0) |
			((jc & JC_BTN_A) ? 0x02 : 0) |
			((jc & JC_BTN_Y) ? 0x04 : 0) |
			((jc & JC_BTN_X) ? 0x08 : 0) |
			((jc & JC_BTN_R) ? 0x10 : 0) |
			((jc & JC_BTN_ZR) ? 0x20 : 0) |
			((jc & JC_BTN_PLUS) ? 0x40 : 0) |
			((jc & JC_BTN_RSTICK) ? 0x80 : 0));
		report[4] = (uint8_t)(((jc & JC_BTN_HOME) ? 0x01 : 0) |
				      ((jc & JC_BTN_C) ? 0x10 : 0));
		/* Alone, the right Joy-Con borrows LB, LT and Capture for SL,
		 * SR and C. In the dual test's pair they are the left one's.
		 */
		if (!puck_usb_is_dual() && !g_preview_pair) {
			report[4] |= (uint8_t)(
				((jc & JC_BTN_CAPTURE) ? 0x10 : 0) |
				((jc & JC_BTN_ZL) ? 0x40 : 0) |	/* SR */
				((jc & JC_BTN_L) ? 0x80 : 0));	/* SL */
		}

		if (in.buttons & TB_LPADT) {
			x = jc_axis(in.lpx);
			y = jc_axis(in.lpy);
		} else {
			x = jc_axis(in.rx);
			y = jc_axis(in.ry);
		}

		clicks = switch_pro_mouse_step(&dx, &dy);
		sys_put_le16((uint16_t)(int16_t)dx, &report[10]);
		sys_put_le16((uint16_t)(int16_t)dy, &report[12]);
		report[14] = pose ? 0x14 : 0xFF;	/* on a surface, or lifted */
		if (clicks & 0x01) {
			report[3] |= 0x20;	/* ZR */
		}
		if (clicks & 0x02) {
			report[3] |= 0x10;	/* R */
		}
	}

	report[6] = (uint8_t)(x & 0xFF);
	report[7] = (uint8_t)(((y & 0x0F) << 4) | ((x >> 8) & 0x0F));
	report[8] = (uint8_t)((y >> 4) & 0xFF);

	if (g_features & NS2_FEATURE_IMU) {
		report[16] = NS2_MOTION_LEN;
		ns2_motion(&report[17], pose, &g_imu_usb);
	}
}

/* For the g_jc test: whether the right trackpad is in use, see above. */
static bool jc_mousing(void)
{
	static uint32_t last_touch;
	struct puck_input in;
	uint32_t now = k_uptime_get_32();

	if (rf_link_slot_live(0) && puck_input_get(0, &in)) {
		if (in.buttons & TB_RPADT) {
			last_touch = now;
			return true;
		}
		if (in.buttons & TB_RSTICKT) {
			last_touch = 0;		/* picked up */
			return false;
		}
	}
	return last_touch && now - last_touch < JC_MOUSE_TAIL_MS;
}

/* The wake test's unlock over USB, a report counted as about 30 ms */
#define UNLOCK_TICK_MS 30

static uint32_t g_unlock_at;	/* uptime of the first press, 0 for none */

uint32_t switch2_usb_unlock_ms(void)
{
	return (g_cfg.unlock_delay +
		g_cfg.unlock_presses * (g_cfg.unlock_down + g_cfg.unlock_up) +
		g_cfg.unlock_settle) * UNLOCK_TICK_MS;
}

void switch2_usb_unlock_start_in(uint32_t delay_ms)
{
	uint32_t at = k_uptime_get_32() + delay_ms;

	g_unlock_at = at ? at : 1;
	boot_record_event(BOOT_EV_USB_UNLOCK);
	printk("usb: unlock over USB, %u presses of B after %u ms\n",
	       g_cfg.unlock_presses, delay_ms);
}

void switch2_usb_unlock_start(void)
{
	switch2_usb_unlock_start_in(g_cfg.unlock_delay * UNLOCK_TICK_MS);
}

bool switch2_usb_unlock_b(void)
{
	uint32_t now = k_uptime_get_32();
	uint32_t period = (g_cfg.unlock_down + g_cfg.unlock_up) * UNLOCK_TICK_MS;
	uint32_t t;

	if (!g_unlock_at || (int32_t)(now - g_unlock_at) < 0) {
		return false;
	}
	t = now - g_unlock_at;
	if (t >= period * g_cfg.unlock_presses) {
		g_unlock_at = 0;
		printk("usb: unlock presses done\n");
		return false;
	}
	return t % period < g_cfg.unlock_down * UNLOCK_TICK_MS;
}

static void ns2_build_report_body(uint8_t *report);

/* B is byte 3 bit 0 in the Pro Controller 2's report and the Joy-Con's. */
static void ns2_build_report(uint8_t *report)
{
	ns2_build_report_body(report);
	if (switch2_usb_unlock_b()) {
		report[3] |= 0x01;
	}
}

static void ns2_build_report_body(uint8_t *report)
{
	/*
	 * As the right Joy-Con, its own 0x08 while the right pad is in use,
	 * and otherwise the Pro Controller 2's 0x09, which has room for the
	 * whole controller.
	 */
	if (g_jc && jc_mousing()) {
		jc_build_report(report, true);
		return;
	}

	/* The dual test: a plain right Joy-Con, R and ZR on the shoulder
	 * beat, everything else at rest. The first press is in the boot
	 * record.
	 */
	/* With the Steam Controller live, the dual test plays: the right
	 * Joy-Con's own report, the mouse while the right pad is in use. The
	 * left half's buttons and stick go over BLE, as a real pair's do.
	 */
	if (puck_usb_is_dual() && rf_link_slot_live(0)) {
		jc_build_report(report, jc_mousing());
		return;
	}

	/* No controller: the right Joy-Con at rest. */
	if (puck_usb_is_dual()) {
		jc_build_report(report, false);
		return;
	}

	memcpy(report, NS2_REPORT_IDLE, 64);
	report[1] = g_report_seq++;
	ns2_live_input(report);

	if (g_features & NS2_FEATURE_MOTION) {
		report[12] = 0x38;
	}
	if (g_features & NS2_FEATURE_IMU) {
		report[15] = NS2_MOTION_LEN;
		ns2_motion(&report[NS2_MOTION_AT], false, &g_imu_usb);
	}
}

void switch2_usb_preview(bool pair, uint8_t *report)
{
	g_features = NS2_FEATURE_MOTION | NS2_FEATURE_IMU;
	g_preview_pair = pair;
	if (pair) {
		jc_build_report(report, jc_mousing());
	} else {
		ns2_build_report_body(report);
	}
	g_preview_pair = false;
}

/*
 * ANSWERING THE CONSOLE. Commands arrive on the bulk OUT endpoint as
 * [cmd][0x91][transport][subcmd][..][len], the same framing the BLE side
 * answers, and replies go back on bulk IN as
 * [cmd][0x01][00][subcmd][00][F8][00][00] then payload.
 *
 * The console retries anything left unanswered. Replies are a real
 * controller's (reference/procon2), and unknown commands get the bare
 * acknowledgement most captured replies are.
 */
#define NS2_CMD_MEMORY		0x02
#define NS2_CMD_INIT		0x03
#define NS2_CMD_PAIR		0x15
#define NS2_SUB_MEMORY_READ	0x04
#define NS2_SUB_MEMORY_ERASE	0x03
#define NS2_SUB_MEMORY_WRITE	0x05
#define NS2_SUB_INIT_USB	0x0D

static void ns2_send_bulk(struct usbd_class_data *c_data,
			  const uint8_t *data, size_t len);

/*
 * A CONTROLLER UPDATE the console finished sending. The image is encrypted
 * and names no version, so the puck steps past it instead: the next major
 * version, saved, then a restart as a real controller does after updating.
 * The console reads the new version when it reconnects.
 */
static void ns2_updated_fn(struct k_work *work)
{
	uint8_t *v = g_jc ? g_fw.jc : g_fw.pro2;

	ARG_UNUSED(work);
	if (v[0] < 255) {
		v[0]++;
		v[1] = 0;
		v[2] = 0;
	}
	printk("ns2: update received, reporting %u.%u.%u from now on\n",
	       v[0], v[1], v[2]);
	(void)puck_settings_save();
	switch2_usb_flush();
	k_sleep(K_MSEC(100));
	sys_reboot(SYS_REBOOT_COLD);
}
static K_WORK_DELAYABLE_DEFINE(ns2_updated, ns2_updated_fn);

static size_t ns2_reply(const uint8_t *cmd, size_t cmd_len, uint8_t *out)
{
	uint8_t c = cmd[0], sub = cmd[3];
	size_t n;

	/* the header every reply carries */
	out[0] = c;
	out[1] = 0x01;
	out[2] = 0x00;
	out[3] = sub;
	out[4] = 0x00;
	out[5] = 0xF8;
	out[6] = 0x00;
	out[7] = 0x00;
	n = 8;

	/* 0D/07 ends an update. Restart once the acknowledgement is out. */
	if (c == 0x0D && sub == 0x07) {
		k_work_reschedule(&ns2_updated, K_MSEC(300));
	}

	if (c == NS2_CMD_INIT && sub == NS2_SUB_INIT_USB) {
		/* 03 01 00 0D 00 F8 00 00 01 00 00 00 */
		out[n++] = 0x01;
		out[n++] = 0x00;
		out[n++] = 0x00;
		out[n++] = 0x00;
		return n;
	}

	/*
	 * 18/01 is the one command a real controller answers with status 00
	 * on the console's cable, and no payload: "18 00 00 01 00 F8 00 00".
	 * Answered 01 like everything else, the console went on to turn
	 * 03/0C off and on and run the whole pairing again, where after the
	 * real controller's answer it went straight to rumble.
	 */
	if (c == 0x18 && sub == 0x01) {
		out[1] = 0x00;
		return n;
	}

	if (c == 0x07 && sub == 0x01) {
		out[n++] = 0x00;
		return n;
	}

	if (c == 0x16 && sub == 0x01) {
		memset(&out[n], 0, 24);
		return n + 24;
	}

	/* Feature select: the payload's first byte is the feature mask, and
	 * bit 5 is the one that changes the input reports.
	 */
	if (c == 0x0C && sub == 0x04 && cmd_len >= 9) {
		g_features = cmd[8];
	}

	/*
	 * Flash reads, which is where the console gets the stick calibration
	 * it reads every raw axis through. The request carries the length at
	 * offset 8 and the address at 12.
	 */
	if (c == NS2_CMD_MEMORY && sub == NS2_SUB_MEMORY_READ && cmd_len >= 16) {
		uint32_t addr = sys_get_le32(&cmd[12]);
		uint8_t content[64];
		uint8_t want = MIN(cmd[8], (uint8_t)sizeof(content));
		uint8_t got;

		memset(content, 0xFF, sizeof(content));

		if (addr == NS2_ADDR_CONTROLLER_INFO) {
			ns2_identity_block(content, want);
		} else {
			got = ns2_flash_read(addr, content, want);
			if (got) {
				want = got;
			} else {
				switch2_memory_build(addr, content, want);
			}
		}

		bump(&g_now.n_flash);
		if (g_now.flash_slots < NS2_FLASH_SLOTS) {
			unsigned f = g_now.flash_slots++;

			g_now.flash[f].addr = addr;
			g_now.flash[f].want = MIN(cmd[8], (uint8_t)sizeof(content));
			g_now.flash[f].got = want;
			memcpy(g_now.flash[f].head, content, 8);
			ns2_save();
		}

		out[n++] = want;
		out[n++] = 0x00;
		out[n++] = 0x00;
		out[n++] = 0x00;
		sys_put_le32(addr, &out[n]);
		n += 4;
		memcpy(&out[n], content, want);
		return n + want;
	}

	/*
	 * Flash writes: length at 8, address at 12, the data from 16, and the
	 * answer is four zeros and the address. Only the calibration area is
	 * kept; anything else is acknowledged and dropped, since the console
	 * has never been seen writing anywhere else.
	 */
	if (c == NS2_CMD_MEMORY && sub == NS2_SUB_MEMORY_WRITE && cmd_len >= 16) {
		uint32_t addr = sys_get_le32(&cmd[12]);
		uint8_t len = (uint8_t)MIN((size_t)cmd[8], cmd_len - 16);

		ns2_ucal_write(addr, &cmd[16], len);
		memset(&out[n], 0, 4);
		sys_put_le32(addr, &out[n + 4]);
		return n + 8;
	}

	/* A sector erase, which for the calibration area means all of it. */
	if (c == NS2_CMD_MEMORY && sub == NS2_SUB_MEMORY_ERASE && cmd_len >= 16) {
		uint32_t addr = sys_get_le32(&cmd[12]);

		if ((addr & ~0xFFFUL) == NS2_UCAL_ADDR) {
			memset(g_ucal, 0xFF, sizeof(g_ucal));
			k_work_reschedule(&ns2_ucal_save, K_MSEC(250));
		}
		memset(&out[n], 0, 4);
		return n + 4;
	}

	/* Battery: voltage in mV, then charge status and flags. */
	if (c == 0x0B && sub == 0x03) {
		out[n++] = 0xA5;
		out[n++] = 0x0E;
		out[n++] = 0x00;
		out[n++] = 0x00;
		return n;
	}

	if (c == 0x0B && sub == 0x04) {
		out[n++] = 0x34;
		out[n++] = 0x00;
		out[n++] = 0x83;
		out[n++] = 0x00;
		return n;
	}

	if (c == NS2_CMD_PAIR) {
		/* the ceremony the BLE side already runs, same answers */
		size_t got = switch2_pair_reply(sub, &cmd[8],
						cmd_len > 8 ? cmd_len - 8 : 0,
						&out[n]);

		return n + got;
	}

	if (c == 0x0A && sub == 0x02 && cmd_len >= 9) {
		ns2_play_sample(cmd[8]);
	}

	/*
	 * For g_jc, THE ANSWERS THAT NAME THE MODEL are a right Joy-Con's, as
	 * the BLE side measured them from a real one: firmware info carries
	 * the model at byte 3 (01 a right Joy-Con, where a Pro Controller 2
	 * says 02), and 11/03 differs in its values.
	 */
	if (g_jc) {
		static const uint8_t jc_10_01[] = {
			0x02, 0x01, 0x04, 0x01, 0x0C, 0x00,
			0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
		};
		static const uint8_t jc_11_01[] = { 0x01, 0x00, 0x00, 0x00 };
		static const uint8_t jc_11_03[] = {
			0x01, 0x20, 0x03, 0x00, 0x00, 0x0A, 0xE8, 0x1C, 0x3B,
			0x79, 0x7D, 0x8B, 0x3A, 0x0A, 0xE8, 0x9C, 0x42, 0x58,
			0xA0, 0x0B, 0x42, 0x0A, 0xE8, 0x9C, 0x41, 0x58, 0xA0,
			0x0B, 0x41,
		};
		static const uint8_t jc_13_01[] = { 0x01, 0x00, 0x00, 0x00 };
		const uint8_t *body = NULL;
		size_t len = 0;

		if (c == 0x10 && sub == 0x01) {
			body = jc_10_01;
			len = sizeof(jc_10_01);
		} else if (c == 0x11 && sub == 0x01) {
			body = jc_11_01;
			len = sizeof(jc_11_01);
		} else if (c == 0x11 && sub == 0x03) {
			body = jc_11_03;
			len = sizeof(jc_11_03);
		} else if (c == 0x13 && sub == 0x01) {
			body = jc_13_01;
			len = sizeof(jc_13_01);
		}
		if (body != NULL) {
			memcpy(&out[n], body, len);
			if (c == 0x10 && sub == 0x01) {
				memcpy(&out[n], g_fw.jc, 3);
			}
			return n + len;
		}
	}

	/* Whatever a real controller answered, from the research notes. */
	for (unsigned i = 0; i < ARRAY_SIZE(NS2_CANNED); i++) {
		if (NS2_CANNED[i].cmd == c && NS2_CANNED[i].sub == sub) {
			memcpy(&out[n], NS2_CANNED[i].body, NS2_CANNED[i].len);
			/* The firmware version, from the setting. */
			if (c == 0x10 && sub == 0x01) {
				memcpy(&out[n], g_fw.pro2, 3);
			}
			return n + NS2_CANNED[i].len;
		}
	}

	/* Nothing known: the bare acknowledgement, which is what most of the
	 * captured replies are anyway.
	 */
	return n;
}

/*
 * THE STREAM. Over BLE a console asks for reports by subscribing; on USB
 * there is nothing to subscribe to, so the device simply answers the host's
 * polling of the interrupt IN endpoint. A console that configured us and
 * then heard nothing suspended the port, which is what the record showed.
 */
static void ns2_in_fn(struct k_work *work)
{
	struct usbd_class_data *c_data = g_c_data;
	struct ns2_data *data;
	uint8_t report[64];
	struct net_buf *buf;
	int err;

	ARG_UNUSED(work);

	if (c_data == NULL) {
		return;
	}
	data = usbd_class_get_private(c_data);
	if (!atomic_test_bit(&data->state, NS2_ENABLED)) {
		return;
	}

	/* A report still in flight means the host is not collecting them, so
	 * skip this slot rather than queueing behind it.
	 */
	if (!atomic_test_and_set_bit(&data->state, NS2_IN_BUSY)) {
		buf = usbd_ep_buf_alloc(c_data, EP_ADDR(NS2_EP_INTR_IN),
					NS2_EP_MPS);
		if (buf == NULL) {
			atomic_clear_bit(&data->state, NS2_IN_BUSY);
			bump(&g_now.n_in_err);
			goto again;
		}

		ns2_build_report(report);
		net_buf_add_mem(buf, report, sizeof(report));

		err = usbd_ep_enqueue(c_data, buf);
		if (err) {
			atomic_clear_bit(&data->state, NS2_IN_BUSY);
			net_buf_unref(buf);
			bump(&g_now.n_in_err);
		} else if (g_now.n_in < 255) {
			g_now.n_in++;
			if (g_now.n_in == 1) {
				ns2_save();
			}
		}
	}

again:
	k_work_schedule(&ns2_in, K_MSEC(rf_link_fast() ? NS2_IN_FAST_MS :
					NS2_IN_PERIOD_MS));
}

void switch2_usb_input_ready(void)
{
	if (g_c_data != NULL) {
		k_work_reschedule(&ns2_in, K_NO_WAIT);
	}
}

/* One reply on the bulk IN endpoint. Dropped if one is still in flight. */
static void ns2_send_bulk(struct usbd_class_data *c_data,
			  const uint8_t *data, size_t len)
{
	struct ns2_data *priv = usbd_class_get_private(c_data);
	struct net_buf *buf;

	if (atomic_test_and_set_bit(&priv->state, NS2_BULKIN_BUSY)) {
		return;
	}

	/* A flash read answers with 80 bytes, more than one packet holds, so
	 * the buffer is sized to the reply and the stack splits it.
	 */
	buf = usbd_ep_buf_alloc(c_data, EP_ADDR(NS2_EP_BULK_IN), len);
	if (buf == NULL) {
		atomic_clear_bit(&priv->state, NS2_BULKIN_BUSY);
		return;
	}

	net_buf_add_mem(buf, data, len);
	if (usbd_ep_enqueue(c_data, buf)) {
		atomic_clear_bit(&priv->state, NS2_BULKIN_BUSY);
		net_buf_unref(buf);
		return;
	}

	if (g_now.n_reply < 255) {
		g_now.n_reply++;
		if (g_now.n_reply == 1) {
			ns2_save();
		}
	}
}

/*
 * ONE COMMAND FROM ONE OR MORE PACKETS. A 0x40-byte flash write is 80 bytes
 * and arrives as 64 then 16, so packets are gathered until the length in
 * header byte 5 has come.
 *
 * Returns the whole command and its length, or NULL while more is due.
 */
static const uint8_t *ns2_assemble(const uint8_t *pkt, size_t pkt_len,
				   size_t *cmd_len)
{
	static uint8_t cmd[8 + 255];
	static size_t have, want;

	if (have == 0) {
		if (pkt_len < 8 || pkt[1] != 0x91) {
			*cmd_len = pkt_len;	/* not ours to parse; as it came */
			return pkt;
		}
		want = 8 + pkt[5];
	}

	pkt_len = MIN(pkt_len, sizeof(cmd) - have);
	memcpy(&cmd[have], pkt, pkt_len);
	have += pkt_len;

	/* A short packet ends a transfer whatever the header claimed, so a
	 * command that lies about its length cannot wedge the ones after it.
	 */
	if (have < want && pkt_len == NS2_EP_MPS) {
		return NULL;
	}

	*cmd_len = have;
	have = 0;
	return cmd;
}

static int ns2_request(struct usbd_class_data *const c_data,
		       struct net_buf *const buf, const int err)
{
	struct udc_buf_info *bi = (struct udc_buf_info *)net_buf_user_data(buf);
	struct ns2_data *data = usbd_class_get_private(c_data);
	uint8_t ep = bi->ep;

	if (ep == EP_ADDR(NS2_EP_INTR_IN)) {
		atomic_clear_bit(&data->state, NS2_IN_BUSY);
		if (err && err != -ECONNABORTED) {
			bump(&g_now.n_in_err);
		} else if (!err && g_now.switches && g_now.in_after < UINT16_MAX) {
			/* Whether the console goes on reading after a switch.
			 * Saved at 1 report, then about 1, 10 and 60 s on.
			 */
			g_now.in_after++;
			if (g_now.in_after == 1 || g_now.in_after == 125 ||
			    g_now.in_after == 1250 || g_now.in_after == 7500) {
				ns2_save();
			}
		}
		net_buf_unref(buf);
		return 0;
	}

	if (ep == EP_ADDR(NS2_EP_BULK_IN)) {
		atomic_clear_bit(&data->state, NS2_BULKIN_BUSY);
		net_buf_unref(buf);
		return 0;
	}

	if (ep == EP_ADDR(NS2_EP_BULK_OUT)) {
		atomic_clear_bit(&data->state, NS2_BULK_BUSY);
		if (err == 0 && buf->len) {
			uint8_t reply[96];
			size_t len;
			const uint8_t *cmd = ns2_assemble(buf->data, buf->len,
							  &len);

			if (cmd == NULL) {
				goto rearm;	/* more of it to come */
			}

			ns2_record_out(true, cmd, len);
			if (len >= 8 && cmd[1] == 0x91) {
				len = ns2_reply(cmd, len, reply);
				unsigned slot = (g_now.n_bulk - 1) %
						NS2_BULK_SLOTS;

				g_now.bulk_reply[slot] = (uint8_t)len;
				memcpy(g_now.bulk_rep[slot], reply, MIN(len, 12u));
				g_now.features = g_features;
				ns2_save();
				ns2_send_bulk(c_data, reply, len);
			}
		}
	} else if (ep == EP_ADDR(NS2_EP_INTR_OUT)) {
		atomic_clear_bit(&data->state, NS2_INTR_BUSY);
		if (err == 0 && buf->len) {
			ns2_record_out(false, buf->data, buf->len);
		}
	}

rearm:
	net_buf_unref(buf);

	if (err != -ECONNABORTED) {
		if (ep == EP_ADDR(NS2_EP_BULK_OUT)) {
			ns2_arm(c_data, ep, NS2_BULK_BUSY);
		} else if (ep == EP_ADDR(NS2_EP_INTR_OUT)) {
			ns2_arm(c_data, ep, NS2_INTR_BUSY);
		}
	}
	return 0;
}

/*
 * Requests the host sends to an interface. The HID report descriptor is served
 * here, since this class owns the HID interface. Class requests, HID's
 * GET_REPORT and GET_IDLE and audio's GET_CUR family, are answered with zeros
 * of the length asked for, which is enough for a host to carry on.
 */
static int ns2_to_host(struct usbd_class_data *const c_data,
		       const struct usb_setup_packet *const setup,
		       struct net_buf *const buf)
{
	ARG_UNUSED(c_data);
	ns2_record_setup(setup);

	if (setup->RequestType.type == USB_REQTYPE_TYPE_STANDARD &&
	    setup->bRequest == USB_SREQ_GET_DESCRIPTOR) {
		uint8_t type = USB_GET_DESCRIPTOR_TYPE(setup->wValue);

		if (type == USB_DESC_HID_REPORT) {
			net_buf_add_mem(buf, NS2_HID_REPORT,
					MIN(sizeof(NS2_HID_REPORT), setup->wLength));
			return 0;
		}
		if (type == USB_DESC_HID) {
			net_buf_add_mem(buf, NS2_HID_DESC,
					MIN(NS2_HID_DESC[0], setup->wLength));
			return 0;
		}
	}

	if (setup->RequestType.type == USB_REQTYPE_TYPE_CLASS) {
		size_t n = MIN(setup->wLength, net_buf_tailroom(buf));

		memset(net_buf_add(buf, n), 0, n);
		return 0;
	}

	errno = -ENOTSUP;
	return 0;
}

/* HID's SET_IDLE and SET_REPORT, audio's SET_CUR family: accepted. */
static int ns2_to_dev(struct usbd_class_data *const c_data,
		      const struct usb_setup_packet *const setup,
		      const struct net_buf *const buf)
{
	ARG_UNUSED(c_data);
	ARG_UNUSED(buf);
	ns2_record_setup(setup);

	if (setup->RequestType.type == USB_REQTYPE_TYPE_CLASS) {
		return 0;
	}

	errno = -ENOTSUP;
	return 0;
}

static void ns2_update(struct usbd_class_data *const c_data,
		       uint8_t iface, uint8_t alternate)
{
	ARG_UNUSED(c_data);

	bump(&g_now.n_alt);
	if (g_now.alt_slots < NS2_ALT_SLOTS) {
		g_now.alt[g_now.alt_slots][0] = iface;
		g_now.alt[g_now.alt_slots][1] = alternate;
		g_now.alt_slots++;
		ns2_save();
	}
}

static void ns2_enable(struct usbd_class_data *const c_data)
{
	struct ns2_data *data = usbd_class_get_private(c_data);

	bump(&g_now.configured);
	if (g_now.configured == 1) {
		ns2_save();
	}

	if (!atomic_test_and_set_bit(&data->state, NS2_ENABLED)) {
		ns2_arm(c_data, EP_ADDR(NS2_EP_BULK_OUT), NS2_BULK_BUSY);
		ns2_arm(c_data, EP_ADDR(NS2_EP_INTR_OUT), NS2_INTR_BUSY);
		g_c_data = c_data;
		k_work_schedule(&ns2_in, K_MSEC(NS2_IN_PERIOD_MS));
	}
}

static void ns2_disable(struct usbd_class_data *const c_data)
{
	struct ns2_data *data = usbd_class_get_private(c_data);

	atomic_clear_bit(&data->state, NS2_ENABLED);
	k_work_cancel_delayable(&ns2_in);
}

static void *ns2_get_desc(struct usbd_class_data *const c_data,
			  const enum usbd_speed speed)
{
	ARG_UNUSED(c_data);
	ARG_UNUSED(speed);

	return ns2_fs_desc;
}

/*
 * Runs once the stack has numbered the interfaces, to fill in the interface
 * names and the audio header's interface numbers. The names land on string
 * indices 5 and 6, as on the real controller.
 */
static int ns2_init(struct usbd_class_data *c_data)
{
	struct ns2_data *data = usbd_class_get_private(c_data);
	struct usbd_context *ctx = usbd_class_get_ctx(c_data);

	if (!data->strings_added) {
		data->strings_added = true;
		if (usbd_add_descriptor(ctx, &ns2_if_hid_str) == 0) {
			NS2_IF_HID[8] = usbd_str_desc_get_idx(&ns2_if_hid_str);
		}
		if (usbd_add_descriptor(ctx, &ns2_if_vendor_str) == 0) {
			NS2_IF_VENDOR[8] = usbd_str_desc_get_idx(&ns2_if_vendor_str);
		}
	}

	/* The audio control header names its streaming interfaces by
	 * number, and the stack has just chosen those numbers.
	 */
	NS2_AC_HEADER[8] = NS2_IF_AS_OUT[2];
	NS2_AC_HEADER[9] = NS2_IF_AS_IN[2];

	/* Start this host's record, keeping the one before it: a console that
	 * says nothing leaves nothing behind, and without this the PC it is
	 * carried back to would answer in its place.
	 */
	ns2_rotate();
	ns2_ucal_load();

	return 0;
}

static struct usbd_class_api ns2_api = {
	.update = ns2_update,
	.control_to_host = ns2_to_host,
	.control_to_dev = ns2_to_dev,
	.request = ns2_request,
	.get_desc = ns2_get_desc,
	.enable = ns2_enable,
	.disable = ns2_disable,
	.init = ns2_init,
};

USBD_DEFINE_CLASS(ns2_pro2, &ns2_api, &ns2_data, NULL);
