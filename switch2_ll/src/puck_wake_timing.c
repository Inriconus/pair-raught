/*
 * Wake timing. See puck_wake_timing.h.
 */

#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <string.h>

#include "puck_wake_timing.h"
#include "puck_settings.h"
#include "switch2_store.h"
#include "puck_usb.h"

#define WT_VERSION 2
#define WT_WRITES  16
#define WT_NONE    0xFFFFu

/*
 * After RF is back, wait this long for the controller to answer before saving
 * the record without it. A controller that was switched off during the wake
 * never answers, and the rest of the record is still worth having.
 */
#define WT_RF_WAIT_MS 5000

struct wake_record {
	uint8_t version;
	uint8_t count;
	uint16_t hold_ms;
	uint16_t ms[WT_COUNT];	/* after time zero, WT_NONE if not reached */
	uint8_t nwrites;
	uint8_t reserved;
	uint16_t w_handle[WT_WRITES];
	uint16_t w_ms[WT_WRITES];
};

static const char *const NAMES[WT_COUNT] = {
	[WT_BLE_UP]    = "advertising",
	[WT_CONNECTED] = "console connected",
	[WT_ENCRYPTED] = "link encrypted",
	[WT_STREAM]    = "report stream open",
	[WT_UNLOCK]    = "first unlock press",
	[WT_RELEASE]   = "released, to RF",
	[WT_RF_UP]     = "RF up",
	[WT_RF_LIVE]   = "controller answered",
};

static volatile bool g_on;
static uint32_t g_t0;
static uint16_t g_hold_ms;
static uint32_t g_at[WT_COUNT];
static bool g_have[WT_COUNT];
static uint8_t g_nwrites;
static uint16_t g_w_handle[WT_WRITES];
static uint32_t g_w_at[WT_WRITES];

static void print_record(const struct wake_record *r, const char *title)
{
	uint16_t prev = 0;

	printk("\n%s (ms after the QAM hold completed; the hold itself was "
	       "%u ms)\n", title, r->hold_ms);
	for (int i = 0; i < WT_COUNT && i < r->count; i++) {
		if (r->ms[i] == WT_NONE) {
			printk("  %s: --\n", NAMES[i]);
			continue;
		}
		printk("  %s: %u ms (+%u)\n", NAMES[i], r->ms[i],
		       r->ms[i] >= prev ? r->ms[i] - prev : 0);
		prev = r->ms[i];
	}
	for (int i = 0; i < r->nwrites && i < WT_WRITES; i++) {
		printk("  console wrote 0x%04X: %u ms\n", r->w_handle[i],
		       r->w_ms[i]);
	}
}

static void save_fn(struct k_work *work)
{
	struct wake_record r = {
		.version = WT_VERSION,
		.count = WT_COUNT,
	};

	ARG_UNUSED(work);

	if (!g_on) {
		return;
	}
	g_on = false;

	r.hold_ms = g_hold_ms;
	for (int i = 0; i < WT_COUNT; i++) {
		uint32_t d = g_at[i] - g_t0;

		r.ms[i] = g_have[i] ? (uint16_t)MIN(d, WT_NONE - 1) : WT_NONE;
	}
	r.nwrites = g_nwrites;
	for (int i = 0; i < g_nwrites; i++) {
		r.w_handle[i] = g_w_handle[i];
		r.w_ms[i] = (uint16_t)MIN(g_w_at[i] - g_t0, WT_NONE - 1);
	}

	print_record(&r, "wake timing");
	if (switch2_store_save_wake_timing(&r, sizeof(r))) {
		printk("  (not saved: storage unavailable)\n");
	}
}

static K_WORK_DELAYABLE_DEFINE(g_save_work, save_fn);

void wake_timing_start(void)
{
	memset(g_have, 0, sizeof(g_have));
	g_nwrites = 0;
	g_hold_ms = g_cfg.wake_hold_ms;
	g_t0 = k_uptime_get_32();
	g_on = true;
}

void wake_timing_mark(enum wake_mark m)
{
	if (!g_on || m >= WT_COUNT || g_have[m]) {
		return;
	}
	/* RF is still running while the wake chime plays, so a reply only
	 * counts once the radio has come back from BLE.
	 */
	if (m == WT_RF_LIVE && !g_have[WT_RF_UP]) {
		return;
	}
	g_at[m] = k_uptime_get_32();
	g_have[m] = true;

	if (m == WT_RF_UP) {
		k_work_reschedule(&g_save_work, K_MSEC(WT_RF_WAIT_MS));
	} else if (m == WT_RF_LIVE) {
		k_work_reschedule(&g_save_work, K_NO_WAIT);
	}
}

/* ---- Boot records ------------------------------------------------------ */

#define BR_BOOTS  3	/* this boot and the two before it */
#define BR_EVENTS 64	/* the most recent events of each boot */

struct boot_rec {
	uint32_t boot_no;	/* 0 = unused */
	uint16_t total;		/* events seen, including any overwritten */
	uint8_t type[BR_EVENTS];
	uint32_t ms[BR_EVENTS];	/* uptime when it happened */
};

static struct boot_rec g_boots[BR_BOOTS];	/* [0] is this boot */
static bool g_boots_ready;

static void boot_save_fn(struct k_work *work)
{
	ARG_UNUSED(work);
	switch2_store_save_boot_records(g_boots, sizeof(g_boots));
}

static K_WORK_DELAYABLE_DEFINE(g_boot_save_work, boot_save_fn);

/*
 * Batched. Held for the whole of a Joy-Con pair boot, whose left Joy-Con
 * stalls while a save on a nearly full store erases a flash page.
 * boot_record_flush() saves it once sharing ends or before a reboot.
 */
static bool g_boot_dirty;

static void boot_save_later(void)
{
	if (puck_usb_is_dual()) {
		g_boot_dirty = true;
	} else {
		k_work_reschedule(&g_boot_save_work, K_MSEC(1000));
	}
}

void boot_record_flush(void)
{
	if (g_boot_dirty || k_work_delayable_is_pending(&g_boot_save_work)) {
		k_work_cancel_delayable(&g_boot_save_work);
		g_boot_dirty = false;
		switch2_store_save_boot_records(g_boots, sizeof(g_boots));
	}
}

void boot_record_init(void)
{
	if (!switch2_store_load_boot_records(g_boots, sizeof(g_boots))) {
		memset(g_boots, 0, sizeof(g_boots));
	}
	memmove(&g_boots[1], &g_boots[0], sizeof(g_boots[0]) * (BR_BOOTS - 1));
	memset(&g_boots[0], 0, sizeof(g_boots[0]));
	g_boots[0].boot_no = g_boots[1].boot_no + 1;
	g_boots_ready = true;
	switch2_store_save_boot_records(g_boots, sizeof(g_boots));
}

void boot_record_event(uint8_t type)
{
	struct boot_rec *b = &g_boots[0];
	uint16_t i;

	if (!g_boots_ready) {
		return;
	}
	i = b->total % BR_EVENTS;
	b->type[i] = type;
	b->ms[i] = k_uptime_get_32();
	b->total++;

	/* A bus reset, a configuration and a resume arrive together. */
	boot_save_later();
}

/*
 * Packed into the entry's ms field, which it has no use for: interval in
 * 12 bits, latency in 10, timeout in 10. The link layer's limits fit (3200,
 * 499, and 3200 clamped to 1023, a 10.23 s timeout being plenty to read).
 */
/* An entry whose ms field carries a value instead of a time. */
static void boot_record_value(uint8_t type, uint32_t value)
{
	struct boot_rec *b = &g_boots[0];
	uint16_t i;

	if (!g_boots_ready) {
		return;
	}
	i = b->total % BR_EVENTS;
	b->type[i] = type;
	b->ms[i] = value;
	b->total++;
	boot_save_later();
}

void boot_record_params(uint16_t interval, uint16_t latency, uint16_t timeout)
{
	boot_record_value(BOOT_EV_BLE_PARAMS,
			  (uint32_t)MIN(interval, 0xFFFu) |
			  ((uint32_t)MIN(latency, 0x3FFu) << 12) |
			  ((uint32_t)MIN(timeout, 0x3FFu) << 22));
}

void boot_record_prev_fault(uint8_t reason, uint8_t stage)
{
	boot_record_value(BOOT_EV_PREV_FAULT,
			  (uint32_t)reason | ((uint32_t)stage << 8));
}

void boot_record_fault_addr(uint32_t pc, uint32_t lr)
{
	boot_record_value(BOOT_EV_FAULT_PC, pc);
	boot_record_value(BOOT_EV_FAULT_LR, lr);
}

void boot_record_rf_counts(uint32_t polls, uint32_t replies)
{
	boot_record_value(BOOT_EV_RF_COUNTS,
			  ((uint32_t)MIN(polls, 0xFFFFu) << 16) |
			  MIN(replies, 0xFFFFu));
}

void boot_record_rf_crc(uint32_t bad)
{
	boot_record_value(BOOT_EV_RF_CRC, bad);
}

void boot_record_rf_cut(uint32_t cut)
{
	boot_record_value(BOOT_EV_RF_CUT, cut);
}

void boot_record_ble_reason(uint8_t reason)
{
	boot_record_value(BOOT_EV_BLE_REASON, reason);
}

void boot_record_rf_stall(uint32_t gap_ms, bool shared)
{
	boot_record_value(BOOT_EV_RF_STALL, MIN(gap_ms, 0xFFFFu) |
			  ((uint32_t)shared << 16));
}

void boot_record_ble_stall(uint32_t gap_ms, uint32_t send_ms)
{
	boot_record_value(BOOT_EV_BLE_STALL, MIN(gap_ms, 0xFFFFu) |
			  ((uint32_t)MIN(send_ms, 0xFFFFu) << 16));
}

void boot_record_command(uint8_t cmd, uint8_t subcmd, uint8_t arg,
			 bool answered)
{
	static uint32_t last = UINT32_MAX;
	uint32_t v = cmd | ((uint32_t)subcmd << 8) | ((uint32_t)arg << 16) |
		     ((uint32_t)answered << 24);

	if (v == last) {
		return;
	}
	last = v;
	boot_record_value(BOOT_EV_COMMAND, v);
}

void boot_record_memory_read(uint32_t addr, uint8_t len)
{
	boot_record_value(BOOT_EV_MEMREAD,
			  (addr & 0xFFFFFFu) | ((uint32_t)len << 24));
}

static const char *ev_name(uint8_t t)
{
	static const char *const usb[] = {
		"VBUS ready", "VBUS removed", "USB resumed", "USB suspended",
		"USB bus reset", "USB configured",
	};

	if (t < ARRAY_SIZE(usb)) {
		return usb[t];
	}
	if (t == BOOT_EV_RF_UP) {
		return "radio to RF";
	}
	if (t == BOOT_EV_BLE_UP) {
		return "radio to BLE";
	}
	if (t == BOOT_EV_DETACH_JC) {
		return "USB detach, to be a Joy-Con";
	}
	if (t == BOOT_EV_DETACH_PRO) {
		return "USB detach, to be a Pro Controller 2";
	}
	if (t == BOOT_EV_ATTACH) {
		return "USB attach";
	}
	if (t == BOOT_EV_DETACH_DARK) {
		return "USB detach, the controller off";
	}
	if (t == BOOT_EV_WOKE_BOOT) {
		return "boot during a wake, USB power was cut";
	}
	if (t == BOOT_EV_USB_UNLOCK) {
		return "unlock press over USB";
	}
	if (t == BOOT_EV_WAKE_REFUSED) {
		return "wake hold ignored, the console awake";
	}
	if (t == BOOT_EV_PRO1_REPLUG) {
		return "configured with no handshake, replugged";
	}
	if (t == BOOT_EV_USB_HELD) {
		return "off USB until the controller answers";
	}
	if (t == BOOT_EV_BLE_CONN) {
		return "BLE connected";
	}
	if (t == BOOT_EV_BLE_STREAM) {
		return "BLE report stream opened";
	}
	if (t == BOOT_EV_BLE_REG) {
		return "BLE registration complete";
	}
	if (t == BOOT_EV_BLE_DISC) {
		return "BLE disconnected";
	}
	if (t == BOOT_EV_BLE_PAIRING) {
		return "BLE pairing ceremony begun by the console";
	}
	if (t == BOOT_EV_BLE_ENCRYPTED) {
		return "BLE link encrypted";
	}
	if (t == BOOT_EV_RF_SHARED) {
		return "Steam Controller answering, radio shared with BLE";
	}
	return "other USB event";
}

static void boot_records_dump(void)
{
	for (int n = 0; n < BR_BOOTS; n++) {
		const struct boot_rec *b = &g_boots[n];
		uint16_t shown = MIN(b->total, BR_EVENTS);
		uint16_t first = b->total - shown;

		if (!b->boot_no) {
			continue;
		}
		printk("\nboot %u%s: %u event(s)%s\n", b->boot_no,
		       n == 0 ? " (this boot)" : "", b->total,
		       b->total > BR_EVENTS ? ", oldest dropped" : "");
		for (uint16_t k = first; k < b->total; k++) {
			uint16_t i = k % BR_EVENTS;
			uint32_t v = b->ms[i];

			/* This one's ms field carries the parameters instead. */
			if (b->type[i] == BOOT_EV_BLE_PARAMS) {
				unsigned iv = v & 0xFFF;

				printk("  (then) BLE parameters: interval %u.%02u ms, "
				       "latency %u, timeout %u ms\n",
				       iv * 125 / 100, iv * 125 % 100,
				       (unsigned)((v >> 12) & 0x3FF),
				       (unsigned)((v >> 22) * 10));
				continue;
			}
			if (b->type[i] == BOOT_EV_RF_COUNTS) {
				printk("  (then) RF shared: %u polls, %u replies\n",
				       (unsigned)(v >> 16), (unsigned)(v & 0xFFFF));
				continue;
			}
			if (b->type[i] == BOOT_EV_RF_CUT) {
				printk("  (then) RF replies cut off by the window "
				       "so far: %u\n", (unsigned)v);
				continue;
			}
			if (b->type[i] == BOOT_EV_RF_CRC) {
				printk("  (then) RF replies with a bad CRC so far: %u\n",
				       (unsigned)v);
				continue;
			}
			if (b->type[i] == BOOT_EV_RF_STALL) {
				printk("  (then) Steam Controller silent %u ms%s\n",
				       (unsigned)(v & 0xFFFF),
				       (v >> 16) ? ", sharing with BLE" : "");
				continue;
			}
			if (b->type[i] == BOOT_EV_BLE_STALL) {
				printk("  (then) BLE reports paused %u ms, the "
				       "longest send %u ms\n",
				       (unsigned)(v & 0xFFFF), (unsigned)(v >> 16));
				continue;
			}
			if (b->type[i] == BOOT_EV_BLE_REASON) {
				printk("  (then) BLE down, reason 0x%02X\n",
				       (unsigned)(v & 0xFF));
				continue;
			}
			if (b->type[i] == BOOT_EV_MEMREAD) {
				printk("  (then) console read 0x%06X, %u bytes\n",
				       (unsigned)(v & 0xFFFFFF),
				       (unsigned)(v >> 24));
				continue;
			}
			if (b->type[i] == BOOT_EV_COMMAND) {
				printk("  (then) console sent %02X/%02X, data %02X..., "
				       "%s\n", (unsigned)(v & 0xFF),
				       (unsigned)((v >> 8) & 0xFF),
				       (unsigned)((v >> 16) & 0xFF),
				       (v >> 24) ? "answered" : "NO REPLY");
				continue;
			}
			if (b->type[i] == BOOT_EV_PREV_FAULT) {
				printk("  (at boot) THE BOOT BEFORE FAULTED: "
				       "reason %u, at stage %u\n",
				       (unsigned)(v & 0xFF),
				       (unsigned)((v >> 8) & 0xFF));
				continue;
			}
			if (b->type[i] == BOOT_EV_FAULT_PC ||
			    b->type[i] == BOOT_EV_FAULT_LR) {
				printk("  (at boot) its fault %s 0x%08x\n",
				       b->type[i] == BOOT_EV_FAULT_PC ? "pc" : "lr",
				       v);
				continue;
			}
			printk("  %u ms: %s\n", v, ev_name(b->type[i]));
		}
	}
}

void wake_timing_write(uint16_t handle)
{
	/* Only during a wake, and only once the console is on the link. */
	if (!g_on || !g_have[WT_CONNECTED] || g_have[WT_RELEASE] ||
	    g_nwrites >= WT_WRITES) {
		return;
	}
	g_w_handle[g_nwrites] = handle;
	g_w_at[g_nwrites] = k_uptime_get_32();
	g_nwrites++;
}

/* The last wake hold and what the console looked like then. */
struct wake_check {
	uint32_t boot_no;
	uint32_t ms;
	uint8_t mode;		/* PUCK_USB_MODE_* */
	uint8_t configured;
	uint8_t suspended;
	uint8_t streaming;
	uint8_t refused;
	uint8_t pad[3];
};

void wake_check_record(uint8_t mode, bool configured, bool suspended,
		       bool streaming, bool refused)
{
	struct wake_check c = {
		.boot_no = g_boots[0].boot_no,
		.ms = k_uptime_get_32(),
		.mode = mode,
		.configured = configured,
		.suspended = suspended,
		.streaming = streaming,
		.refused = refused,
	};

	switch2_store_save_wake_check(&c, sizeof(c));
}

static void wake_check_dump(void)
{
	struct wake_check c;

	if (!switch2_store_load_wake_check(&c, sizeof(c))) {
		printk("\nlast wake hold: none recorded\n");
		return;
	}
	printk("\nlast wake hold: boot %u at %u ms, usb mode %u\n"
	       "  configured=%u suspended=%u streaming=%u -> %s\n",
	       c.boot_no, c.ms, c.mode, c.configured, c.suspended, c.streaming,
	       c.refused ? "ignored" : "woke");
}

void wake_timing_dump(void)
{
	struct wake_record r;

	if (!switch2_store_debug) {
		printk("\ndebug logging is off, so nothing new is being saved\n");
	}
	wake_check_dump();

	if (!switch2_store_load_wake_timing(&r, sizeof(r)) ||
	    r.version != WT_VERSION) {
		printk("\nno wake timing recorded yet\n");
	} else {
		print_record(&r, "last wake");
	}
	boot_records_dump();
}
