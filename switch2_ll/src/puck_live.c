/*
 * The config page's live test.
 *
 * Dongle mode only. The types' own report builders run on the live input, and
 * the page gets the bytes they made and decodes them itself, so it shows what
 * a console would be sent. No console is involved.
 *
 * The builders expect to be called steadily, so a work item runs them every
 * LIVE_MS while the page keeps asking.
 */

#include <zephyr/kernel.h>
#include <string.h>

#include "puck_live.h"
#include "puck_input.h"
#include "puck_usb.h"
#include "rf_link.h"
#include "switch2_gatt.h"
#include "switch2_usb.h"
#include "switch_pro_usb.h"

#define LIVE_MS		10
#define LIVE_IDLE_MS	2000	/* the page has stopped asking */
#define LIVE_SAMPLE_US	4000u
#define LIVE_SPAN_MAX_US 200000u

enum live_type {
	LIVE_PRO1 = 0,
	LIVE_PRO2 = 2,
	LIVE_PAIR = 3,
};

static struct {
	uint8_t report[64];
	uint8_t left[64];	/* the pair's left Joy-Con */
	float in_q[4];		/* the controller's own turning, no gains */
	float rate_q[4];	/* the Switch 1 Pro's gyro, added up */
	bool live;
} g_live;

static uint8_t g_type;
static uint32_t g_asked;
static bool g_running;
static uint32_t g_seq, g_last_ts;
static uint32_t g_last_us;

static const uint8_t ONE_TO_ONE[3] = { 10, 10, 10 };

static uint32_t now_us(void)
{
	return (uint32_t)k_ticks_to_us_floor64(k_uptime_ticks());
}

/* Each sample covers the time since the last, by the controller's clock.
 * Kept out of live_fn(), whose stack the report builders share.
 */
static __noinline void input_turn(void)
{
	struct puck_imu s[PUCK_IMU_HIST];
	int n = puck_input_imu_since(0, &g_seq, s, PUCK_IMU_HIST);

	for (int i = 0; i < n; i++) {
		uint32_t span = s[i].ts - g_last_ts;

		if (!g_last_ts || span == 0 || span > LIVE_SPAN_MAX_US) {
			span = LIVE_SAMPLE_US;
		}
		g_last_ts = s[i].ts ? s[i].ts : 1;
		switch2_motion_turn(g_live.in_q, &s[i], span, ONE_TO_ONE);
	}
}

/* The Switch 1 Pro sends how fast it turns, so a console adds it up over
 * time. Bytes 18 to 23 are roll, pitch and yaw, the controller's Y, -X and Z.
 * It reads 0.07 degrees a second to the count, where the Steam Controller's
 * is 0.061.
 */
static __noinline void rate_turn(void)
{
	const uint8_t *r = &g_live.report[18];
	struct puck_imu p = {
		.gy = (int16_t)(r[0] | (r[1] << 8)),
		.gx = (int16_t)-(int16_t)(r[2] | (r[3] << 8)),
		.gz = (int16_t)(r[4] | (r[5] << 8)),
	};
	uint32_t now = now_us();

	switch2_motion_turn(g_live.rate_q, &p, (now - g_last_us) * 147 / 128,
			    ONE_TO_ONE);
	g_last_us = now;
}

static void live_fn(struct k_work *work)
{
	if (k_uptime_get_32() - g_asked > LIVE_IDLE_MS) {
		g_running = false;
		return;
	}

	g_live.live = rf_link_slot_live(0);
	input_turn();
	switch (g_type) {
	case LIVE_PRO1:
		switch_pro_usb_preview(g_live.report);
		rate_turn();
		break;
	case LIVE_PAIR:
		switch2_usb_preview(true, g_live.report);
		if (g_live.live) {
			switch2_left_preview(g_live.left);
		}
		break;
	default:
		switch2_usb_preview(false, g_live.report);
		break;
	}
	k_work_schedule(k_work_delayable_from_work(work), K_MSEC(LIVE_MS));
}

static K_WORK_DELAYABLE_DEFINE(g_live_work, live_fn);

static void print_hex(const char *key, const uint8_t *p)
{
	static char hex[2 * 64 + 1];

	bin2hex(p, 64, hex, sizeof(hex));
	printk("%s=%s\n", key, hex);
}

static void print_quat(const char *key, const float q[4])
{
	printk("%s=%d,%d,%d,%d\n", key, (int)(q[0] * 1e6f),
	       (int)(q[1] * 1e6f), (int)(q[2] * 1e6f), (int)(q[3] * 1e6f));
}

void puck_live_dump(const char *type)
{
	static struct puck_input in;	/* off the console thread's stack */
	uint8_t want = (uint8_t)(type[0] - '0');

	if (!puck_usb_has_dongle()) {
		printk("error=the live test needs dongle mode\n");
		return;
	}
	if (type[1] != '\0' ||
	    (want != LIVE_PRO1 && want != LIVE_PRO2 && want != LIVE_PAIR)) {
		printk("error=unknown controller type\n");
		return;
	}

	/* The work item is on a cooperative thread, so this one cannot be
	 * switched in while it is halfway through a report.
	 */
	k_sched_lock();
	g_asked = k_uptime_get_32();
	if (!g_running || want != g_type) {
		memset(&g_live, 0, sizeof(g_live));
		g_live.in_q[0] = 1.0f;
		g_live.rate_q[0] = 1.0f;
		g_type = want;
		g_last_ts = 0;
		g_last_us = now_us();
	}
	k_sched_unlock();
	if (!g_running) {
		g_running = true;
		k_work_schedule(&g_live_work, K_NO_WAIT);
		k_msleep(2 * LIVE_MS);
	}

	if (!puck_input_get(0, &in)) {
		memset(&in, 0, sizeof(in));
	}
	printk("live=%u\ntype=%u\n", g_live.live, want);
	printk("btn=%08x\n", in.buttons);
	printk("axes=%d,%d,%d,%d,%u,%u,%d,%d,%d,%d\n", in.lx, in.ly, in.rx,
	       in.ry, in.lt, in.rt, in.lpx, in.lpy, in.rpx, in.rpy);
	printk("accel=%d,%d,%d\ngyro=%d,%d,%d\n", in.ax, in.ay, in.az, in.gx,
	       in.gy, in.gz);
	print_quat("q", g_live.in_q);
	print_hex("out", g_live.report);
	if (want == LIVE_PRO1) {
		print_quat("rate", g_live.rate_q);
	} else if (want == LIVE_PAIR) {
		print_hex("left", g_live.left);
	}
}
