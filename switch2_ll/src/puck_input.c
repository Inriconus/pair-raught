/*
 * Decode the Steam Controller's input report.
 *
 * Field offsets are relative to rep[2], the buttons' low byte, matching the
 * Arduino build's s16off()/u16off() decoders so the two firmwares read the same
 * wire format the same way:
 *
 *   +0   buttons u32 LE
 *   +4   left trigger  u16
 *   +6   right trigger u16
 *   +8   left stick  X s16   +10  left stick  Y s16
 *   +12  right stick X s16   +14  right stick Y s16
 *   +16  left pad X s16      +18  left pad Y s16
 *   +22  right pad X s16     +24  right pad Y s16
 *   (IMU: accel @0x22, gyro @0x28 from the report start)
 *
 * Report id 0x45 is the legacy form and 0x42 the one shipped in the mid-2026
 * controller update; bytes [0..45] are byte-for-byte identical between them, so
 * both decode through this one path.
 */

#include <zephyr/kernel.h>
#include <string.h>

#include "puck_input.h"

static struct puck_input g_in[PUCK_HID_SLOTS];

static int s16off(const uint8_t *r, int off)
{
	int v = r[2 + off] | (r[2 + off + 1] << 8);

	return (v & 0x8000) ? v - 0x10000 : v;
}

static int u16off(const uint8_t *r, int off)
{
	return r[2 + off] | (r[2 + off + 1] << 8);
}

/*
 * The controller's trigger u16 tops out near HALF scale (~0x8000) on a full
 * pull, so a straight >>8 reads only ~0x80 and the host sees a half-pressed
 * trigger. Scale by two and saturate.
 */
static uint8_t trig_u8(int v16)
{
	int v = v16 >> 7;

	return (uint8_t)(v > 255 ? 255 : v);
}

/* The motion ends at rep[45], gyro Z. */
#define REP_MOTION_END 46

/* For the dump: the last report's id and length, and its motion timestamp. */
static uint8_t g_last_id[PUCK_HID_SLOTS], g_last_len[PUCK_HID_SLOTS];
static uint32_t g_imu_ts[PUCK_HID_SLOTS];

/* The last few distinct motion samples, newest at g_hist_n - 1. */
static struct puck_imu g_hist[PUCK_HID_SLOTS][PUCK_IMU_HIST];
static uint32_t g_hist_n[PUCK_HID_SLOTS];

int puck_input_imu_recent(int slot, struct puck_imu *out, int n)
{
	uint32_t have;
	int got = 0;

	if (slot < 0 || slot >= PUCK_HID_SLOTS) {
		return 0;
	}
	have = g_hist_n[slot];
	while (got < n && (uint32_t)got < have && got < PUCK_IMU_HIST) {
		out[got] = g_hist[slot][(have - 1 - got) % PUCK_IMU_HIST];
		got++;
	}
	return got;
}

bool puck_input_update(int slot, const uint8_t *rep, int len)
{
	struct puck_input *in;

	if (slot < 0 || slot >= PUCK_HID_SLOTS) {
		return false;
	}
	in = &g_in[slot];

	in->buttons = (uint32_t)rep[2] | ((uint32_t)rep[3] << 8) |
		      ((uint32_t)rep[4] << 16) | ((uint32_t)rep[5] << 24);

	in->lt = trig_u8(u16off(rep, 4));
	in->rt = trig_u8(u16off(rep, 6));

	in->lx = (int16_t)s16off(rep, 8);
	in->ly = (int16_t)s16off(rep, 10);
	in->rx = (int16_t)s16off(rep, 12);
	in->ry = (int16_t)s16off(rep, 14);

	/* Both trackpads, absolute, where SDL's Triton structs put them. Only
	 * meaningful while TB_LPADT or TB_RPADT says a finger is down. The
	 * coordinates hold their last value on release,
	 * so anything reading them must gate on the touch bit or it will see a
	 * jump the next time a finger lands somewhere else.
	 */
	in->lpx = (int16_t)s16off(rep, 16);
	in->lpy = (int16_t)s16off(rep, 18);
	in->rpx = (int16_t)s16off(rep, 22);
	in->rpy = (int16_t)s16off(rep, 24);

	/* IMU: accel at 32/34/36, gyro at 38/40/42 (PROTOCOL.md section 8, via
	 * the Arduino build imuFrom45). Raw sensor frame, whoever consumes it
	 * does the axis permutation, because each output mode wants a different
	 * one.
	 *
	 * Only from a report that carries it. A short one, or one whose tail
	 * was lost, leaves whatever an earlier reply put in the buffer there,
	 * and that read as motion frozen at one reading.
	 */
	in->valid = true;
	g_last_id[slot] = rep[0];
	g_last_len[slot] = (uint8_t)len;
	if (len < REP_MOTION_END) {
		return false;
	}
	{
		uint32_t ts = (uint32_t)u16off(rep, 28) |
			      ((uint32_t)u16off(rep, 30) << 16);

		/* A new sample, not the same one polled twice: keep it. */
		if (ts != g_imu_ts[slot]) {
			struct puck_imu *h =
				&g_hist[slot][g_hist_n[slot] % PUCK_IMU_HIST];

			h->ax = (int16_t)s16off(rep, 32);
			h->ay = (int16_t)s16off(rep, 34);
			h->az = (int16_t)s16off(rep, 36);
			h->gx = (int16_t)s16off(rep, 38);
			h->gy = (int16_t)s16off(rep, 40);
			h->gz = (int16_t)s16off(rep, 42);
			g_hist_n[slot]++;
		}
		g_imu_ts[slot] = ts;
	}
	in->ax = (int16_t)s16off(rep, 32);
	in->ay = (int16_t)s16off(rep, 34);
	in->az = (int16_t)s16off(rep, 36);
	in->gx = (int16_t)s16off(rep, 38);
	in->gy = (int16_t)s16off(rep, 40);
	in->gz = (int16_t)s16off(rep, 42);
	return true;
}

bool puck_input_get(int slot, struct puck_input *out)
{
	if (slot < 0 || slot >= PUCK_HID_SLOTS || !g_in[slot].valid) {
		return false;
	}
	*out = g_in[slot];
	return true;
}

void puck_input_dump(int slot)
{
	struct puck_input in;

	if (!puck_input_get(slot, &in)) {
		printk("input: slot %d has no report yet\n", slot);
		return;
	}

	printk("input slot%d: btn=%08x L(%6d,%6d) R(%6d,%6d) LT=%3u RT=%3u\n",
	       slot, (unsigned)in.buttons, in.lx, in.ly, in.rx, in.ry, in.lt,
	       in.rt);
	printk("  accel(%6d,%6d,%6d) gyro(%6d,%6d,%6d) imu_ts=%u "
	       "report 0x%02X, %u bytes\n",
	       in.ax, in.ay, in.az, in.gx, in.gy, in.gz,
	       (unsigned)g_imu_ts[slot], g_last_id[slot], g_last_len[slot]);
}
