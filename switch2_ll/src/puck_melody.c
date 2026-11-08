/*
 * Haptic tones and the chimes. See puck_melody.h.
 */

#include <zephyr/kernel.h>
#include <errno.h>
#include <stdarg.h>
#include <string.h>

#include "puck_melody.h"
#include "puck_settings.h"
#include "rf_link.h"
#include "switch2_store.h"

/*
 * Output report 0x83, nine bytes, SDL's MsgHapticLfoTone:
 *
 *   tone  [haptic][gain][freq Hz, le16][duration ms, le16][lfo Hz, le16][depth]
 *   stop  [haptic][80][00 00][00 80][00 00 00]
 *
 * gain is signed and 0x00 is medium, the most used here, since full gain may
 * damage the actuators. A tone ends itself when its duration is up.
 */
#define HAPTIC_RID	0x83
#define STOP_SHOTS	3

void puck_haptic_tone(int slot, uint8_t haptic, uint16_t hz, int8_t gain,
		      uint16_t ms, uint16_t lfo_hz, uint8_t lfo_depth)
{
	uint8_t p[9] = {
		haptic, 0, hz & 0xFF, hz >> 8, ms & 0xFF, ms >> 8,
		lfo_hz & 0xFF, lfo_hz >> 8, lfo_depth,
	};

	if (gain > PUCK_HAPTIC_GAIN_MEDIUM) {
		gain = PUCK_HAPTIC_GAIN_MEDIUM;
	}
	p[1] = (uint8_t)gain;

	/* Once, the way Steam's own haptics are relayed. Whether a repeat
	 * restarts the waveform is unknown, and a lost tone is a missed note,
	 * where a lost stop would be a stuck one.
	 */
	rf_link_relay(slot, HAPTIC_RID, p, sizeof(p), 1);
}

/*
 * Output report 0x84, eight bytes, SDL's MsgHapticLogSweep:
 *
 *   [haptic][gain][duration ms, le16][from Hz, le16][to Hz, le16]
 *
 * Low and strong knocks. At medium, 60 Hz on the rumble motors ticked once a
 * cycle, where -8 was clean.
 */
#define SWEEP_RID	0x84

void puck_haptic_sweep(int slot, uint8_t haptic, uint16_t from_hz,
		       uint16_t to_hz, int8_t gain, uint16_t ms)
{
	uint8_t p[8] = {
		haptic, 0, ms & 0xFF, ms >> 8, from_hz & 0xFF, from_hz >> 8,
		to_hz & 0xFF, to_hz >> 8,
	};

	if (gain > PUCK_HAPTIC_GAIN_MEDIUM) {
		gain = PUCK_HAPTIC_GAIN_MEDIUM;
	}
	p[1] = (uint8_t)gain;
	rf_link_relay(slot, SWEEP_RID, p, sizeof(p), 1);
}

void puck_haptic_stop(int slot, uint8_t haptic)
{
	uint8_t p[9] = { haptic, 0x80, 0x00, 0x00, 0x00, 0x80 };

	rf_link_relay(slot, HAPTIC_RID, p, sizeof(p), STOP_SHOTS);
}

/*
 * A note's vibration: a tone low enough to be felt more than heard, on the
 * rumble motor the note is not on. Picked by feel under a 600 Hz note on the
 * right rumble: 80 Hz buzzed, and a 30 Hz LFO at full depth made it rough,
 * more like a motor.
 */
#define VIBRATE_HZ		80
#define VIBRATE_ROUGH_LFO_HZ	30
#define VIBRATE_ROUGH_DEPTH	255

static uint8_t puck_chime_vibrate_haptic(uint8_t haptic)
{
	return haptic == PUCK_HAPTIC_RUMBLE_L ? PUCK_HAPTIC_RUMBLE_R
					      : PUCK_HAPTIC_RUMBLE_L;
}

/*
 * The haptics a note may name, the default first. The right rumble motor is
 * the default because it is what the chimes were tuned on: the trackpads were
 * too quiet on a real wake, and both rumble motors at once sounded distorted.
 */
static const uint8_t CHANNELS[] = {
	PUCK_HAPTIC_RUMBLE_R,
	PUCK_HAPTIC_RUMBLE_L,
	PUCK_HAPTIC_PAD_R,
	PUCK_HAPTIC_PAD_L,
};

size_t puck_chime_channels(const uint8_t **list)
{
	*list = CHANNELS;
	return ARRAY_SIZE(CHANNELS);
}

static bool channel_ok(uint8_t haptic)
{
	for (size_t i = 0; i < ARRAY_SIZE(CHANNELS); i++) {
		if (CHANNELS[i] == haptic) {
			return true;
		}
	}
	return false;
}

/*
 * THE DEFAULT CHIMES, as tuned on the config page. Each note is written as
 * $chime <name> get prints it: hz, ms, haptic, wait, LFO hz, LFO depth,
 * vibrate, slide-to hz, strength. Frequencies are whole Hz, which is all the
 * command carries.
 */
#define N(h, m, hap, w, lh, ld, vib, to, st)				\
	{ .hz = (h), .ms = (m), .haptic = PUCK_HAPTIC_##hap, .wait = (w),	\
	  .lfo_hz = (lh), .lfo_depth = (ld), .vibrate = (vib), .to_hz = (to),	\
	  .strength = (st) }

static const struct puck_note DEFAULT_WAKE[] = {
	N( 440,  83, RUMBLE_R, 133, 0, 0, 0,    0, 0),
	N( 349,  83, RUMBLE_R, 134, 0, 0, 0,    0, 0),
	N( 587, 167, RUMBLE_R, 400, 0, 0, 0,    0, 0),
	N( 440,  83, RUMBLE_R, 133, 0, 0, 0,    0, 0),
	N( 349,  83, RUMBLE_R, 133, 0, 0, 0,    0, 0),
	N( 587, 167, RUMBLE_R, 467, 0, 0, 0,    0, 0),
	N( 440,  67, RUMBLE_R,  67, 0, 0, 0,    0, 0),
	N( 523,  67, RUMBLE_R,  66, 0, 0, 0,    0, 0),
	N( 587,  67, RUMBLE_R,  67, 0, 0, 0,    0, 0),
	N( 659,  67, RUMBLE_R,  67, 0, 0, 0,    0, 0),
	N( 698,  67, RUMBLE_R,  66, 0, 0, 0,    0, 0),
	N( 784, 250, RUMBLE_R, 250, 0, 0, 1,    0, 0),
};

static const struct puck_note DEFAULT_DONGLE[] = {
	N( 554, 116, RUMBLE_R, 120, 0, 0, 0,    0, 0),
	N( 277, 116, RUMBLE_L, 112, 0, 0, 2,    0, 0),
	N( 740,  20, RUMBLE_L,  11, 0, 0, 2,    0, 0),
	N( 370, 116, RUMBLE_L, 116, 0, 0, 0,    0, 0),
	N( 932,  20, RUMBLE_L,  13, 0, 0, 2,    0, 0),
	N( 466, 116, RUMBLE_L, 116, 0, 0, 0,    0, 0),
	N( 831,  22, RUMBLE_L,  22, 0, 0, 2,    0, 0),
	N( 415, 625, RUMBLE_R, 625, 0, 0, 2,    0, 0),
};

static const struct puck_note DEFAULT_PRO[] = {
	N(  65, 130, RUMBLE_R,  60, 0, 0, 2, 1976, 0),
	N( 349, 220, RUMBLE_L,  20, 0, 0, 0,  831, 0),
	N( 131, 120, RUMBLE_R,  50, 0, 0, 0,  415, 0),
	N(1976, 140, RUMBLE_L,  10, 0, 0, 0,  831, 0),
	N( 233,  80, RUMBLE_R,   0, 0, 0, 0,  220, 0),
	N( 233,  30, RUMBLE_R,  60, 0, 0, 2,  117, 0),
	N( 415,  20, RUMBLE_R,  60, 0, 0, 0,  220, 0),
	N( 131, 160, RUMBLE_R,   0, 0, 0, 0,   69, 0),
	N( 147,  40, RUMBLE_R,  40, 0, 0, 0,  415, 0),
	N( 440, 220, RUMBLE_R, 120, 0, 0, 0,  311, 0),
	N(  69,  90, RUMBLE_R,  90, 0, 0, 0,  294, 0),
};

static const struct puck_note DEFAULT_MOUSE[] = {
	N( 622, 120, RUMBLE_L,   0, 0, 0, 0, 1480, 0),
	N(  52,  90, RUMBLE_R,  70, 0, 0, 0,  104, 0),
	N( 988, 100, RUMBLE_L,  30, 0, 0, 0,  831, 0),
	N( 196, 230, RUMBLE_R,   0, 0, 0, 0,  165, 0),
	N(  92, 100, RUMBLE_R,  20, 0, 0, 0,   52, 0),
	N(1480,  50, RUMBLE_L,  40, 0, 0, 0,  831, 0),
	N( 123, 100, RUMBLE_R,  40, 0, 0, 0,  277, 0),
	N( 415,  90, PAD_L,   0, 0, 0, 2,  698, 0),
	N(  52, 150, RUMBLE_R,  40, 0, 0, 0,  110, 0),
	N( 523,  80, RUMBLE_R,   0, 0, 0, 0,    0, 0),
	N( 523,  50, RUMBLE_L,  50, 0, 0, 0,  392, 0),
	N( 698,  40, RUMBLE_R,  60, 0, 0, 0,  523, 0),
	N( 110, 220, RUMBLE_R,  30, 0, 0, 0,   52, 0),
	N( 330, 110, RUMBLE_L,  10, 0, 0, 0,  415, 0),
	N( 330,  80, RUMBLE_R,  90, 0, 0, 0,  262, 0),
	N( 247, 120, RUMBLE_L,  20, 0, 0, 0,  294, 0),
	N( 415, 100, RUMBLE_R, 100, 0, 0, 0,  294, 0),
};

static const struct puck_note DEFAULT_PRO2[] = {
	N( 831, 130, RUMBLE_R,   0, 0, 0, 2,  220, 0),
	N( 831, 130, RUMBLE_R,  70, 0, 0, 2,  740, 0),
	N( 415,  60, RUMBLE_R, 110, 0, 0, 0,  740, 0),
	N( 196, 220, RUMBLE_L,   0, 0, 0, 2,  165, 0),
	N(  52, 120, RUMBLE_L,  90, 0, 0, 0,  165, 0),
	N(1245,  20, RUMBLE_R,   0, 0, 0, 0,  622, 0),
	N(1245,  80, RUMBLE_R,  10, 0, 0, 0, 1047, 0),
	N( 831,  60, RUMBLE_R,  10, 0, 0, 0,  988, 0),
	N( 831, 100, RUMBLE_R,  60, 0, 0, 0,  698, 0),
	N( 311,  30, RUMBLE_R,   0, 0, 0, 0,  466, 0),
	N( 294, 280, RUMBLE_R,  30, 0, 0, 0,  466, 0),
	N( 466, 190, RUMBLE_R, 130, 0, 0, 0,  784, 0),
	N( 117, 100, RUMBLE_L,  50, 0, 0, 0,   52, 0),
	N( 784,  70, RUMBLE_R,  50, 0, 0, 0,  466, 0),
	N(  52,  50, RUMBLE_L,  50, 0, 0, 0,   82, 0),
	N(  82,  80, RUMBLE_L,  90, 0, 0, 0,   55, 0),
	N(  55, 130, RUMBLE_L, 190, 0, 0, 0,  147, 0),
	N(  52,  30, RUMBLE_L,   0, 0, 0, 0,  104, 0),
	N(  52, 220, RUMBLE_L,  30, 0, 0, 0,    0, 0),
	N( 104, 170, RUMBLE_L, 170, 0, 0, 0,    0, 0),
	N(  98,  20, RUMBLE_L,  20, 0, 0, 0,   52, 0),
};

static const struct puck_note DEFAULT_PAIR[] = {
	N( 523,  50, RUMBLE_R,  40, 0, 0, 2,  247, 0),
	N(  62, 190, RUMBLE_L,   0, 0, 0, 0,   52, 0),
	N(  62,  50, RUMBLE_L,  10, 0, 0, 0,   92, 0),
	N( 247,  80, RUMBLE_R,  30, 0, 0, 0,    0, 0),
	N(  92, 140, RUMBLE_L,  50, 0, 0, 0,    0, 0),
	N( 247,  70, RUMBLE_R,  40, 0, 0, 0, 1661, 0),
	N( 523, 160, RUMBLE_R,   0, 0, 0, 2, 1480, 0),
	N( 523,  90, RUMBLE_R,  90, 0, 0, 0,  311, 0),
	N( 311, 170, RUMBLE_R,  40, 0, 0, 0,  784, 0),
	N(  62, 110, RUMBLE_L,  10, 0, 0, 0,   92, 0),
	N(  62,  90, RUMBLE_L,  20, 0, 0, 0,   52, 0),
	N(1480, 100, RUMBLE_R,  10, 0, 0, 0,  784, 0),
	N( 277, 450, RUMBLE_R,  60, 0, 0, 0, 1175, 0),
	N(  92,  80, RUMBLE_L,   0, 0, 0, 0,   69, 0),
	N(  52,  80, RUMBLE_L, 130, 0, 0, 0,   69, 0),
	N(1047,  60, RUMBLE_R,  10, 0, 0, 0,  659, 0),
	N(  62,  60, RUMBLE_L,  60, 0, 0, 0,  123, 0),
	N( 123, 120, RUMBLE_L, 120, 0, 0, 0,   62, 0),
	N(  62,  70, RUMBLE_L,  70, 0, 0, 0,  117, 0),
};

static const struct {
	const char *name;
	const struct puck_note *notes;
	uint8_t count;
} CHIMES[PUCK_CHIME_COUNT] = {
	[PUCK_CHIME_WAKE]   = { "wake",   DEFAULT_WAKE,   ARRAY_SIZE(DEFAULT_WAKE) },
	[PUCK_CHIME_DONGLE] = { "dongle", DEFAULT_DONGLE, ARRAY_SIZE(DEFAULT_DONGLE) },
	[PUCK_CHIME_PRO]    = { "pro",    DEFAULT_PRO,    ARRAY_SIZE(DEFAULT_PRO) },
	[PUCK_CHIME_MOUSE]  = { "mouse",  DEFAULT_MOUSE,  ARRAY_SIZE(DEFAULT_MOUSE) },
	[PUCK_CHIME_PRO2]   = { "pro2",   DEFAULT_PRO2,   ARRAY_SIZE(DEFAULT_PRO2) },
	[PUCK_CHIME_PAIR]   = { "pair",   DEFAULT_PAIR,   ARRAY_SIZE(DEFAULT_PAIR) },
};
BUILD_ASSERT(PUCK_CHIME_COUNT <= 6, "switch2_store.c sets aside six chime ids");

/*
 * Older records, read at boot and converted so a chime saved then still plays
 * as it did. Version 1 is from before a note named its haptic, when every note
 * played on the right rumble motor, version 2 from before a note had a wait or
 * an LFO, when each followed the last and there were 16, and version 3 from
 * before a note could vibrate. The stored length is what tells them apart.
 */
#define OLD_MAX_NOTES	16

struct puck_chime_v1 {
	uint8_t version;
	uint8_t count;
	struct {
		uint16_t hz;
		uint16_t ms;
	} notes[OLD_MAX_NOTES];
};

struct puck_chime_v2 {
	uint8_t version;
	uint8_t count;
	struct {
		uint16_t hz;
		uint16_t ms;
		uint8_t haptic;
		uint8_t reserved;
	} notes[OLD_MAX_NOTES];
};

struct puck_chime_v3 {
	uint8_t version;
	uint8_t count;
	struct {
		uint16_t hz;
		uint16_t ms;
		uint16_t wait;
		uint16_t lfo_hz;
		uint8_t haptic;
		uint8_t lfo_depth;
	} notes[PUCK_CHIME_MAX_NOTES];
};

BUILD_ASSERT(sizeof(struct puck_chime_v1) == 66, "version 1 chime layout");
BUILD_ASSERT(sizeof(struct puck_chime_v2) == 98, "version 2 chime layout");
BUILD_ASSERT(sizeof(struct puck_chime_v3) == 322, "version 3 chime layout");
BUILD_ASSERT(sizeof(struct puck_chime) == 450, "version 4 chime layout");

/*
 * The loudest a chime is allowed, which is chime.volume 100. Tuned by ear on
 * the right rumble motor: medium (0) sounded slightly distorted, -16 was clean
 * but a little too quiet, and -8 was right. Volume maps linearly from silent up
 * to this; whether loudness follows gain linearly is not known.
 */
#define CHIME_GAIN_MAX	(-8)

/*
 * How long a stop burst takes to leave. With RF up a slot is polled about every
 * 10.6 ms, so three shots are gone in ~32 ms. The relay holds ONE command per
 * slot and the next one overwrites it, so nothing is queued behind a stop until
 * this has passed.
 */
#define BURST_MS	50

/*
 * The same limit for a single-shot tone: anything queued sooner overwrites it
 * before it goes out. Two polls and some, because the RF thread also blocks
 * while it prints its counters. It is why the notes of a chord start this far
 * apart rather than together.
 */
#define TONE_GAP_MS	25

static struct puck_chime g_chimes[PUCK_CHIME_COUNT];

/* --- the stored chimes -------------------------------------------------- */

const char *puck_chime_name(int id)
{
	return (id >= 0 && id < PUCK_CHIME_COUNT) ? CHIMES[id].name : NULL;
}

int puck_chime_lookup(const char *name)
{
	for (int id = 0; id < PUCK_CHIME_COUNT; id++) {
		if (!strcmp(name, CHIMES[id].name)) {
			return id;
		}
	}
	return -1;
}

void puck_chime_defaults(int id, struct puck_chime *c)
{
	memset(c, 0, sizeof(*c));
	c->version = PUCK_CHIME_VERSION;
	if (id < 0 || id >= PUCK_CHIME_COUNT) {
		return;
	}
	c->count = CHIMES[id].count;
	memcpy(c->notes, CHIMES[id].notes, c->count * sizeof(c->notes[0]));
}

static int reject(char *err, size_t errlen, const char *fmt, ...)
{
	va_list ap;

	if (err && errlen) {
		va_start(ap, fmt);
		vsnprintk(err, errlen, fmt, ap);
		va_end(ap);
	}
	return -EINVAL;
}

/* How long a chime plays, from its first note to the end of the last to stop. */
static uint32_t puck_chime_length(const struct puck_chime *c)
{
	uint32_t start = 0, end = 0;

	for (int i = 0; i < MIN(c->count, PUCK_CHIME_MAX_NOTES); i++) {
		end = MAX(end, start + c->notes[i].ms);
		start += c->notes[i].wait;
	}
	return MAX(end, start);
}

int puck_chime_check(const struct puck_chime *c, char *err, size_t errlen)
{
	uint32_t total;

	if (c->count < 1 || c->count > PUCK_CHIME_MAX_NOTES) {
		return reject(err, errlen, "a chime has 1 to %u notes",
			      PUCK_CHIME_MAX_NOTES);
	}

	for (int i = 0; i < c->count; i++) {
		const struct puck_note *n = &c->notes[i];
		uint16_t ms_min = n->hz ? PUCK_CHIME_MS_MIN
					: PUCK_CHIME_REST_MS_MIN;

		if (n->hz && (n->hz < PUCK_CHIME_HZ_MIN ||
			      n->hz > PUCK_CHIME_HZ_MAX)) {
			return reject(err, errlen,
				      "note %d: %u Hz is outside %u to %u", i + 1,
				      n->hz, PUCK_CHIME_HZ_MIN,
				      PUCK_CHIME_HZ_MAX);
		}
		if (n->hz && !channel_ok(n->haptic)) {
			return reject(err, errlen, "note %d: no haptic %u", i + 1,
				      n->haptic);
		}
		if (n->ms < ms_min || n->ms > PUCK_CHIME_MS_MAX) {
			return reject(err, errlen,
				      "note %d: %u ms is outside %u to %u%s",
				      i + 1, n->ms, ms_min, PUCK_CHIME_MS_MAX,
				      n->hz ? "" : " for a rest");
		}
		if (!n->hz && n->wait != n->ms) {
			return reject(err, errlen,
				      "note %d: a rest waits as long as it lasts",
				      i + 1);
		}
		if (n->wait > PUCK_CHIME_MS_MAX) {
			return reject(err, errlen,
				      "note %d: the next note %u ms later is over "
				      "%u", i + 1, n->wait, PUCK_CHIME_MS_MAX);
		}
		if (n->lfo_hz > PUCK_CHIME_LFO_MAX) {
			return reject(err, errlen,
				      "note %d: an LFO of %u Hz is over %u", i + 1,
				      n->lfo_hz, PUCK_CHIME_LFO_MAX);
		}
		if (n->vibrate > PUCK_CHIME_VIBRATE_MAX) {
			return reject(err, errlen, "note %d: vibrate is 0 to %u",
				      i + 1, PUCK_CHIME_VIBRATE_MAX);
		}
		if (n->to_hz && (n->to_hz < PUCK_CHIME_HZ_MIN ||
				 n->to_hz > PUCK_CHIME_HZ_MAX)) {
			return reject(err, errlen,
				      "note %d: a slide to %u Hz is outside %u to %u",
				      i + 1, n->to_hz, PUCK_CHIME_HZ_MIN,
				      PUCK_CHIME_HZ_MAX);
		}
		if (n->to_hz && n->lfo_hz && n->lfo_depth) {
			return reject(err, errlen,
				      "note %d: a slide cannot have an LFO", i + 1);
		}
		if (n->strength < PUCK_CHIME_STRENGTH_MIN ||
		    n->strength > PUCK_CHIME_STRENGTH_MAX) {
			return reject(err, errlen, "note %d: strength is %d to +%d",
				      i + 1, PUCK_CHIME_STRENGTH_MIN,
				      PUCK_CHIME_STRENGTH_MAX);
		}
	}

	total = puck_chime_length(c);
	if (total > PUCK_CHIME_TOTAL_MS_MAX) {
		return reject(err, errlen, "the chime is %u ms, over the %u limit",
			      total, PUCK_CHIME_TOTAL_MS_MAX);
	}
	return 0;
}

/* One decimal number up to 65535, advancing *s past it. */
static bool parse_u16(const char **s, uint16_t *out)
{
	const char *p = *s;
	uint32_t v = 0;

	if (*p < '0' || *p > '9') {
		return false;
	}
	while (*p >= '0' && *p <= '9') {
		v = v * 10u + (uint32_t)(*p - '0');
		if (v > 0xFFFF) {
			return false;
		}
		p++;
	}
	*out = (uint16_t)v;
	*s = p;
	return true;
}

int puck_chime_parse(const char *s, struct puck_chime *c, char *err,
		     size_t errlen)
{
	memset(c, 0, sizeof(*c));
	c->version = PUCK_CHIME_VERSION;

	for (;;) {
		struct puck_note n = { .haptic = PUCK_CHIME_CHANNEL_DEFAULT };
		/* haptic, wait, lfo_hz, lfo_depth, vibrate, to_hz, strength, each
		 * after a colon. Only strength may be negative.
		 */
		uint16_t opt[7];
		bool neg = false;
		int nopt = 0;

		while (*s == ' ') {
			s++;
		}
		if (!*s) {
			break;
		}
		if (c->count == PUCK_CHIME_MAX_NOTES) {
			return reject(err, errlen, "more than %u notes",
				      PUCK_CHIME_MAX_NOTES);
		}
		if (!parse_u16(&s, &n.hz) || *s != ':') {
			return reject(err, errlen, "note %u: expected hz:ms",
				      c->count + 1);
		}
		s++;
		if (!parse_u16(&s, &n.ms)) {
			return reject(err, errlen, "note %u: expected hz:ms",
				      c->count + 1);
		}
		while (*s == ':' && nopt < (int)ARRAY_SIZE(opt)) {
			s++;
			if (nopt == 6 && *s == '-') {
				neg = true;
				s++;
			}
			if (!parse_u16(&s, &opt[nopt])) {
				return reject(err, errlen,
					      "note %u: expected a number after "
					      "colon %d", c->count + 1, nopt + 2);
			}
			nopt++;
		}
		if (*s && *s != ' ') {
			return reject(err, errlen,
				      "note %u: expected hz:ms[:haptic[:wait[:lfo"
				      "[:depth[:vibrate[:to[:strength]]]]]]]",
				      c->count + 1);
		}
		if ((nopt > 0 && opt[0] > 0xFF) || (nopt > 3 && opt[3] > 0xFF) ||
		    (nopt > 4 && opt[4] > 0xFF) || (nopt > 6 && opt[6] > 127)) {
			return reject(err, errlen, "note %u: a haptic, a depth and "
				      "a vibrate are 0 to 255, a strength -127 to 127",
				      c->count + 1);
		}
		n.haptic = nopt > 0 ? (uint8_t)opt[0] : PUCK_CHIME_CHANNEL_DEFAULT;
		n.wait = nopt > 1 ? opt[1] : n.ms;
		n.lfo_hz = nopt > 2 ? opt[2] : 0;
		n.lfo_depth = nopt > 3 ? (uint8_t)opt[3] : 0;
		n.vibrate = nopt > 4 ? (uint8_t)opt[4] : 0;
		n.to_hz = nopt > 5 ? opt[5] : 0;
		n.strength = nopt > 6 ? (int8_t)(neg ? -(int)opt[6] : opt[6]) : 0;
		c->notes[c->count++] = n;
	}

	return puck_chime_check(c, err, errlen);
}

/* A stored chime, converted from an older version if that is what was saved. */
static bool load_stored(int id, struct puck_chime *c)
{
	/* Static: the largest is 322 bytes, and this runs once at boot. */
	static union {
		struct puck_chime_v1 v1;
		struct puck_chime_v2 v2;
		struct puck_chime_v3 v3;
	} old;

	if (switch2_store_load_chime(id, c, sizeof(*c))) {
		return true;
	}

	memset(c, 0, sizeof(*c));
	c->version = PUCK_CHIME_VERSION;

	if (switch2_store_load_chime(id, &old.v3, sizeof(old.v3)) &&
	    old.v3.version == 3) {
		c->count = MIN(old.v3.count, PUCK_CHIME_MAX_NOTES);
		for (int i = 0; i < c->count; i++) {
			c->notes[i].hz = old.v3.notes[i].hz;
			c->notes[i].ms = old.v3.notes[i].ms;
			c->notes[i].wait = old.v3.notes[i].wait;
			c->notes[i].lfo_hz = old.v3.notes[i].lfo_hz;
			c->notes[i].haptic = old.v3.notes[i].haptic;
			c->notes[i].lfo_depth = old.v3.notes[i].lfo_depth;
		}
		return true;
	}

	if (switch2_store_load_chime(id, &old.v2, sizeof(old.v2)) &&
	    old.v2.version == 2) {
		c->count = MIN(old.v2.count, OLD_MAX_NOTES);
		for (int i = 0; i < c->count; i++) {
			c->notes[i].hz = old.v2.notes[i].hz;
			c->notes[i].ms = old.v2.notes[i].ms;
			c->notes[i].wait = old.v2.notes[i].ms;
			c->notes[i].haptic = old.v2.notes[i].haptic;
		}
		return true;
	}

	if (!switch2_store_load_chime(id, &old.v1, sizeof(old.v1)) ||
	    old.v1.version != 1) {
		return false;
	}
	c->count = MIN(old.v1.count, OLD_MAX_NOTES);
	for (int i = 0; i < c->count; i++) {
		c->notes[i].hz = old.v1.notes[i].hz;
		c->notes[i].ms = old.v1.notes[i].ms;
		c->notes[i].wait = old.v1.notes[i].ms;
		c->notes[i].haptic = PUCK_CHIME_CHANNEL_DEFAULT;
	}
	printk("chime: %s was saved before notes had a haptic: all on the "
	       "default\n", CHIMES[id].name);
	return true;
}

void puck_chime_init(void)
{
	static struct puck_chime stored;

	for (int id = 0; id < PUCK_CHIME_COUNT; id++) {
		puck_chime_defaults(id, &g_chimes[id]);

		if (!load_stored(id, &stored)) {
			continue;	/* never edited: the default */
		}

		/*
		 * A record this build would refuse came from one with other
		 * limits. Playing notes the page could never have sent is worse
		 * than the default.
		 */
		if (stored.version != PUCK_CHIME_VERSION ||
		    puck_chime_check(&stored, NULL, 0)) {
			printk("chime: stored %s chime is not usable: using the "
			       "default\n", CHIMES[id].name);
			continue;
		}

		g_chimes[id] = stored;
		printk("chime: %s, %u notes loaded\n", CHIMES[id].name,
		       stored.count);
	}
}

const struct puck_chime *puck_chime_get(int id)
{
	return (id >= 0 && id < PUCK_CHIME_COUNT) ? &g_chimes[id] : NULL;
}

int puck_chime_set(int id, const struct puck_chime *c)
{
	if (id < 0 || id >= PUCK_CHIME_COUNT || puck_chime_check(c, NULL, 0)) {
		return -EINVAL;
	}

	g_chimes[id] = *c;
	g_chimes[id].version = PUCK_CHIME_VERSION;
	return switch2_store_save_chime(id, &g_chimes[id], sizeof(g_chimes[id]));
}

int8_t puck_chime_gain(void)
{
	int32_t span = CHIME_GAIN_MAX - PUCK_HAPTIC_GAIN_SILENT;
	int32_t vol = MIN(g_cfg.chime_volume, 100);

	return (int8_t)(PUCK_HAPTIC_GAIN_SILENT + (span * vol + 50) / 100);
}

/* --- the player --------------------------------------------------------- */

/*
 * A chime is planned into commands before it plays, one per relay, because the
 * relay carries one at a time. Each command waits `ms` before the next is sent.
 */
enum { ACT_TONE, ACT_STOP, ACT_WAIT };

struct action {
	uint8_t op;
	uint8_t haptic;
	uint8_t lfo_depth;
	int8_t strength;	/* dB on the chime's gain */
	uint16_t hz;
	uint16_t to_hz;		/* a sweep's end, or 0 for a tone */
	uint16_t len;		/* a tone's duration */
	uint16_t lfo_hz;
	uint16_t ms;
};

/* Lead and closing stops on every haptic, two tones a note at most (its own and
 * its vibration), and the wait for the last note to end.
 */
#define MAX_ACTIONS	(2 * ARRAY_SIZE(CHANNELS) + 2 * PUCK_CHIME_MAX_NOTES + 1)

static atomic_t g_busy;
static int g_slot;
static int8_t g_gain;
static struct action g_actions[MAX_ACTIONS];
static int g_nactions;
static int g_next;
static void (*g_done)(void);

static void step_fn(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(g_step_work, step_fn);

static struct action *push(uint8_t op, uint8_t haptic, int ms)
{
	if (g_nactions >= MAX_ACTIONS) {
		return NULL;
	}
	g_actions[g_nactions] = (struct action){
		.op = op, .haptic = haptic, .ms = (uint16_t)MAX(ms, 1),
	};
	return &g_actions[g_nactions++];
}

static void plan(const struct puck_chime *c)
{
	uint32_t used = 0;	/* a bit per haptic that plays a note */
	int count = MIN(c->count, PUCK_CHIME_MAX_NOTES);
	struct action *prev = NULL;	/* the last tone, to set its wait */
	int32_t start = 0;	/* when each note should start, from the first */
	int32_t sent = 0;	/* when the last tone actually goes out */
	int32_t end = 0;	/* when the last note to stop has stopped */

	g_nactions = 0;

	for (int i = 0; i < count; i++) {
		const struct puck_note *n = &c->notes[i];

		if (n->hz) {
			used |= BIT(n->haptic);
			if (n->vibrate) {
				used |= BIT(puck_chime_vibrate_haptic(n->haptic));
			}
		}
	}

	/* Stops lead, on every haptic the chime uses. SteamHapticsSinger found
	 * the rumble motors could reboot the controller on a note with nothing
	 * stopped before it.
	 */
	for (int h = 0; h < 8; h++) {
		if (used & BIT(h)) {
			push(ACT_STOP, h, BURST_MS);
		}
	}

	/*
	 * Tones end themselves, so nothing is stopped between notes. A tone
	 * within TONE_GAP_MS of the last goes out late and that much shorter,
	 * so it still ends on time. A new tone replaces one still sounding on
	 * its haptic. A note's vibration is a second tone, like a chord note.
	 */
	for (int i = 0; i < count; i++) {
		const struct puck_note *n = &c->notes[i];

		for (int k = 0; n->hz && k < (n->vibrate ? 2 : 1); k++) {
			int32_t at = prev ? MAX(start, sent + TONE_GAP_MS) : start;
			bool rough = n->vibrate == 2;
			struct action *a;

			if (prev) {
				prev->ms = (uint16_t)(at - sent);
			} else if (start > 0) {
				push(ACT_WAIT, 0, start);	/* rests lead */
			}
			a = push(ACT_TONE, k ? puck_chime_vibrate_haptic(n->haptic)
					     : n->haptic, 1);
			if (a) {
				a->hz = k ? VIBRATE_HZ : n->hz;
				a->to_hz = k ? 0 : n->to_hz;
				a->strength = n->strength;
				a->len = (uint16_t)MAX((int32_t)n->ms - (at - start),
						       PUCK_CHIME_MS_MIN);
				a->lfo_hz = k ? (rough ? VIBRATE_ROUGH_LFO_HZ : 0)
					      : n->lfo_hz;
				a->lfo_depth = k ? (rough ? VIBRATE_ROUGH_DEPTH : 0)
						 : n->lfo_depth;
				prev = a;
				sent = at;
				end = MAX(end, at + a->len);
			}
		}
		start += n->wait;
		end = MAX(end, start);
	}

	/* The last tone waits until every note has ended, rests included, and
	 * long enough to go out before the closing stops.
	 */
	if (prev) {
		prev->ms = (uint16_t)MAX(end - sent, TONE_GAP_MS);
	} else {
		push(ACT_WAIT, 0, end);
	}

	/* Stops close, on every haptic used, in case a tone was lost and an
	 * older one is still sounding.
	 */
	for (int h = 0; h < 8; h++) {
		if (used & BIT(h)) {
			push(ACT_STOP, h, BURST_MS);
		}
	}
}

/*
 * One command per run, paced by the work queue rather than by sleeping, so the
 * chime never holds up anything else queued there.
 */
static void step_fn(struct k_work *work)
{
	const struct action *a;

	ARG_UNUSED(work);

	if (g_next >= g_nactions) {
		void (*done)(void) = g_done;

		atomic_set(&g_busy, 0);
		if (done) {
			done();
		}
		return;
	}

	a = &g_actions[g_next++];
	if (a->op == ACT_TONE) {
		/* Never past medium: the senders clamp it too. */
		int8_t gain = (int8_t)CLAMP(g_gain + a->strength,
					    PUCK_HAPTIC_GAIN_SILENT,
					    PUCK_HAPTIC_GAIN_MEDIUM);

		if (a->to_hz) {
			puck_haptic_sweep(g_slot, a->haptic, a->hz, a->to_hz, gain,
					  a->len);
		} else {
			puck_haptic_tone(g_slot, a->haptic, a->hz, gain, a->len,
					 a->lfo_hz, a->lfo_depth);
		}
	} else if (a->op == ACT_STOP) {
		puck_haptic_stop(g_slot, a->haptic);
	}
	k_work_schedule(&g_step_work, K_MSEC(a->ms));
}

int puck_melody_play(int slot, const struct puck_chime *c, int8_t gain,
		     void (*done)(void))
{
	if (!atomic_cas(&g_busy, 0, 1)) {
		return -EBUSY;
	}

	g_slot = slot;
	g_gain = gain;
	g_done = done;
	plan(c);
	g_next = 0;
	printk("chime: slot%d, %u notes as %d commands, gain %d\n", slot,
	       c->count, g_nactions, gain);
	k_work_schedule(&g_step_work, K_NO_WAIT);
	return 0;
}

int puck_melody_play_chime(int id, int slot, void (*done)(void))
{
	if (id < 0 || id >= PUCK_CHIME_COUNT) {
		return -EINVAL;
	}
	return puck_melody_play(slot, &g_chimes[id], puck_chime_gain(), done);
}

int puck_melody_play_wake(int slot, void (*done)(void))
{
	return puck_melody_play_chime(PUCK_CHIME_WAKE, slot, done);
}

bool puck_melody_busy(void)
{
	return atomic_get(&g_busy) != 0;
}
