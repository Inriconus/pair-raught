/*
 * Tones on the Steam Controller's haptics, and the chimes the puck plays.
 *
 * The controller plays a pitch on any of its four haptics when sent output
 * report 0x83, the command SteamHapticsSinger uses to play notes on a Steam
 * Controller (2026) (BSD 3-clause, github.com/CrazyCritic89/SteamHapticsSinger).
 * The puck relays it over RF like any other haptic. Tones on a trackpad and on
 * a rumble motor have both been heard through it, at the same pitch and with a
 * different tonal quality.
 */

#ifndef PUCK_MELODY_H
#define PUCK_MELODY_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/* Which haptic plays a tone. There is no haptic 2. */
#define PUCK_HAPTIC_PAD_L	0
#define PUCK_HAPTIC_PAD_R	1
#define PUCK_HAPTIC_RUMBLE_L	3
#define PUCK_HAPTIC_RUMBLE_R	4

/* Gain is signed: 0 is medium and -128 is silent. */
#define PUCK_HAPTIC_GAIN_MEDIUM	0
#define PUCK_HAPTIC_GAIN_SILENT	(-128)

/*
 * Start a tone on one haptic for ms, after which the controller ends it on its
 * own. lfo_hz and lfo_depth (0 for none) pulse its loudness: slowly a tremolo,
 * and fast enough it adds pitches either side of the note. Gain above medium is
 * clamped to medium: SteamHapticsSinger warns full gain may damage actuators.
 */
void puck_haptic_tone(int slot, uint8_t haptic, uint16_t hz, int8_t gain,
		      uint16_t ms, uint16_t lfo_hz, uint8_t lfo_depth);

/*
 * Slide a tone from one pitch to another over ms, on a log scale, so it climbs
 * slowly at the bottom and fast at the top. The controller ends it on its own.
 * Heard working. No LFO: the command has none.
 */
void puck_haptic_sweep(int slot, uint8_t haptic, uint16_t from_hz,
		       uint16_t to_hz, int8_t gain, uint16_t ms);

/* Stop one haptic. Sent as a burst, because a lost stop leaves it playing. */
void puck_haptic_stop(int slot, uint8_t haptic);

/*
 * THE CHIMES, each stored as its own record and edited from the config page.
 * The limits are both what the firmware accepts and what the page is told
 * ($chime <name> get), so the page never carries its own copy.
 *
 * Each note sounds for ms, and the next one starts wait ms after it does. A
 * wait of 0 starts the next note with it, a chord across haptics, and a wait
 * longer than ms leaves a gap. hz 0 is a rest: nothing sounds, and the next
 * note starts ms later.
 *
 * A note that vibrates brings a low buzz on the other rumble motor for as long
 * as it sounds. The controller's own rumble cannot do it: any tone, on any
 * haptic, was felt to cut it off, where two tones on two haptics play together.
 *
 * A note with a to_hz slides there from hz over its length, and its strength
 * is dB on top of the chime volume, never past medium.
 */
enum puck_chime_id {
	PUCK_CHIME_WAKE,	/* the QAM hold, before the wake */
	PUCK_CHIME_DONGLE,	/* the mode chord, before rebooting as the dongle */
	PUCK_CHIME_PRO,		/* the mode chord, before rebooting as Pro */
	PUCK_CHIME_MOUSE,	/* the mouse chord, before rebooting with the mouse */
	PUCK_CHIME_PRO2,	/* the Pro 2 chord, before rebooting as Pro 2 */
	PUCK_CHIME_PAIR,	/* the pair chord, before rebooting as Joy-Cons */
	PUCK_CHIME_COUNT,	/* at most 6: the ids switch2_store.c sets aside */
};

/*
 * 2 gave every note a haptic, 3 a wait and an LFO, with room for 32 notes, and
 * 4 a vibration, a slide and a strength. Older records still load: see
 * puck_melody.c.
 */
#define PUCK_CHIME_VERSION	4
#define PUCK_CHIME_MAX_NOTES	32
#define PUCK_CHIME_HZ_MIN	50
#define PUCK_CHIME_HZ_MAX	2000
#define PUCK_CHIME_MS_MIN	20
#define PUCK_CHIME_REST_MS_MIN	20
#define PUCK_CHIME_MS_MAX	2000	/* a charge-up wants more than a second */
#define PUCK_CHIME_LFO_MAX	1000
#define PUCK_CHIME_DEPTH_MAX	255
#define PUCK_CHIME_VIBRATE_MAX	2	/* off, smooth, rough */
/* A note's strength, dB on the chime volume. +8 takes volume 100 to medium. */
#define PUCK_CHIME_STRENGTH_MIN	(-24)
#define PUCK_CHIME_STRENGTH_MAX	8
#define PUCK_CHIME_TOTAL_MS_MAX	8000	/* whatever follows waits for all of it */

/* The haptic a note plays on when it does not say. */
#define PUCK_CHIME_CHANNEL_DEFAULT	PUCK_HAPTIC_RUMBLE_R

struct puck_note {
	uint16_t hz;
	uint16_t ms;		/* how long it sounds */
	uint16_t wait;		/* from its start to the next note's; a rest's is ms */
	uint16_t lfo_hz;	/* 0 for none */
	uint8_t haptic;		/* PUCK_HAPTIC_*; ignored for a rest */
	uint8_t lfo_depth;
	uint8_t vibrate;	/* 0 off, 1 smooth, 2 rough; ignored for a rest */
	int8_t strength;	/* dB on the chime volume */
	uint16_t to_hz;		/* slides here over ms; 0 holds hz */
};

struct puck_chime {
	uint8_t version;
	uint8_t count;
	struct puck_note notes[PUCK_CHIME_MAX_NOTES];
};

/* The haptics a note may play on, the default first. Returns how many. */
size_t puck_chime_channels(const uint8_t **list);

/* A chime's name in the config protocol, or NULL for an id out of range. */
const char *puck_chime_name(int id);

/* The id for a name, or -1. */
int puck_chime_lookup(const char *name);

/* Load every stored chime, or its default. The store must be mounted. */
void puck_chime_init(void);

/* A chime as it will play, or NULL for an id out of range. */
const struct puck_chime *puck_chime_get(int id);

/* Fill *c with a chime's default. */
void puck_chime_defaults(int id, struct puck_chime *c);

/* Check a chime against the limits. Returns 0, or -EINVAL with a reason in err
 * (which may be NULL).
 */
int puck_chime_check(const struct puck_chime *c, char *err, size_t errlen);

/* Parse "hz:ms[:haptic[:wait[:lfo_hz[:lfo_depth[:vibrate[:to_hz[:strength]]]]]]]
 * ..." into *c and check it. A note without a haptic plays on the default,
 * without a wait the next note follows when it ends, and without the rest it is
 * a plain tone at the chime volume. strength may be negative. Returns 0, or
 * -EINVAL with a reason in err.
 */
int puck_chime_parse(const char *s, struct puck_chime *c, char *err,
		     size_t errlen);

/* Make *c a chime and persist it. Returns 0, -EINVAL for a bad id or a chime
 * that fails the checks, or -EIO if it could not be saved (it still plays until
 * reboot).
 */
int puck_chime_set(int id, const struct puck_chime *c);

/* chime.volume as a tone gain, shared by every chime: 0 is silent, 100 the
 * loudest that played clean.
 */
int8_t puck_chime_gain(void);

/*
 * Play a chime on a slot at a gain, then call done() from the system work queue
 * once its last stop has left. The chime is planned into commands before this
 * returns, so *c may change afterwards. Returns 0 if it started, or -EBUSY
 * while a chime is already playing, in which case done() is never called.
 *
 * RF has to own the radio for the whole chime: nothing reaches the controller
 * over BLE.
 */
int puck_melody_play(int slot, const struct puck_chime *c, int8_t gain,
		     void (*done)(void));

/* A stored chime at the configured volume. -EINVAL for an id out of range. */
int puck_melody_play_chime(int id, int slot, void (*done)(void));

/* The wake chime at the configured volume. */
int puck_melody_play_wake(int slot, void (*done)(void));

/* Whether a chime is playing. */
bool puck_melody_busy(void);

#endif /* PUCK_MELODY_H */
