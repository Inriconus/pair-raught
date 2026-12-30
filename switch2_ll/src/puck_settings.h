/*
 * Everything about the puck that a person might reasonably want to change.
 *
 * ONE VERSIONED STRUCT, ONE NVS ID. Settings arrive in batches over time, and a
 * cell-per-setting scheme means a growing pile of ids, partial writes, and no
 * way to tell a missing setting from a zero one. A single record with a version
 * byte upgrades cleanly: an older struct is recognised, its known fields kept,
 * and the rest filled from defaults.
 *
 * These exist because the alternative is a serial console, which this project's
 * own notes call a developer affordance rather than a product one. Someone
 * building a puck for another person needs to set the wake behaviour and put it
 * in pairing mode without a terminal.
 *
 * Defaults started as the values the firmware shipped with as constants.
 * Version 7 shortened the wake timing; see puck_settings_defaults().
 */

#ifndef PUCK_SETTINGS_H
#define PUCK_SETTINGS_H

#include <stdint.h>
#include <stdbool.h>

/*
 * New fields come out of reserved[], since a record is only read back if its
 * length matches. An older record reads 0 in them, so loading sets defaults.
 *
 *   3 to 5  wake_sound, chime_volume, mode_sound
 *   6       usb_pro2
 *   7       faster press timing, settle and QAM hold; old defaults move over
 *   8       back paddles and QAM mapped by default where still unmapped
 *   9       face_by_position, zero by default
 *   10      usb_pro2_mouse, the last reserved byte. The next field grows
 *           the record, which needs a load that accepts the shorter one.
 *   11      usb_type in that byte, usb_pro2_mouse unused again
 *   12      the reported firmware versions, in the old unlock_mask
 *   13      the Pro Controller 2's major version, in the byte before them
 *   14      all three moved to struct puck_fw, the bytes unused
 *   15      rf_channel in the old usb_pro2_mouse byte
 *   16      gyro_gain in the bytes 14 left unused
 *   17      pad_sticks in the padding byte at the end
 *   18      gyro_gain in tenths over a 1.25 base, the old defaults moved
 *   19      gyro_gain is 1:1 at 10, older gains reset
 */
#define PUCK_SETTINGS_VERSION 19

struct puck_settings {
	uint8_t version;

	/* --- waking a sleeping console ------------------------------------ */
	uint8_t wake_enabled;		/* 0 = the chord does nothing */
	uint8_t unlock_enabled;		/* 0 = wake, but do not press anything,
					 * 1 = press over BLE, 2 and 3 = the
					 * wake test, press over USB */
	/*
	 * Versions 12 and 13 kept the reported firmware here, where unlock_mask
	 * was. It moved to struct puck_fw in 14, which needed more room.
	 * From 16, the gyro gain over USB, pitch, roll and yaw, for the
	 * Pro Controller 2 and the Joy-Con pair's right half. In tenths from 18.
	 */
	uint8_t gyro_gain[3];
	uint8_t unlock_presses;		/* how many times to press it */
	uint8_t unlock_delay;		/* reports to wait for the lock screen */
	uint8_t unlock_down;		/* reports a press is held */
	uint8_t unlock_up;		/* reports between presses */
	uint8_t unlock_settle;		/* reports to hold before letting go */
	uint8_t wake_giveup_s;		/* give up and return to RF after this */

	/* --- chords ------------------------------------------------------- */
	uint16_t chord_hold_ms;		/* power-off and mode chords */
	uint16_t wake_hold_ms;		/* the QAM wake button */

	/* --- trackpad mouse ----------------------------------------------- */
	uint8_t mouse_div;		/* pad units per pixel; lower = faster */
	uint8_t mouse_fric;		/* % glide kept per pass after release */

	/* --- haptics ------------------------------------------------------ */
	uint8_t rumble_enabled;
	uint8_t rumble_scale_pct;	/* 200 = the Arduino build's default */

	/*
	 * --- how the pad LOOKS on the console -----------------------------
	 *
	 * The console reads these during its handshake, from the SPI block at
	 * 0x6050, and the device-info reply points it there. Four RGB triples:
	 * body, buttons, left grip, right grip.
	 */
	uint8_t col_body[3];
	uint8_t col_buttons[3];
	uint8_t col_grip_l[3];
	uint8_t col_grip_r[3];

	/*
	 * --- extra buttons ------------------------------------------------
	 *
	 * The four back paddles and QAM have no Pro Controller equivalent, so
	 * each carries a target instead: an index into PAD_TARGETS (0 = leave
	 * it unmapped). This is what the Arduino build resolves through
	 * per-user remap codes; here the choice is simply stored.
	 */
	uint8_t map_l4, map_r4, map_l5, map_r5, map_qam;

	/*
	 * --- chimes, versions 3 to 5 --------------------------------------
	 *
	 * Their notes are records of their own: see puck_melody.h.
	 */
	uint8_t wake_sound;		/* 1 = the wake chime before a wake */
	uint8_t chime_volume;		/* 0..100 for every chime, 100 the
					 * loudest that played clean */
	uint8_t mode_sound;		/* 1 = a chime before the mode chord
					 * reboots into another identity */

	/*
	 * --- version 11 (the byte that was usb_pro2 from version 6) --------
	 *
	 * The controller type, PUCK_TYPE_*, kept until a chord or the config
	 * page picks another. A version 10 usb_pro2 = 1 becomes the Pro
	 * Controller 2, and 0 the Pro Controller with its mouse.
	 */
	uint8_t usb_type;

	/*
	 * --- version 9 ----------------------------------------------------
	 *
	 * How the face buttons reach the console. 0, BY LABEL, A is A. 1, BY
	 * POSITION, each does what the button in its place on a Nintendo
	 * controller does, so the bottom one is B.
	 */
	uint8_t face_by_position;

	/*
	 * --- version 15 (the byte that was usb_pro2_mouse in 10) -----------
	 *
	 * The RF session channel, 2400 + N MHz, which the beacon hands the
	 * Steam Controller. 18 is inside Wi-Fi channel 1, so a busy network
	 * there costs replies; another channel can be clearer.
	 */
	uint8_t rf_channel;

	/*
	 * --- version 17 (the record's padding byte, so its size holds) -----
	 *
	 * As the Pro Controller 2, a touched trackpad moves its side's stick
	 * to where the thumb is. 0 by default.
	 */
	uint8_t pad_sticks;
};

/* The controller types, g_cfg.usb_type. */
#define PUCK_TYPE_PRO1		0	/* Switch 1 Pro Controller */
#define PUCK_TYPE_PRO1_MOUSE	1	/* the same, with the trackpad as a USB mouse */
#define PUCK_TYPE_PRO2		2	/* Switch 2 Pro Controller */
#define PUCK_TYPE_PAIR		3	/* Joy-Con pair: right on USB, left on BLE */
#define PUCK_TYPE_MAX		PUCK_TYPE_PAIR

/* A type's name for logs and the console. */
const char *puck_settings_type_name(uint8_t type);

/*
 * THE COLORS OF THE NEWER TYPES, a record of their own (the settings record
 * is full). Each is the four triples a Switch 2 controller's info block
 * carries at 0x13000 + 25: body, buttons, then a highlight (the accent bar
 * on a Joy-Con) and the grips. The Switch 1 Pro Controller's are col_body
 * and col_buttons above: the console uses only those two of its four.
 */
#define PUCK_COLORS_VERSION 1

#define COL_BODY	0
#define COL_BUTTONS	1
#define COL_HIGHLIGHT	2
#define COL_GRIP	3

struct puck_colors {
	uint8_t version;
	uint8_t pro2[4][3];
	uint8_t jc_l[4][3];
	uint8_t jc_r[4][3];
};

extern struct puck_colors g_col;

/*
 * The firmware version the console is told, major, minor and build, over
 * USB and BLE. Accepting a console's update offer raises it. A record of
 * its own, as the colors.
 */
#define PUCK_FW_VERSION 1

struct puck_fw {
	uint8_t version;
	uint8_t pro2[3];
	uint8_t jc[3];
};

extern struct puck_fw g_fw;

/* The live settings. Read freely; change through puck_settings_save(). */
extern struct puck_settings g_cfg;

/*
 * Load from NVS into g_cfg, falling back to defaults for anything a older
 * version did not have. Call once at boot, before anything reads g_cfg.
 */
void puck_settings_init(void);

/* Persist g_cfg. Returns 0 on success. */
int puck_settings_save(void);

/* Restore every field to its shipped default (does not save). */
void puck_settings_defaults(struct puck_settings *s);

/* Print the current settings. Bound to console key 'c'. */
void puck_settings_dump(void);

/*
 * Handle one .$. command line (without the .$.). Replies are wrapped in
 * <<<CFG / CFG>>> markers so a UI can find them among the running firmware.s
 * log output, which never stops.
 */
void puck_settings_command(char *line);

/*
 * The Pro Controller button bit a mapping target selects, or 0 for "none".
 * Targets are indices into the table the config surface offers, so the
 * firmware stays the single authority on what a mapping may be set to.
 */
uint32_t puck_settings_pad_bit(uint8_t target);

#endif /* PUCK_SETTINGS_H */
