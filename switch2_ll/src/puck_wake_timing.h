/*
 * Wake timing: where the time goes between a QAM hold and the controller
 * answering on RF again.
 *
 * Each step is stamped with k_uptime_get_32(), cheap enough for the radio
 * paths, and printed and saved later from the workqueue. The record is kept
 * in NVS. On a PC, press 'l' or read the copy printed at boot.
 */

#ifndef PUCK_WAKE_TIMING_H
#define PUCK_WAKE_TIMING_H

#include <stdbool.h>
#include <stdint.h>

/* Ordered as a wake normally runs. The values are the record's layout. */
enum wake_mark {
	WT_BLE_UP,	/* advertising with the wake byte set */
	WT_CONNECTED,	/* the console opened a link */
	WT_ENCRYPTED,	/* the link is encrypted */
	WT_STREAM,	/* the report stream opened */
	WT_UNLOCK,	/* first unlock press goes out */
	WT_RELEASE,	/* unlock done, handover to RF requested */
	WT_RF_UP,	/* the radio belongs to RF again */
	WT_RF_LIVE,	/* the controller answered a poll */
	WT_COUNT
};

/* QAM hold has completed and the wake is accepted. Stamps time zero. */
void wake_timing_start(void);

/* Stamp a step. Only the first stamp of each step in a wake is kept. */
void wake_timing_mark(enum wake_mark m);

/*
 * The console wrote to this attribute (an ATT write or a CCCD change). The
 * first few of each wake are kept with their times, to find what the console
 * sends when its lock screen is up, so the unlock can start on that rather
 * than on a fixed delay.
 */
void wake_timing_write(uint16_t handle);

/* Print the last saved record, and the boot records below. */
void wake_timing_dump(void);

/*
 * Boot records: what USB and the radio did during each of the last three
 * boots, saved to NVS, so a power cut shows up as a boot of its own.
 *
 * A console that cuts power to sleep leaves a boot with no "configured"
 * event. One that keeps power leaves a "suspended" event and no new boot.
 */
#define BOOT_EV_RF_UP  0xF0	/* the radio went to RF */
#define BOOT_EV_BLE_UP 0xF1	/* the radio went to BLE */
#define BOOT_EV_DETACH_JC  0xF2	/* left the bus, to come back as a Joy-Con */
#define BOOT_EV_DETACH_PRO 0xF3	/* left the bus, to come back as a Pro 2 */
#define BOOT_EV_ATTACH     0xF4	/* back on the bus after a detach */
#define BOOT_EV_DETACH_DARK 0xE7	/* left the bus, the controller off */
#define BOOT_EV_WOKE_BOOT  0xE5	/* booted with a wake in flight, power was cut */
#define BOOT_EV_USB_UNLOCK 0xE4	/* the wake test pressed B over USB */
#define BOOT_EV_WAKE_REFUSED 0xE3	/* a wake hold while the console was awake */
#define BOOT_EV_PRO1_REPLUG  0xE2	/* configured with no handshake, replugged */
#define BOOT_EV_USB_HELD     0xE1	/* off the bus until the controller answers */
#define BOOT_EV_BLE_CONN   0xF5	/* a BLE central connected */
#define BOOT_EV_BLE_STREAM 0xF6	/* the console opened the BLE report stream */
#define BOOT_EV_BLE_REG    0xF7	/* registration over BLE completed */
#define BOOT_EV_BLE_DISC   0xF8	/* the BLE link went down */
#define BOOT_EV_BLE_PAIRING   0xF9	/* the console began a pairing ceremony */
#define BOOT_EV_BLE_ENCRYPTED 0xFA	/* the BLE link was encrypted */
#define BOOT_EV_BLE_PARAMS 0xFB	/* a value, not a time: see boot_record_params() */
#define BOOT_EV_PREV_FAULT 0xFC	/* a value: the boot before faulted, see
				 * boot_record_prev_fault()
				 */
#define BOOT_EV_RF_SHARED  0xFD	/* the controller first answered, sharing */
#define BOOT_EV_RF_COUNTS  0xFE	/* a value: RF polls and replies so far */
#define BOOT_EV_BLE_REASON 0xEF	/* a value: why the BLE link went down */
#define BOOT_EV_COMMAND    0xEE	/* a value: see boot_record_command() */
#define BOOT_EV_MEMREAD    0xED	/* a value: see boot_record_memory_read() */
#define BOOT_EV_FAULT_PC   0xEC	/* a value: see boot_record_fault_addr() */
#define BOOT_EV_FAULT_LR   0xEB	/* a value: see boot_record_fault_addr() */
#define BOOT_EV_BLE_STALL  0xEA	/* a value: see boot_record_ble_stall() */
#define BOOT_EV_RF_STALL   0xE9	/* a value: see boot_record_rf_stall() */
#define BOOT_EV_RF_CRC     0xE8	/* a value: see boot_record_rf_crc() */
#define BOOT_EV_RF_CUT     0xE6	/* a value: see boot_record_rf_cut() */

/* Once per boot, after storage is mounted. */
void boot_record_init(void);

/* Save the records now if any are waiting, held while BLE shared the radio. */
void boot_record_flush(void);

/* Save what a wake hold saw at once, for 'l'. Kept apart from the boot
 * records, which the Joy-Con pair holds back and a wake's reboots push out.
 */
void wake_check_record(uint8_t mode, bool configured, bool suspended,
		       bool streaming, bool refused);

/* A usbd_msg_type, or one of BOOT_EV_*. Call from thread context. */
void boot_record_event(uint8_t type);

/*
 * The BLE connection's parameters as they stand, in units of the link layer:
 * interval 1.25 ms, latency in events, timeout 10 ms. Recorded as an entry
 * of its own, so the radio sharing can be sized from what a console asked
 * for. Call on connection and on every parameter update.
 */
void boot_record_params(uint16_t interval, uint16_t latency, uint16_t timeout);

/*
 * The boot before this one ended in a fatal error: its reason and the stage
 * it had reached (puck_trace.h). Recorded in THIS boot's events, so it
 * outlives the next two boots, where the trace keeps it for one.
 */
void boot_record_prev_fault(uint8_t reason, uint8_t stage);

/* Where that fault was raised, and the caller: map them with the build's
 * zephyr.elf.
 */
void boot_record_fault_addr(uint32_t pc, uint32_t lr);

/* The RF link's poll and reply counts while sharing the radio, 16 bits each. */
void boot_record_rf_counts(uint32_t polls, uint32_t replies);

/* The replies so far that arrived with a bad CRC. */
void boot_record_rf_crc(uint32_t bad);

/* The replies so far cut off by the listening window. */
void boot_record_rf_cut(uint32_t cut);

/* The HCI reason a BLE link went down. */
void boot_record_ble_reason(uint8_t reason);

/* A pause in the BLE report stream, and the longest single send in it. */
void boot_record_ble_stall(uint32_t gap_ms, uint32_t send_ms);

/* A pause in the Steam Controller's replies, and whether BLE shared the radio. */
void boot_record_rf_stall(uint32_t gap_ms, bool shared);

/*
 * A handshake command from the console, with the first byte of its data and
 * whether the puck answered it. The same command repeated is kept once.
 */
void boot_record_command(uint8_t cmd, uint8_t subcmd, uint8_t arg,
			 bool answered);

/* A memory read from the console: its address and length. */
void boot_record_memory_read(uint32_t addr, uint8_t len);

#endif /* PUCK_WAKE_TIMING_H */
