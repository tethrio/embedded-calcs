/* SPDX-License-Identifier: MIT */
#ifndef ECALC_H
#define ECALC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Functions that validate input return 0 on success, or a negative ECALC_E* code. Every pointer
 * argument must be valid (out pointers non-NULL); the library does not check pointers. Inputs
 * must be finite; ecalc_link_budget() also reports a non-finite result as ECALC_ERANGE. The one
 * intentional infinity is ecalc_rs485_bias().idle_load_ohm for an open (unloaded) bus. */
enum {
	ECALC_OK = 0,
	ECALC_EINVAL = -1,
	ECALC_ERANGE = -2,
};

/* ---- Modbus RTU ---- */

/* buf may be NULL only when len is 0. */
uint16_t ecalc_crc16_modbus(const uint8_t *buf, size_t len);

/* Builds a request for functions 1 to 6 into out[8] (6 bytes plus CRC, low byte first).
 * For functions 1-4 value is the quantity, for 5 it is 0 or 1, for 6 the register value. */
int ecalc_modbus_request(uint8_t slave, uint8_t func, uint16_t address, uint16_t value,
			 uint8_t out[8]);

/* Returns true if the last two bytes are the correct CRC of the rest. frame must hold len
 * bytes; frames shorter than 4 or longer than 256 bytes return false. */
bool ecalc_modbus_crc_ok(const uint8_t *frame, size_t len);

struct ecalc_rtu_timing {
	double char_us;
	double t15_us;
	double t35_us;
	bool fixed; /* true above 19,200 baud: fixed 750 us and 1,750 us */
};

int ecalc_rtu_timing(uint32_t baud, unsigned bits_per_char, struct ecalc_rtu_timing *out);

/* ---- LoRa (Semtech SX127x datasheet time-on-air formula) ---- */

struct ecalc_lora_params {
	unsigned sf;           /* 6..12; SF6 requires explicit_header = false */
	double bw_khz;         /* 7.8 .. 500 */
	unsigned payload_bytes; /* PHY payload; add 13 for LoRaWAN MAC overhead */
	unsigned cr;           /* 1..4 for 4/5 .. 4/8 */
	unsigned preamble;     /* symbols, usually 8 */
	bool explicit_header;
	bool crc;
	int ldro;              /* 1 on, 0 off, -1 automatic (on when symbol time > 16 ms) */
};

struct ecalc_lora_airtime {
	double t_sym_ms;
	double t_preamble_ms;
	unsigned payload_symbols;
	double total_ms;
};

int ecalc_lora_airtime(const struct ecalc_lora_params *p, struct ecalc_lora_airtime *out);

struct ecalc_link_budget {
	double max_path_loss_db;
	double free_space_km;
};

/* Returns ECALC_ERANGE unless every input is finite and freq_mhz > 0. */
int ecalc_link_budget(double tx_dbm, double tx_gain_dbi, double rx_gain_dbi,
		       double cable_loss_db, double sensitivity_dbm, double fade_margin_db,
		       double freq_mhz, struct ecalc_link_budget *out);

/* ---- RS-485 ---- */

struct ecalc_rs485_bias_params {
	double supply_v;
	double pull_up_ohm;
	double pull_down_ohm;
	double term_ohm;
	unsigned term_count; /* 0..4 */
	bool ac_term;        /* capacitor-coupled terminators carry no DC */
	double unit_loads;   /* 0..256, each modelled as 24 kOhm across A-B */
};

struct ecalc_rs485_bias {
	double idle_load_ohm;  /* INFINITY if nothing loads the idle bus */
	double idle_diff_v;
	double driver_load_ohm;
	double bias_mw;        /* 0 when nothing loads the idle bus (open circuit) */
	bool failsafe_ok;      /* idle differential >= 200 mV */
	bool driver_ok;        /* driver load >= 54 Ohm */
};

int ecalc_rs485_bias(const struct ecalc_rs485_bias_params *p, struct ecalc_rs485_bias *out);

struct ecalc_rs485_cable {
	double product;        /* length (m) x bit rate (bit/s) */
	bool within_rule;      /* product < 1e7, the conservative rule of thumb in TI SLLA272 */
	double one_way_ns;
	double bit_ns;
	double round_trip_fraction;
};

int ecalc_rs485_cable(double length_m, double baud, double velocity_factor,
		      struct ecalc_rs485_cable *out);

/* ---- CoAP (RFC 7252 section 4.8.2) ---- */

#define ECALC_COAP_MAX_RETRANSMIT 20

struct ecalc_coap_params {
	double ack_timeout_ms;
	double random_factor;
	unsigned max_retransmit;
	double max_latency_ms; /* RFC default 100,000 */
	double poll_ms;        /* sleepy end device poll period, 0 = always-on */
};

struct ecalc_coap_timing {
	unsigned sends;
	double earliest_ms[ECALC_COAP_MAX_RETRANSMIT + 1];
	double latest_ms[ECALC_COAP_MAX_RETRANSMIT + 1];
	double max_transmit_span_ms;
	double give_up_earliest_ms;
	double max_transmit_wait_ms;
	double exchange_lifetime_ms;
	double non_lifetime_ms;
	bool poll_risk;        /* poll period >= ACK timeout */
};

int ecalc_coap_timing(const struct ecalc_coap_params *p, struct ecalc_coap_timing *out);

/* ---- Bluetooth LE ---- */

enum ecalc_ble_phy {
	ECALC_BLE_1M,
	ECALC_BLE_2M,
	ECALC_BLE_CODED_S2,
	ECALC_BLE_CODED_S8,
};

/* On-air time in microseconds of one LE data packet with payload_bytes (0..251) of link-layer
 * payload. Returns 0 for an unknown PHY or a payload above 251. */
unsigned ecalc_ble_packet_us(enum ecalc_ble_phy phy, unsigned payload_bytes, bool encrypted);

struct ecalc_ble_params {
	enum ecalc_ble_phy phy;
	double interval_ms;   /* 7.5 .. 4000 in 1.25 ms steps */
	unsigned ll_payload;  /* 27 .. 251 */
	unsigned mtu;         /* 23 .. 517 */
	bool encrypted;
	unsigned max_per_event; /* 0 = no limit */
};

struct ecalc_ble_throughput {
	unsigned packet_us;
	unsigned exchange_us;
	unsigned fragments_per_notification;
	unsigned notifications_per_event;
	unsigned packets_per_event;
	unsigned event_us;
	unsigned app_bytes_per_event;
	double kbps;
};

int ecalc_ble_throughput(const struct ecalc_ble_params *p, struct ecalc_ble_throughput *out);

#ifdef __cplusplus
}
#endif

#endif
