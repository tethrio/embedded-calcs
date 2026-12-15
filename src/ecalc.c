/* SPDX-License-Identifier: MIT */
#include "ecalc.h"

#include <math.h>

/* True only for a finite x in [lo, hi]; NaN fails every comparison, so it is rejected too. */
static bool in_range(double x, double lo, double hi)
{
	return isfinite(x) && x >= lo && x <= hi;
}

/* ---- Modbus RTU ---- */

uint16_t ecalc_crc16_modbus(const uint8_t *buf, size_t len)
{
	uint16_t crc = 0xFFFF;

	for (size_t i = 0; i < len; i++) {
		crc ^= buf[i];
		for (int b = 0; b < 8; b++) {
			crc = (crc & 1) ? (uint16_t)((crc >> 1) ^ 0xA001) : (uint16_t)(crc >> 1);
		}
	}
	return crc;
}

int ecalc_modbus_request(uint8_t slave, uint8_t func, uint16_t address, uint16_t value,
			 uint8_t out[8])
{
	if (slave < 1 || slave > 247 || func < 1 || func > 6) {
		return ECALC_EINVAL;
	}
	if (func <= 2 && (value < 1 || value > 2000)) {
		return ECALC_ERANGE;
	}
	if ((func == 3 || func == 4) && (value < 1 || value > 125)) {
		return ECALC_ERANGE;
	}
	if (func <= 4 && (uint32_t)address + value > 0x10000) {
		return ECALC_ERANGE;
	}
	if (func == 5 && value > 1) {
		return ECALC_ERANGE;
	}

	uint16_t word = (func == 5) ? (value ? 0xFF00 : 0x0000) : value;

	out[0] = slave;
	out[1] = func;
	out[2] = (uint8_t)(address >> 8);
	out[3] = (uint8_t)address;
	out[4] = (uint8_t)(word >> 8);
	out[5] = (uint8_t)word;
	uint16_t crc = ecalc_crc16_modbus(out, 6);
	out[6] = (uint8_t)crc;
	out[7] = (uint8_t)(crc >> 8);
	return ECALC_OK;
}

bool ecalc_modbus_crc_ok(const uint8_t *frame, size_t len)
{
	if (len < 4 || len > 256) {
		return false;
	}
	uint16_t crc = ecalc_crc16_modbus(frame, len - 2);
	return frame[len - 2] == (uint8_t)crc && frame[len - 1] == (uint8_t)(crc >> 8);
}

int ecalc_rtu_timing(uint32_t baud, unsigned bits_per_char, struct ecalc_rtu_timing *out)
{
	if (baud == 0 || bits_per_char < 7 || bits_per_char > 12) {
		return ECALC_EINVAL;
	}
	out->char_us = (bits_per_char * 1e6) / baud;
	out->fixed = baud > 19200;
	if (out->fixed) {
		out->t15_us = 750;
		out->t35_us = 1750;
	} else {
		out->t15_us = ceil(1.5 * out->char_us);
		out->t35_us = ceil(3.5 * out->char_us);
	}
	return ECALC_OK;
}

/* ---- LoRa (Semtech SX127x/SX126x time-on-air formula) ---- */

int ecalc_lora_airtime(const struct ecalc_lora_params *p, struct ecalc_lora_airtime *out)
{
	if (p->sf < 6 || p->sf > 12 || !in_range(p->bw_khz, 7.8, 500) || p->cr < 1 || p->cr > 4 ||
	    p->payload_bytes > 255) {
		return ECALC_EINVAL;
	}
	if (p->sf == 6 && p->explicit_header) {
		return ECALC_EINVAL; /* SX127x supports SF6 only in implicit header mode */
	}
	double t_sym = ldexp(1.0, (int)p->sf) / (p->bw_khz * 1000.0) * 1000.0;
	int de = p->ldro < 0 ? (t_sym > 16.0) : (p->ldro != 0);
	int ih = p->explicit_header ? 0 : 1;
	int num = 8 * (int)p->payload_bytes - 4 * (int)p->sf + 28 + 16 * (p->crc ? 1 : 0) - 20 * ih;
	int den = 4 * ((int)p->sf - 2 * de);
	double steps = ceil((double)num / den) * (p->cr + 4);

	out->t_sym_ms = t_sym;
	out->payload_symbols = 8 + (unsigned)(steps > 0 ? steps : 0);
	out->t_preamble_ms = (p->preamble + 4.25) * t_sym;
	out->total_ms = out->t_preamble_ms + out->payload_symbols * t_sym;
	return ECALC_OK;
}

int ecalc_link_budget(double tx_dbm, double tx_gain_dbi, double rx_gain_dbi,
		      double cable_loss_db, double sensitivity_dbm, double fade_margin_db,
		      double freq_mhz, struct ecalc_link_budget *out)
{
	if (!isfinite(tx_dbm) || !isfinite(tx_gain_dbi) || !isfinite(rx_gain_dbi) ||
	    !isfinite(cable_loss_db) || !isfinite(sensitivity_dbm) || !isfinite(fade_margin_db) ||
	    !isfinite(freq_mhz) || freq_mhz <= 0) {
		return ECALC_ERANGE;
	}
	double mpl = tx_dbm + tx_gain_dbi + rx_gain_dbi - cable_loss_db - sensitivity_dbm -
		     fade_margin_db;
	double km = pow(10.0, (mpl - 32.44 - 20.0 * log10(freq_mhz)) / 20.0);

	if (!isfinite(mpl) || !isfinite(km)) {
		return ECALC_ERANGE;
	}
	out->max_path_loss_db = mpl;
	out->free_space_km = km;
	return ECALC_OK;
}

/* ---- RS-485 ---- */

static double add_parallel(double acc_inv, double r)
{
	return isfinite(r) ? acc_inv + 1.0 / r : acc_inv;
}

static double from_inv(double inv)
{
	return inv > 0 ? 1.0 / inv : INFINITY;
}

int ecalc_rs485_bias(const struct ecalc_rs485_bias_params *p, struct ecalc_rs485_bias *out)
{
	if (!isfinite(p->supply_v) || p->supply_v <= 0 || p->supply_v > 15) {
		return ECALC_ERANGE;
	}
	if (!in_range(p->pull_up_ohm, 10, 1e6) || !in_range(p->pull_down_ohm, 10, 1e6) ||
	    !in_range(p->term_ohm, 10, 10000) || p->term_count > 4 ||
	    !in_range(p->unit_loads, 0, 256)) {
		return ECALC_ERANGE;
	}

	double vcc = p->supply_v;
	double bias_string = p->pull_up_ohm + p->pull_down_ohm;
	double ul_ohm = p->unit_loads > 0 ? 24000.0 / p->unit_loads : INFINITY;
	double idle_inv = add_parallel(0, ul_ohm);
	double drv_inv = add_parallel(0, ul_ohm);

	for (unsigned i = 0; i < p->term_count; i++) {
		if (!p->ac_term) {
			idle_inv = add_parallel(idle_inv, p->term_ohm);
		}
		/* While a driver is active, AC terminators look resistive. */
		drv_inv = add_parallel(drv_inv, p->term_ohm);
	}
	drv_inv = add_parallel(drv_inv, bias_string);

	out->idle_load_ohm = from_inv(idle_inv);
	out->driver_load_ohm = from_inv(drv_inv);
	if (isfinite(out->idle_load_ohm)) {
		out->idle_diff_v = vcc * out->idle_load_ohm / (bias_string + out->idle_load_ohm);
		out->bias_mw = 1000.0 * vcc * vcc / (bias_string + out->idle_load_ohm);
	} else {
		/* Nothing across A-B: the bias string is an open circuit and draws no current. */
		out->idle_diff_v = vcc;
		out->bias_mw = 0;
	}
	out->failsafe_ok = out->idle_diff_v >= 0.2;
	out->driver_ok = out->driver_load_ohm >= 54;
	return ECALC_OK;
}

int ecalc_rs485_cable(double length_m, double baud, double velocity_factor,
		      struct ecalc_rs485_cable *out)
{
	if (!isfinite(length_m) || length_m <= 0 || length_m > 10000 || !in_range(baud, 300, 50e6) ||
	    !in_range(velocity_factor, 0.4, 1)) {
		return ECALC_ERANGE;
	}
	out->product = length_m * baud;
	out->within_rule = out->product < 1e7;
	out->one_way_ns = length_m / (299792458.0 * velocity_factor) * 1e9;
	out->bit_ns = 1e9 / baud;
	out->round_trip_fraction = 2 * out->one_way_ns / out->bit_ns;
	return ECALC_OK;
}

/* ---- CoAP ---- */

int ecalc_coap_timing(const struct ecalc_coap_params *p, struct ecalc_coap_timing *out)
{
	double t = p->ack_timeout_ms;
	double f = p->random_factor;
	unsigned n = p->max_retransmit;

	if (!in_range(t, 100, 600000) || !in_range(f, 1, 4) || n > ECALC_COAP_MAX_RETRANSMIT ||
	    !in_range(p->max_latency_ms, 0, 600000) || !in_range(p->poll_ms, 0, 3600000)) {
		return ECALC_ERANGE;
	}

	out->sends = n + 1;
	for (unsigned i = 0; i <= n; i++) {
		double k = ldexp(1.0, (int)i) - 1;
		out->earliest_ms[i] = t * k;
		out->latest_ms[i] = t * f * k;
	}
	double span = t * f * (ldexp(1.0, (int)n) - 1);
	out->max_transmit_span_ms = span;
	out->give_up_earliest_ms = t * (ldexp(1.0, (int)n + 1) - 1);
	out->max_transmit_wait_ms = t * f * (ldexp(1.0, (int)n + 1) - 1);
	out->exchange_lifetime_ms = span + 2 * p->max_latency_ms + t;
	out->non_lifetime_ms = span + p->max_latency_ms;
	out->poll_risk = p->poll_ms > 0 && p->poll_ms >= t;
	return ECALC_OK;
}

/* ---- Bluetooth LE ---- */

#define BLE_IFS_US 150u

unsigned ecalc_ble_packet_us(enum ecalc_ble_phy phy, unsigned payload_bytes, bool encrypted)
{
	if (payload_bytes > 251) {
		return 0;
	}
	unsigned pdu = 2 + payload_bytes + ((encrypted && payload_bytes > 0) ? 4 : 0);

	switch (phy) {
	case ECALC_BLE_1M:
		return (1 + 4 + pdu + 3) * 8;
	case ECALC_BLE_2M:
		return (2 + 4 + pdu + 3) * 4;
	case ECALC_BLE_CODED_S2:
	case ECALC_BLE_CODED_S8: {
		unsigned s = phy == ECALC_BLE_CODED_S2 ? 2 : 8;
		/* preamble, access address, CI, TERM1, then FEC block 2 and TERM2 */
		return 80 + 256 + 16 + 24 + (pdu + 3) * 8 * s + 3 * s;
	}
	default:
		return 0;
	}
}

int ecalc_ble_throughput(const struct ecalc_ble_params *p, struct ecalc_ble_throughput *out)
{
	if (p->phy > ECALC_BLE_CODED_S8) {
		return ECALC_EINVAL;
	}
	double steps = p->interval_ms / 1.25;
	if (!in_range(p->interval_ms, 7.5, 4000) || fabs(steps - round(steps)) > 1e-9) {
		return ECALC_ERANGE;
	}
	if (p->ll_payload < 27 || p->ll_payload > 251 || p->mtu < 23 || p->mtu > 517 ||
	    p->max_per_event > 1000) {
		return ECALC_ERANGE;
	}

	unsigned l2cap = p->mtu + 4; /* L2CAP header + ATT opcode, handle and value */
	unsigned frags = (l2cap + p->ll_payload - 1) / p->ll_payload;
	unsigned last = l2cap - (frags - 1) * p->ll_payload;
	unsigned empty_us = ecalc_ble_packet_us(p->phy, 0, false);
	unsigned full_pair = ecalc_ble_packet_us(p->phy, p->ll_payload, p->encrypted) +
			     BLE_IFS_US + empty_us + BLE_IFS_US;
	unsigned last_pair = ecalc_ble_packet_us(p->phy, last, p->encrypted) + BLE_IFS_US +
			     empty_us + BLE_IFS_US;
	unsigned per_notification = (frags - 1) * full_pair + last_pair;
	double interval_us = p->interval_ms * 1000.0;

	unsigned used = 0, packets = 0, notifications = 0;
	for (;;) {
		if (p->max_per_event && packets + frags > p->max_per_event) {
			break;
		}
		if (used + per_notification > interval_us) {
			break;
		}
		used += per_notification;
		packets += frags;
		notifications++;
	}

	unsigned first = l2cap < p->ll_payload ? l2cap : p->ll_payload;
	out->packet_us = ecalc_ble_packet_us(p->phy, first, p->encrypted);
	out->exchange_us = out->packet_us + BLE_IFS_US + empty_us + BLE_IFS_US;
	out->fragments_per_notification = frags;
	out->notifications_per_event = notifications;
	out->packets_per_event = packets;
	out->event_us = used;
	out->app_bytes_per_event = notifications * (p->mtu - 3);
	out->kbps = out->app_bytes_per_event * 8.0 / p->interval_ms;
	return ECALC_OK;
}
