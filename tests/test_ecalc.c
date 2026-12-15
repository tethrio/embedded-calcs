/* SPDX-License-Identifier: MIT */
#include "ecalc.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "vectors.h"

static int failures;
static int checks;

#define N(a) (sizeof(a) / sizeof((a)[0]))

static void check(int ok, const char *what, int line)
{
	checks++;
	if (!ok) {
		failures++;
		fprintf(stderr, "FAIL line %d: %s\n", line, what);
	}
}

#define CHECK(c) check((c), #c, __LINE__)

static int near(double a, double b)
{
	if (isinf(a) || isinf(b)) {
		return isinf(a) && isinf(b);
	}
	return fabs(a - b) <= 1e-9 * fmax(1.0, fabs(b));
}

static void test_modbus(void)
{
	/* Read 10 holding registers from slave 1 at address 0: 01 03 00 00 00 0A C5 CD */
	uint8_t out[8];
	static const uint8_t ref[8] = {0x01, 0x03, 0x00, 0x00, 0x00, 0x0A, 0xC5, 0xCD};

	CHECK(ecalc_modbus_request(1, 3, 0, 10, out) == ECALC_OK);
	CHECK(memcmp(out, ref, 8) == 0);
	CHECK(ecalc_modbus_crc_ok(ref, 8));

	uint8_t bad[8];
	memcpy(bad, ref, 8);
	bad[7] ^= 1;
	CHECK(!ecalc_modbus_crc_ok(bad, 8));

	/* CRC-16/MODBUS check value for "123456789" is 0x4B37. */
	CHECK(ecalc_crc16_modbus((const uint8_t *)"123456789", 9) == 0x4B37);

	CHECK(ecalc_modbus_request(1, 5, 0x00AC, 1, out) == ECALC_OK);
	CHECK(out[4] == 0xFF && out[5] == 0x00);
	CHECK(ecalc_modbus_request(0, 3, 0, 1, out) == ECALC_EINVAL);
	CHECK(ecalc_modbus_request(248, 3, 0, 1, out) == ECALC_EINVAL);
	CHECK(ecalc_modbus_request(1, 7, 0, 1, out) == ECALC_EINVAL);
	CHECK(ecalc_modbus_request(1, 3, 0, 126, out) == ECALC_ERANGE);
	CHECK(ecalc_modbus_request(1, 1, 0, 2001, out) == ECALC_ERANGE);
	CHECK(ecalc_modbus_request(1, 3, 0xFFFF, 2, out) == ECALC_ERANGE);
	CHECK(ecalc_modbus_request(1, 5, 0, 2, out) == ECALC_ERANGE);

	for (size_t i = 0; i < N(rtu_vec); i++) {
		struct ecalc_rtu_timing r;
		CHECK(ecalc_rtu_timing(rtu_vec[i].baud, rtu_vec[i].bits, &r) == ECALC_OK);
		CHECK(near(r.char_us, rtu_vec[i].c));
		CHECK(near(r.t15_us, rtu_vec[i].t15));
		CHECK(near(r.t35_us, rtu_vec[i].t35));
	}
}

static void test_lora(void)
{
	for (size_t i = 0; i < N(lora_vec); i++) {
		struct ecalc_lora_params p = {
			.sf = lora_vec[i].sf,
			.bw_khz = lora_vec[i].bw,
			.payload_bytes = lora_vec[i].pl,
			.cr = lora_vec[i].cr,
			.preamble = lora_vec[i].pre,
			.explicit_header = lora_vec[i].eh,
			.crc = lora_vec[i].crc,
			.ldro = -1,
		};
		struct ecalc_lora_airtime a;
		CHECK(ecalc_lora_airtime(&p, &a) == ECALC_OK);
		CHECK(a.payload_symbols == lora_vec[i].syms);
		CHECK(near(a.total_ms, lora_vec[i].total));
	}

	/* 14 dBm, 2 dBi each end, 1 dB cable, -137 dBm, 10 dB margin, 868 MHz */
	struct ecalc_link_budget lb;
	CHECK(ecalc_link_budget(14, 2, 2, 1, -137, 10, 868, &lb) == ECALC_OK);
	CHECK(near(lb.max_path_loss_db, 144));
	for (size_t i = 0; i < N(lb_vec); i++) {
		CHECK(ecalc_link_budget(lb_vec[i].tx, lb_vec[i].txg, lb_vec[i].rxg, lb_vec[i].loss,
					lb_vec[i].sens, lb_vec[i].fade, lb_vec[i].f, &lb) == ECALC_OK);
		CHECK(near(lb.max_path_loss_db, lb_vec[i].mpl));
		CHECK(near(lb.free_space_km, lb_vec[i].km));
	}
	CHECK(ecalc_link_budget(14, 2, 2, 1, -137, 10, 0, &lb) == ECALC_ERANGE);
	CHECK(ecalc_link_budget(14, 2, 2, 1, -137, 10, NAN, &lb) == ECALC_ERANGE);
	CHECK(ecalc_link_budget(INFINITY, 2, 2, 1, -137, 10, 868, &lb) == ECALC_ERANGE);
	/* finite inputs whose result overflows */
	CHECK(ecalc_link_budget(1e308, 1e308, 0, 0, 0, 0, 868, &lb) == ECALC_ERANGE);
	CHECK(ecalc_link_budget(10000, 0, 0, 0, -137, 0, 868, &lb) == ECALC_ERANGE);

	/* SF6 needs implicit header mode on SX127x; bandwidth below 7.8 kHz and NaN are rejected. */
	struct ecalc_lora_airtime a;
	struct ecalc_lora_params sf6 = {6, 125, 10, 1, 8, true, true, -1};
	CHECK(ecalc_lora_airtime(&sf6, &a) == ECALC_EINVAL);
	sf6.explicit_header = false;
	CHECK(ecalc_lora_airtime(&sf6, &a) == ECALC_OK);
	struct ecalc_lora_params narrow = {7, 7.0, 10, 1, 8, true, true, -1};
	CHECK(ecalc_lora_airtime(&narrow, &a) == ECALC_EINVAL);
	narrow.bw_khz = NAN;
	CHECK(ecalc_lora_airtime(&narrow, &a) == ECALC_EINVAL);
}

static void test_rs485(void)
{
	for (size_t i = 0; i < N(bias_vec); i++) {
		struct ecalc_rs485_bias_params p = {
			.supply_v = bias_vec[i].vcc,
			.pull_up_ohm = bias_vec[i].rpu,
			.pull_down_ohm = bias_vec[i].rpd,
			.term_ohm = bias_vec[i].rt,
			.term_count = bias_vec[i].nt,
			.ac_term = bias_vec[i].ac,
			.unit_loads = bias_vec[i].ul,
		};
		struct ecalc_rs485_bias b;
		CHECK(ecalc_rs485_bias(&p, &b) == ECALC_OK);
		CHECK(near(b.idle_load_ohm, bias_vec[i].idle));
		CHECK(near(b.idle_diff_v, bias_vec[i].diff));
		CHECK(near(b.driver_load_ohm, bias_vec[i].drv));
		CHECK(near(b.bias_mw, bias_vec[i].mw));
		CHECK(b.failsafe_ok == (bool)bias_vec[i].fs);
		CHECK(b.driver_ok == (bool)bias_vec[i].dok);
	}

	struct ecalc_rs485_cable c;
	for (size_t i = 0; i < N(cable_vec); i++) {
		CHECK(ecalc_rs485_cable(cable_vec[i].len, cable_vec[i].baud, cable_vec[i].vf, &c) == ECALC_OK);
		CHECK(c.within_rule == (bool)cable_vec[i].within);
		CHECK(near(c.one_way_ns, cable_vec[i].one_way_ns));
		CHECK(near(c.bit_ns, cable_vec[i].bit_ns));
	}
	/* TI SLLA272 rule: length x rate < 1e7 */
	CHECK(ecalc_rs485_cable(1000, 9600, 0.66, &c) == ECALC_OK);
	CHECK(c.within_rule);
	CHECK(ecalc_rs485_cable(1000, 100000, 0.66, &c) == ECALC_OK);
	CHECK(!c.within_rule);
	CHECK(ecalc_rs485_cable(NAN, 9600, 0.66, &c) == ECALC_ERANGE);

	/* Open bus: no DC path, no bias current. */
	struct ecalc_rs485_bias_params open = {5, 680, 680, 120, 0, false, 0};
	struct ecalc_rs485_bias ob;
	CHECK(ecalc_rs485_bias(&open, &ob) == ECALC_OK);
	CHECK(ob.bias_mw == 0 && near(ob.idle_diff_v, 5) && isinf(ob.idle_load_ohm));
	open.supply_v = NAN;
	CHECK(ecalc_rs485_bias(&open, &ob) == ECALC_ERANGE);
	open.supply_v = 5;
	open.unit_loads = NAN;
	CHECK(ecalc_rs485_bias(&open, &ob) == ECALC_ERANGE);
	CHECK(ecalc_rs485_cable(1200, 115200, 0.66, &c) == ECALC_OK);
	CHECK(!c.within_rule);
	CHECK(ecalc_rs485_cable(0, 9600, 0.66, &c) == ECALC_ERANGE);
}

static void test_coap(void)
{
	for (size_t i = 0; i < N(coap_vec); i++) {
		struct ecalc_coap_params p = {
			.ack_timeout_ms = coap_vec[i].t,
			.random_factor = coap_vec[i].f,
			.max_retransmit = coap_vec[i].n,
			.max_latency_ms = 100000,
		};
		struct ecalc_coap_timing c;
		CHECK(ecalc_coap_timing(&p, &c) == ECALC_OK);
		CHECK(near(c.max_transmit_span_ms, coap_vec[i].span));
		CHECK(near(c.give_up_earliest_ms, coap_vec[i].giveup));
		CHECK(near(c.max_transmit_wait_ms, coap_vec[i].wait));
		CHECK(near(c.exchange_lifetime_ms, coap_vec[i].exl));
		CHECK(near(c.non_lifetime_ms, coap_vec[i].nonl));
	}

	/* RFC 7252 defaults: MAX_TRANSMIT_SPAN 45 s, MAX_TRANSMIT_WAIT 93 s, EXCHANGE_LIFETIME 247 s. */
	struct ecalc_coap_params rfc = {2000, 1.5, 4, 100000, 0};
	struct ecalc_coap_timing c;
	CHECK(ecalc_coap_timing(&rfc, &c) == ECALC_OK);
	CHECK(near(c.max_transmit_span_ms, 45000));
	CHECK(near(c.max_transmit_wait_ms, 93000));
	CHECK(near(c.exchange_lifetime_ms, 247000));

	rfc.poll_ms = 5000;
	CHECK(ecalc_coap_timing(&rfc, &c) == ECALC_OK && c.poll_risk);
	rfc.max_retransmit = 21;
	CHECK(ecalc_coap_timing(&rfc, &c) == ECALC_ERANGE);
	rfc.max_retransmit = 4;
	rfc.random_factor = NAN;
	CHECK(ecalc_coap_timing(&rfc, &c) == ECALC_ERANGE);
}

static void test_ble(void)
{
	/* 1M PHY, 27-byte payload: (1 + 4 + 2 + 27 + 3) * 8 = 296 us */
	CHECK(ecalc_ble_packet_us(ECALC_BLE_1M, 27, false) == 296);
	/* 2M PHY, 251-byte payload: (2 + 4 + 2 + 251 + 3) * 4 = 1048 us */
	CHECK(ecalc_ble_packet_us(ECALC_BLE_2M, 251, false) == 1048);

	for (size_t i = 0; i < N(ble_vec); i++) {
		struct ecalc_ble_params p = {
			.phy = ble_vec[i].phy,
			.interval_ms = ble_vec[i].iv,
			.ll_payload = ble_vec[i].ll,
			.mtu = ble_vec[i].mtu,
			.encrypted = ble_vec[i].enc,
			.max_per_event = ble_vec[i].cap,
		};
		struct ecalc_ble_throughput t;
		CHECK(ecalc_ble_throughput(&p, &t) == ECALC_OK);
		CHECK(t.fragments_per_notification == ble_vec[i].frags);
		CHECK(t.notifications_per_event == ble_vec[i].notif);
		CHECK(t.packets_per_event == ble_vec[i].packets);
		CHECK(t.event_us == ble_vec[i].event_us);
		CHECK(t.app_bytes_per_event == ble_vec[i].bytes);
		CHECK(near(t.kbps, ble_vec[i].kbps));
	}

	struct ecalc_ble_params bad = {ECALC_BLE_1M, 8, 27, 23, false, 0};
	struct ecalc_ble_throughput t;
	CHECK(ecalc_ble_throughput(&bad, &t) == ECALC_ERANGE);
	bad.interval_ms = NAN;
	CHECK(ecalc_ble_throughput(&bad, &t) == ECALC_ERANGE);
	CHECK(ecalc_ble_packet_us((enum ecalc_ble_phy)9, 27, false) == 0);
	CHECK(ecalc_ble_packet_us(ECALC_BLE_1M, 252, false) == 0);
	/* Empty packets: 1M 80 us, 2M 44 us, coded S2 462 us, S8 720 us */
	CHECK(ecalc_ble_packet_us(ECALC_BLE_1M, 0, false) == 80);
	CHECK(ecalc_ble_packet_us(ECALC_BLE_2M, 0, false) == 44);
	CHECK(ecalc_ble_packet_us(ECALC_BLE_CODED_S2, 0, false) == 462);
	CHECK(ecalc_ble_packet_us(ECALC_BLE_CODED_S8, 0, false) == 720);
}

int main(void)
{
	test_modbus();
	test_lora();
	test_rs485();
	test_coap();
	test_ble();
	printf("%d checks, %d failures\n", checks, failures);
	return failures ? 1 : 0;
}
