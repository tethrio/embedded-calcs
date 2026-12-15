/* SPDX-License-Identifier: MIT */
#include "ecalc.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void usage(void)
{
	fputs("usage:\n"
	      "  ecalc crc HEXBYTES...                  CRC-16/MODBUS of the bytes\n"
	      "  ecalc modbus SLAVE FUNC ADDR VALUE      build an RTU request (functions 1-6)\n"
	      "  ecalc rtu BAUD [BITS_PER_CHAR]          t1.5 and t3.5 gaps (default 11 bits)\n"
	      "  ecalc lora SF BW_KHZ PAYLOAD [CR]       LoRa time on air (CR 1-4 = 4/5..4/8)\n"
	      "  ecalc rs485 VCC PULLUP PULLDOWN TERM N UNIT_LOADS [ac]\n"
	      "  ecalc coap ACK_TIMEOUT_MS RANDOM_FACTOR MAX_RETRANSMIT\n"
	      "  ecalc ble 1M|2M|S2|S8 INTERVAL_MS LL_PAYLOAD MTU [enc]\n",
	      stderr);
	exit(2);
}

static double num(const char *s)
{
	char *end;
	double v = strtod(s, &end);
	if (*s == '\0' || *end != '\0') {
		fprintf(stderr, "not a number: %s\n", s);
		exit(2);
	}
	return v;
}

static int fail(int rc)
{
	fprintf(stderr, "%s\n", rc == ECALC_EINVAL ? "invalid input" : "input out of range");
	return 1;
}

int main(int argc, char **argv)
{
	if (argc < 2) {
		usage();
	}
	const char *cmd = argv[1];

	if (!strcmp(cmd, "crc") && argc >= 3) {
		uint8_t buf[256];
		size_t n = 0;
		for (int i = 2; i < argc && n < sizeof(buf); i++) {
			buf[n++] = (uint8_t)strtoul(argv[i], NULL, 16);
		}
		uint16_t crc = ecalc_crc16_modbus(buf, n);
		printf("crc 0x%04X, sent as %02X %02X\n", crc, crc & 0xFF, crc >> 8);
		return 0;
	}
	if (!strcmp(cmd, "modbus") && argc == 6) {
		uint8_t out[8];
		int rc = ecalc_modbus_request((uint8_t)num(argv[2]), (uint8_t)num(argv[3]),
					      (uint16_t)num(argv[4]), (uint16_t)num(argv[5]), out);
		if (rc) {
			return fail(rc);
		}
		for (int i = 0; i < 8; i++) {
			printf("%02X%c", out[i], i == 7 ? '\n' : ' ');
		}
		return 0;
	}
	if (!strcmp(cmd, "rtu") && (argc == 3 || argc == 4)) {
		struct ecalc_rtu_timing t;
		int rc = ecalc_rtu_timing((uint32_t)num(argv[2]), argc == 4 ? (unsigned)num(argv[3]) : 11, &t);
		if (rc) {
			return fail(rc);
		}
		printf("char %.1f us, t1.5 %.0f us, t3.5 %.0f us%s\n", t.char_us, t.t15_us, t.t35_us,
		       t.fixed ? " (fixed values above 19200 baud)" : "");
		return 0;
	}
	if (!strcmp(cmd, "lora") && (argc == 5 || argc == 6)) {
		struct ecalc_lora_params p = {
			.sf = (unsigned)num(argv[2]),
			.bw_khz = num(argv[3]),
			.payload_bytes = (unsigned)num(argv[4]),
			.cr = argc == 6 ? (unsigned)num(argv[5]) : 1,
			.preamble = 8,
			.explicit_header = true,
			.crc = true,
			.ldro = -1,
		};
		struct ecalc_lora_airtime a;
		int rc = ecalc_lora_airtime(&p, &a);
		if (rc) {
			return fail(rc);
		}
		printf("symbol %.3f ms, preamble %.2f ms, %u payload symbols, total %.2f ms\n",
		       a.t_sym_ms, a.t_preamble_ms, a.payload_symbols, a.total_ms);
		return 0;
	}
	if (!strcmp(cmd, "rs485") && (argc == 8 || argc == 9)) {
		struct ecalc_rs485_bias_params p = {
			.supply_v = num(argv[2]),
			.pull_up_ohm = num(argv[3]),
			.pull_down_ohm = num(argv[4]),
			.term_ohm = num(argv[5]),
			.term_count = (unsigned)num(argv[6]),
			.unit_loads = num(argv[7]),
			.ac_term = argc == 9 && !strcmp(argv[8], "ac"),
		};
		struct ecalc_rs485_bias b;
		int rc = ecalc_rs485_bias(&p, &b);
		if (rc) {
			return fail(rc);
		}
		printf("idle load %.1f ohm, idle A-B %.3f V (%s), driver load %.1f ohm (%s), bias %.1f mW\n",
		       b.idle_load_ohm, b.idle_diff_v, b.failsafe_ok ? "ok" : "below 200 mV",
		       b.driver_load_ohm, b.driver_ok ? "ok" : "below 54 ohm", b.bias_mw);
		return 0;
	}
	if (!strcmp(cmd, "coap") && argc == 5) {
		struct ecalc_coap_params p = {num(argv[2]), num(argv[3]), (unsigned)num(argv[4]), 100000, 0};
		struct ecalc_coap_timing c;
		int rc = ecalc_coap_timing(&p, &c);
		if (rc) {
			return fail(rc);
		}
		for (unsigned i = 0; i < c.sends; i++) {
			printf("send %u at %.0f..%.0f ms\n", i + 1, c.earliest_ms[i], c.latest_ms[i]);
		}
		printf("MAX_TRANSMIT_SPAN %.0f ms, MAX_TRANSMIT_WAIT %.0f ms, EXCHANGE_LIFETIME %.0f ms\n",
		       c.max_transmit_span_ms, c.max_transmit_wait_ms, c.exchange_lifetime_ms);
		return 0;
	}
	if (!strcmp(cmd, "ble") && (argc == 6 || argc == 7)) {
		static const char *names[] = {"1M", "2M", "S2", "S8"};
		struct ecalc_ble_params p = {0};
		p.phy = (enum ecalc_ble_phy)4;
		for (int i = 0; i < 4; i++) {
			if (!strcmp(argv[2], names[i])) {
				p.phy = (enum ecalc_ble_phy)i;
			}
		}
		p.interval_ms = num(argv[3]);
		p.ll_payload = (unsigned)num(argv[4]);
		p.mtu = (unsigned)num(argv[5]);
		p.encrypted = argc == 7 && !strcmp(argv[6], "enc");
		struct ecalc_ble_throughput t;
		int rc = ecalc_ble_throughput(&p, &t);
		if (rc) {
			return fail(rc);
		}
		printf("%u notifications (%u packets) per event, %u app bytes, %.1f kbit/s\n",
		       t.notifications_per_event, t.packets_per_event, t.app_bytes_per_event, t.kbps);
		return 0;
	}
	usage();
	return 2;
}
