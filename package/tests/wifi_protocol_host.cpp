// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host unit tests for WifiProtocol.h (Round 2 Wi-Fi protocol standardization).
// Build & run:
//   c++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined -Ipackage package/tests/wifi_protocol_host.cpp -o /tmp/wifi_proto_test && /tmp/wifi_proto_test
#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <cstring>
#include "WifiProtocol.h"

static int gChecks = 0;
#define CHECK(cond) do { \
  ++gChecks; \
  if (!(cond)) { \
    std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
    std::exit(1); \
  } \
} while (0)

static void test_supported_channels_and_roundtrip() {
  size_t count = 0;
  const uint16_t *mhz = wifi_proto_supported_mhz(&count);
  CHECK(mhz != nullptr);
  CHECK(count == FUXI_WIFI_SUPPORTED_CHANNEL_COUNT);
  CHECK(count == 38u);
  CHECK(count <= SHENG_WIFI_SCAN_FREQUENCIES);

  bool sawCh12 = false, sawCh13 = false, sawCh52 = false, sawCh64 = false, sawCh100 = false, sawCh144 = false, sawCh165 = false;
  for (size_t i = 0; i < count; ++i) {
    if (i > 0) CHECK(mhz[i] > mhz[i - 1]);
    struct sheng_wifi_channel ch{};
    wifi_proto_fill_channel(&ch, mhz[i]);
    CHECK(ch.version == 1u);
    CHECK(ch.channel != 0u);
    CHECK(sheng_wifi_channel_mhz(ch.channel, ch.flags) == mhz[i]);
    if (mhz[i] == 2467u) { sawCh12 = true; CHECK(ch.channel == 12u && (ch.flags & SHENG_WIFI_CHANNEL_2GHZ)); }
    if (mhz[i] == 2472u) { sawCh13 = true; CHECK(ch.channel == 13u && (ch.flags & SHENG_WIFI_CHANNEL_2GHZ)); }
    if (mhz[i] == 5260u) { sawCh52 = true; CHECK(ch.channel == 52u && (ch.flags & SHENG_WIFI_CHANNEL_5GHZ)); }
    if (mhz[i] == 5320u) { sawCh64 = true; CHECK(ch.channel == 64u && (ch.flags & SHENG_WIFI_CHANNEL_5GHZ)); }
    if (mhz[i] == 5500u) { sawCh100 = true; CHECK(ch.channel == 100u && (ch.flags & SHENG_WIFI_CHANNEL_5GHZ)); }
    if (mhz[i] == 5720u) { sawCh144 = true; CHECK(ch.channel == 144u && (ch.flags & SHENG_WIFI_CHANNEL_5GHZ)); }
    if (mhz[i] == 5825u) { sawCh165 = true; CHECK(ch.channel == 165u && (ch.flags & SHENG_WIFI_CHANNEL_5GHZ)); }
  }
  CHECK(sawCh12 && sawCh13 && sawCh52 && sawCh64 && sawCh100 && sawCh144 && sawCh165);

  // Edge cases: ch 14 and out-of-range frequencies (must not underflow).
  struct sheng_wifi_channel ch{};
  wifi_proto_fill_channel(&ch, 2484u);
  CHECK(ch.channel == 14u && (ch.flags & SHENG_WIFI_CHANNEL_2GHZ));
  wifi_proto_fill_channel(&ch, 0u);
  CHECK(ch.channel == 0u && ch.flags == 0u);
  wifi_proto_fill_channel(&ch, 4950u);
  CHECK(ch.channel == 0u && ch.flags == 0u);
  wifi_proto_fill_channel(&ch, 6100u);
  CHECK(ch.channel == 0u && ch.flags == 0u);
}

static void test_scan_request_frequencies() {
  CHECK(SHENG_WIFI_SCAN_FREQUENCIES == 64u);
  CHECK(SHENG_WIFI_SCAN_CHANNELS_READ == 128u);
  // Request 10 layout: count at 0x44, list at 0x48, 12-byte entries {version, channel, flags}.
  uint32_t mhz[SHENG_WIFI_SCAN_FREQUENCIES];
  uint8_t req[SHENG_WIFI_SCAN_MULTIPLE_CHANNELS + SHENG_WIFI_SCAN_CHANNELS_READ * SHENG_WIFI_SCAN_CHANNEL_ENTRY];
  std::memset(req, 0, sizeof(req));
  auto put32 = [](uint8_t *p, uint32_t v) { std::memcpy(p, &v, 4); };
  auto putChan = [&](uint32_t index, uint32_t channel, uint32_t flags) {
    uint8_t *e = req + SHENG_WIFI_SCAN_MULTIPLE_CHANNELS + index * SHENG_WIFI_SCAN_CHANNEL_ENTRY;
    put32(e, 1u); put32(e + 4, channel); put32(e + 8, flags);
  };

  // 1) 38 channels (13 on 2.4 GHz + 25 on 5 GHz, including the 12 DFS channels): previously above the 32 cap, now passed through in order.
  put32(req + SHENG_WIFI_SCAN_MULTIPLE_CHANNEL_COUNT, 38u);
  uint32_t n = 0;
  for (uint32_t ch = 1; ch <= 13; ++ch) putChan(n++, ch, 0x8u);
  for (uint32_t ch = 36; ch <= 64; ch += 4) putChan(n++, ch, 0x10u);
  for (uint32_t ch = 100; ch <= 144; ch += 4) putChan(n++, ch, 0x10u);
  for (uint32_t ch = 149; ch <= 165; ch += 4) putChan(n++, ch, 0x10u);
  CHECK(n == 38u);
  CHECK(sheng_wifi_scan_frequencies(req, sizeof(req), SHENG_WIFI_SCAN_MULTIPLE_CHANNEL_COUNT, SHENG_WIFI_SCAN_MULTIPLE_CHANNELS, mhz) == 38u);
  CHECK(mhz[0] == 2412u && mhz[12] == 2472u && mhz[13] == 5180u && mhz[21] == 5500u && mhz[37] == 5825u);

  // 2) 128 entries where 6 GHz channels are interleaved: filtered entries are skipped without hitting the read cap.
  std::memset(req, 0, sizeof(req));
  put32(req + SHENG_WIFI_SCAN_MULTIPLE_CHANNEL_COUNT, 128u);
  for (uint32_t i = 0; i < 128u; ++i) {
    if ((i & 1u) == 0) putChan(i, 1u + (i % 13u), 0x8u);
    else putChan(i, 1u + (i % 200u), 0x10u);  // 6 GHz-like flags are not set here; use explicit unsupported below
  }
  // Give all odd entries unknown flags (e.g. 6 GHz) so only the 64 2.4 GHz entries count, with duplicates collapsed.
  for (uint32_t i = 1; i < 128u; i += 2) putChan(i, 1u + (i % 230u), 0x20u);
  CHECK(sheng_wifi_scan_frequencies(req, sizeof(req), SHENG_WIFI_SCAN_MULTIPLE_CHANNEL_COUNT, SHENG_WIFI_SCAN_MULTIPLE_CHANNELS, mhz) == 13u);

  // 3) 65 distinct 5 GHz frequencies: above the 64 cap returns 0 (driver falls back to every-band scan), does not overflow.
  std::memset(req, 0, sizeof(req));
  put32(req + SHENG_WIFI_SCAN_MULTIPLE_CHANNEL_COUNT, 65u);
  for (uint32_t i = 0; i < 65u; ++i) putChan(i, 1u + i, 0x10u);
  CHECK(sheng_wifi_scan_frequencies(req, sizeof(req), SHENG_WIFI_SCAN_MULTIPLE_CHANNEL_COUNT, SHENG_WIFI_SCAN_MULTIPLE_CHANNELS, mhz) == 0u);

  // 4) 64 distinct frequencies fit exactly.
  put32(req + SHENG_WIFI_SCAN_MULTIPLE_CHANNEL_COUNT, 64u);
  CHECK(sheng_wifi_scan_frequencies(req, sizeof(req), SHENG_WIFI_SCAN_MULTIPLE_CHANNEL_COUNT, SHENG_WIFI_SCAN_MULTIPLE_CHANNELS, mhz) == 64u);

  // 5) 129 entries exceed the read cap and return 0; a truncated buffer also returns 0.
  put32(req + SHENG_WIFI_SCAN_MULTIPLE_CHANNEL_COUNT, 129u);
  CHECK(sheng_wifi_scan_frequencies(req, sizeof(req), SHENG_WIFI_SCAN_MULTIPLE_CHANNEL_COUNT, SHENG_WIFI_SCAN_MULTIPLE_CHANNELS, mhz) == 0u);
  put32(req + SHENG_WIFI_SCAN_MULTIPLE_CHANNEL_COUNT, 1u);
  CHECK(sheng_wifi_scan_frequencies(req, SHENG_WIFI_SCAN_MULTIPLE_CHANNELS + SHENG_WIFI_SCAN_CHANNEL_ENTRY - 1u,
                                    SHENG_WIFI_SCAN_MULTIPLE_CHANNEL_COUNT, SHENG_WIFI_SCAN_MULTIPLE_CHANNELS, mhz) == 0u);
}

static void test_snr_and_phy_mode() {
  CHECK(wifi_proto_snr_from_rssi(-45, -95) == 50u);
  CHECK(wifi_proto_snr_from_rssi(-95, -95) == 0u);
  CHECK(wifi_proto_snr_from_rssi(-110, -95) == 0u);
  CHECK(wifi_proto_snr_from_rssi(0, -95) == 0u);
  CHECK(wifi_proto_snr_from_rssi(5, -95) == 0u);
  CHECK(wifi_proto_snr_from_rssi(-10, -120) == 95u);  // clamped

  // Beacon IE parsing: HT (45, len 26), VHT (191, len 12), HE (255, len >= 2, ext 35).
  uint8_t ieBuf[64] = {};
  size_t off = 0;
  ieBuf[off++] = 45u; ieBuf[off++] = 26u; off += 26u;  // HT
  CHECK(wifi_proto_detect_ie_phy_caps(ieBuf, off) == WIFI_PHY_11N);
  ieBuf[off++] = 191u; ieBuf[off++] = 12u; off += 12u;  // VHT
  CHECK(wifi_proto_detect_ie_phy_caps(ieBuf, off) == (WIFI_PHY_11N | WIFI_PHY_11AC));
  ieBuf[off++] = 255u; ieBuf[off++] = 4u; ieBuf[off++] = 35u; off += 3u;  // HE
  CHECK(wifi_proto_detect_ie_phy_caps(ieBuf, off) == (WIFI_PHY_11N | WIFI_PHY_11AC | WIFI_PHY_11AX));
  // Truncated HE IE must not match or over-read.
  const uint8_t truncHe[] = { 255u, 10u, 35u, 1u };
  CHECK(wifi_proto_detect_ie_phy_caps(truncHe, sizeof(truncHe)) == WIFI_PHY_NONE);

  CHECK(wifi_proto_active_phy_mode(false, 5745u, 12009u, WIFI_PHY_11AX) == WIFI_PHY_NONE);
  CHECK(wifi_proto_active_phy_mode(true, 5745u, 12009u, WIFI_PHY_NONE) == WIFI_PHY_11AX);  // rate > 866.7 Mbps
  CHECK(wifi_proto_active_phy_mode(true, 5745u, 8648u, WIFI_PHY_11AX) == WIFI_PHY_11AX);   // HE IE advertised
  CHECK(wifi_proto_active_phy_mode(true, 5745u, 8660u, WIFI_PHY_11AC) == WIFI_PHY_11AC);
  CHECK(wifi_proto_active_phy_mode(true, 5180u, 720u, WIFI_PHY_11N) == WIFI_PHY_11N);
  CHECK(wifi_proto_active_phy_mode(true, 2462u, 1620u, WIFI_PHY_11N) == WIFI_PHY_11N);
  CHECK(wifi_proto_active_phy_mode(true, 2462u, 540u, WIFI_PHY_11G) == WIFI_PHY_11G);
  CHECK(wifi_proto_active_phy_mode(true, 5180u, 540u, WIFI_PHY_11A) == WIFI_PHY_11A);

  // Link baudrate & human-readable PHY names.
  CHECK(wifi_proto_link_baudrate_bps(false, 12009u, WIFI_PHY_11AX) == 54000000ull);
  CHECK(wifi_proto_link_baudrate_bps(true, 12009u, WIFI_PHY_11AX) == 1200900000ull);
  CHECK(wifi_proto_link_baudrate_bps(true, 0u, WIFI_PHY_11AX) == 1200000000ull);
  CHECK(wifi_proto_link_baudrate_bps(true, 0u, WIFI_PHY_11AC) == 866700000ull);
  CHECK(wifi_proto_link_baudrate_bps(true, 0u, WIFI_PHY_11N) == 150000000ull);
  CHECK(std::strcmp(wifi_proto_phy_name(WIFI_PHY_11AX), "11ax") == 0);
  CHECK(std::strcmp(wifi_proto_phy_name(WIFI_PHY_11AC), "11ac") == 0);
  CHECK(std::strcmp(wifi_proto_phy_name(WIFI_PHY_11N), "11n") == 0);
  CHECK(std::strcmp(wifi_proto_phy_name(WIFI_PHY_NONE), "none") == 0);
}

static void test_country_ie_and_locale() {
  char cc[3] = {};
  // SSID IE (id 0, len 4) followed by Country IE (id 7, len 6, "CN ")
  const uint8_t ie1[] = { 0, 4, 'T', 'e', 's', 't', 7, 6, 'C', 'N', ' ', 1, 13, 20 };
  CHECK(wifi_proto_extract_country_ie(ie1, sizeof(ie1), cc));
  CHECK(std::strcmp(cc, "CN") == 0);
  CHECK(wifi_proto_locale_from_country(cc) == WIFI_LOCALE_APAC);

  // Truncated IE must not read past buffer.
  const uint8_t trunc[] = { 7, 6, 'U', 'S' };
  CHECK(!wifi_proto_extract_country_ie(trunc, sizeof(trunc), cc));

  // Non-uppercase country rejected.
  const uint8_t badcc[] = { 7, 3, 'u', 's', ' ' };
  CHECK(!wifi_proto_extract_country_ie(badcc, sizeof(badcc), cc));

  CHECK(wifi_proto_locale_from_country("US") == WIFI_LOCALE_FCC);
  CHECK(wifi_proto_locale_from_country("CA") == WIFI_LOCALE_FCC);
  CHECK(wifi_proto_locale_from_country("JP") == WIFI_LOCALE_JAPAN);
  CHECK(wifi_proto_locale_from_country("KR") == WIFI_LOCALE_KOREA);
  CHECK(wifi_proto_locale_from_country("DE") == WIFI_LOCALE_ETSI);
  CHECK(wifi_proto_locale_from_country("GB") == WIFI_LOCALE_ETSI);
  CHECK(wifi_proto_locale_from_country("BR") == WIFI_LOCALE_ROW);
  CHECK(wifi_proto_locale_from_country("XX") == WIFI_LOCALE_UNKNOWN);
  CHECK(wifi_proto_locale_from_country("12") == WIFI_LOCALE_UNKNOWN);
}

static void test_synthesize_current_network() {
  struct sheng_wifi_scan_result r{};
  const uint8_t ssid[] = "FuxiLab5G";
  const uint8_t bssid[6] = { 0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0xff };
  wifi_proto_synthesize_current_network(&r, ssid, 9, bssid, 5745u, -51, true, 123456789000ull,
                                        SHENG_WIFI_SCAN_RESULT_BYTES);
  CHECK(r.version == 1u);
  CHECK(r.ch.channel == 149u && (r.ch.flags & SHENG_WIFI_CHANNEL_5GHZ));
  CHECK(r.noise_known == 1u && r.noise == -95);
  CHECK(r.rssi == -51 && r.snr == 44);
  CHECK(r.capability == 0x0011u);  // ESS + Privacy
  CHECK(r.ssid_length == 9u && std::memcmp(r.ssid, ssid, 9) == 0);
  CHECK(std::memcmp(r.bssid, bssid, 6) == 0);
  CHECK(r.timestamp == 123456789000ull);
  CHECK(r.elements_length == 0u);

  // Open network with invalid positive RSSI falls back to -60 dBm and ESS-only capability.
  wifi_proto_synthesize_current_network(&r, ssid, 9, bssid, 2437u, 0, false, 5000000000ull, 128u);
  CHECK(r.ch.channel == 6u && (r.ch.flags & SHENG_WIFI_CHANNEL_2GHZ));
  CHECK(r.rssi == -60 && r.snr == 35);
  CHECK(r.capability == 0x0001u);
}

static void test_scan_dedup() {
  struct WifiScanDedup d{};
  wifi_scan_dedup_reset(&d);
  CHECK(d.count == 0u);

  const uint8_t b1[6] = { 1, 2, 3, 4, 5, 6 };
  const uint8_t b2[6] = { 1, 2, 3, 4, 5, 7 };
  CHECK(!wifi_scan_dedup_seen_or_add(&d, b1));
  CHECK(wifi_scan_dedup_seen_or_add(&d, b1));
  CHECK(!wifi_scan_dedup_seen_or_add(&d, b2));
  CHECK(d.count == 2u);

  // Saturation past FUXI_WIFI_SCAN_DEDUP_MAX must remain memory-safe.
  for (uint32_t i = 0; i < FUXI_WIFI_SCAN_DEDUP_MAX + 16u; ++i) {
    uint8_t bx[6] = { 0x10, 0x20, 0x30, 0x40, (uint8_t)(i >> 8), (uint8_t)i };
    (void)wifi_scan_dedup_seen_or_add(&d, bx);
  }
  CHECK(d.count == FUXI_WIFI_SCAN_DEDUP_MAX);
  CHECK(wifi_scan_dedup_seen_or_add(&d, b1));

  wifi_scan_dedup_reset(&d);
  CHECK(d.count == 0u);
  CHECK(!wifi_scan_dedup_seen_or_add(&d, b1));
}

int main() {
  test_supported_channels_and_roundtrip();
  test_scan_request_frequencies();
  test_snr_and_phy_mode();
  test_country_ie_and_locale();
  test_synthesize_current_network();
  test_scan_dedup();
  std::printf("wifi_protocol_host: PASS (%d checks)\n", gChecks);
  return 0;
}
