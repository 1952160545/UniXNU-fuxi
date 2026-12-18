// SPDX-License-Identifier: MIT
// Host unit tests for ModemProtocol.h (pure modem board-layer encoders used by ModemProbe.cpp).
// Build & run:
//   c++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined -Ipackage package/tests/modem_protocol_host.cpp -o /tmp/modem_protocol_host && /tmp/modem_protocol_host
#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <cstring>
#include "ModemProtocol.h"

static int gChecks = 0;
#define CHECK(cond) do { \
  ++gChecks; \
  if (!(cond)) { \
    std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
    std::exit(1); \
  } \
} while (0)

static size_t qmiBegin(uint8_t *out, uint16_t transaction, uint16_t message) {
  std::memset(out, 0, 7);
  out[1] = (uint8_t)transaction;
  out[2] = (uint8_t)(transaction >> 8);
  out[3] = (uint8_t)message;
  out[4] = (uint8_t)(message >> 8);
  return 7;
}

static size_t qmiTlv(uint8_t *out, size_t at, uint8_t type, const void *value, uint16_t length) {
  out[at] = type;
  out[at + 1] = (uint8_t)length;
  out[at + 2] = (uint8_t)(length >> 8);
  if (length) std::memcpy(out + at + 3, value, length);
  return at + 3u + length;
}

static void qmiFinish(uint8_t *out, size_t length) {
  const uint16_t payload = (uint16_t)(length - 7u);
  out[5] = (uint8_t)payload;
  out[6] = (uint8_t)(payload >> 8);
}

static size_t qmiOpen(uint8_t *out, uint16_t transaction, const char *path) {
  size_t length = qmiBegin(out, transaction, FUXI_MODEM_RMTFS_OPEN);
  length = qmiTlv(out, length, 1u, path, (uint16_t)std::strlen(path));
  qmiFinish(out, length);
  return length;
}

static size_t qmiCaller(uint8_t *out, uint16_t transaction, uint16_t message, uint32_t caller) {
  size_t length = qmiBegin(out, transaction, message);
  length = qmiTlv(out, length, 1u, &caller, 4u);
  return length;
}

static void putRwEntry(uint8_t *entries, unsigned index, uint32_t sector, uint32_t physical, uint32_t sectors) {
  fuxi_modem_put32(entries + 1 + 12 * index, sector);
  fuxi_modem_put32(entries + 5 + 12 * index, physical);
  fuxi_modem_put32(entries + 9 + 12 * index, sectors);
}

static size_t qmiRw(uint8_t *out, uint16_t transaction, uint32_t caller, uint8_t direction, const uint8_t *entries,
                    uint16_t entriesSize) {
  size_t length = qmiCaller(out, transaction, FUXI_MODEM_RMTFS_RW_IOVEC, caller);
  length = qmiTlv(out, length, 2u, &direction, 1u);
  length = qmiTlv(out, length, 3u, entries, entriesSize);
  qmiFinish(out, length);
  return length;
}

static size_t qmiAlloc(uint8_t *out, uint16_t transaction, uint32_t bytes) {
  size_t length = qmiBegin(out, transaction, FUXI_MODEM_RMTFS_ALLOC_BUFF);
  length = qmiTlv(out, length, 2u, &bytes, 4u);
  qmiFinish(out, length);
  return length;
}

static void test_assign_page_layout_and_bounds() {
  alignas(8) uint8_t page[FUXI_MODEM_ASSIGN_PAGE];
  std::memset(page, 0xa5, sizeof(page));
  const uint64_t page_pa = 0x9cc01000ull;
  const uint64_t mem_pa = 0xd4d00000ull;
  const uint64_t mem_size = 0x3300000ull;
  const uint32_t sources[1] = {FUXI_MODEM_VMID_HLOS};
  const uint32_t vmids[1] = {FUXI_MODEM_VMID_MSS_MSA};
  const uint32_t perms[1] = {FUXI_MODEM_PERM_RW};
  uint64_t args[4] = {};

  CHECK(FUXI_MODEM_ASSIGN_ARGINFO == 0x1117u);
  CHECK(fuxi_modem_assign_page(page, page_pa, mem_pa, mem_size, sources, 1, vmids, perms, 1, args) == 0);
  CHECK(fuxi_modem_le32(page + 0) == 0xd4d00000u);
  CHECK(fuxi_modem_le32(page + 4) == 0x0u);
  CHECK(fuxi_modem_le32(page + 8) == 0x3300000u);
  CHECK(fuxi_modem_le32(page + 12) == 0x0u);
  CHECK(fuxi_modem_le32(page + 16) == 0u);
  CHECK(fuxi_modem_le32(page + 64) == FUXI_MODEM_VMID_HLOS);
  CHECK(fuxi_modem_le32(page + 68) == 0u);
  CHECK(fuxi_modem_le32(page + 128) == FUXI_MODEM_VMID_MSS_MSA);
  CHECK(fuxi_modem_le32(page + 132) == FUXI_MODEM_PERM_RW);
  CHECK(fuxi_modem_le32(page + 136) == 0u && fuxi_modem_le32(page + 140) == 0u);
  // Extra arguments at +240..271 (u64 LE) and register arguments x2..x5.
  CHECK(fuxi_modem_le32(page + 240) == 4u && fuxi_modem_le32(page + 244) == 0u);
  CHECK(fuxi_modem_le32(page + 248) == (uint32_t)(page_pa + 128u) && fuxi_modem_le32(page + 252) == 0u);
  CHECK(fuxi_modem_le32(page + 256) == 24u && fuxi_modem_le32(page + 260) == 0u);
  CHECK(fuxi_modem_le32(page + 264) == 0u && fuxi_modem_le32(page + 268) == 0u);
  CHECK(args[0] == page_pa && args[1] == 16u && args[2] == page_pa + 64u && args[3] == page_pa + 240u);
  // Unused page bytes stay zero after the memset inside the encoder.
  for (size_t i = 272; i < sizeof(page); ++i) {
    if (page[i] != 0) { CHECK(page[i] == 0); break; }
  }

  // Three sources and three destinations fit; four of either are rejected.
  std::memset(page, 0x5a, sizeof(page));
  const uint32_t src3[3] = {3u, 15u, 4u}, vmid3[3] = {15u, 3u, 2u}, perm3[3] = {6u, 1u, 7u};
  CHECK(fuxi_modem_assign_page(page, page_pa, mem_pa, mem_size, src3, 3, vmid3, perm3, 3, args) == 0);
  CHECK(fuxi_modem_le32(page + 72) == 4u && fuxi_modem_le32(page + 76) == 0u);
  CHECK(fuxi_modem_le32(page + 128 + 48) == 2u && fuxi_modem_le32(page + 132 + 48) == 7u);
  CHECK(fuxi_modem_le32(page + 240) == 12u && fuxi_modem_le32(page + 256) == 72u);
  const uint32_t four[4] = {1u, 2u, 3u, 4u};
  CHECK(fuxi_modem_assign_page(page, page_pa, mem_pa, mem_size, four, 4, vmids, perms, 1, args) == -1);
  CHECK(fuxi_modem_assign_page(page, page_pa, mem_pa, mem_size, sources, 1, four, perms, 4, args) == -1);

  // Validation: null pointers, zero counts/size, unaligned physical addresses.
  CHECK(fuxi_modem_assign_page(nullptr, page_pa, mem_pa, mem_size, sources, 1, vmids, perms, 1, args) == -1);
  CHECK(fuxi_modem_assign_page(page, page_pa, mem_pa, mem_size, nullptr, 1, vmids, perms, 1, args) == -1);
  CHECK(fuxi_modem_assign_page(page, page_pa, mem_pa, mem_size, sources, 1, vmids, perms, 1, nullptr) == -1);
  CHECK(fuxi_modem_assign_page(page, page_pa, mem_pa, mem_size, sources, 0, vmids, perms, 1, args) == -1);
  CHECK(fuxi_modem_assign_page(page, page_pa, mem_pa, mem_size, sources, 1, vmids, perms, 0, args) == -1);
  CHECK(fuxi_modem_assign_page(page, page_pa, mem_pa, 0, sources, 1, vmids, perms, 1, args) == -1);
  CHECK(fuxi_modem_assign_page(page, page_pa + 0x800u, mem_pa, mem_size, sources, 1, vmids, perms, 1, args) == -1);
  CHECK(fuxi_modem_assign_page(page, page_pa, mem_pa + 0x100u, mem_size, sources, 1, vmids, perms, 1, args) == -1);

  // Addresses above 4 GiB keep their high word in the little-endian 64-bit fields.
  CHECK(fuxi_modem_assign_page(page, 0x8e0000000ull, 0x180000000ull, 0x200000ull, sources, 1, vmids, perms, 1, args) == 0);
  CHECK(fuxi_modem_le32(page + 0) == 0x80000000u && fuxi_modem_le32(page + 4) == 1u);
  CHECK(fuxi_modem_le32(page + 8) == 0x200000u && fuxi_modem_le32(page + 12) == 0u);
  CHECK(fuxi_modem_le32(page + 248) == 0xe0000080u && fuxi_modem_le32(page + 252) == 8u);
}

static void test_qrtr_ctrl_and_lookup() {
  uint8_t packet[FUXI_MODEM_QRTR_CTRL_PACKET];
  const uint32_t words[4] = {14u, 1u, 1u, 2u};
  CHECK(fuxi_modem_qrtr_ctrl(packet, FUXI_MODEM_QRTR_NEW_SERVER, 1u, 2u, 0x4001u, words) == FUXI_MODEM_QRTR_CTRL_PACKET);
  CHECK(fuxi_modem_le32(packet + 0) == 1u);
  CHECK(fuxi_modem_le32(packet + 4) == FUXI_MODEM_QRTR_NEW_SERVER);
  CHECK(fuxi_modem_le32(packet + 8) == 1u && fuxi_modem_le32(packet + 12) == 0xfffffffeu);
  CHECK(fuxi_modem_le32(packet + 16) == 0u && fuxi_modem_le32(packet + 20) == 20u);
  CHECK(fuxi_modem_le32(packet + 24) == 2u && fuxi_modem_le32(packet + 28) == 0x4001u);
  CHECK(fuxi_modem_le32(packet + 32) == FUXI_MODEM_QRTR_NEW_SERVER);
  for (unsigned i = 0; i < 4; ++i) CHECK(fuxi_modem_le32(packet + 36 + 4 * i) == words[i]);
  // Null words sends the zero terminator NEW_SERVER used to end a lookup answer.
  CHECK(fuxi_modem_qrtr_ctrl(packet, FUXI_MODEM_QRTR_NEW_SERVER, 1u, 2u, 0x4001u, nullptr) == FUXI_MODEM_QRTR_CTRL_PACKET);
  for (unsigned i = 0; i < 4; ++i) CHECK(fuxi_modem_le32(packet + 36 + 4 * i) == 0u);

  // Lookup matching: exact, version wildcard, instance wildcard, both wildcard, and mismatches.
  CHECK(fuxi_modem_lookup_matches(0x40u, 0x101u, 0x40u, 0x101u) == 1);
  CHECK(fuxi_modem_lookup_matches(0x40u, 0x001u, 0x40u, 0x101u) == 1);   // version 0 matches any version
  CHECK(fuxi_modem_lookup_matches(0x40u, 0x100u, 0x40u, 0x101u) == 1);   // instance 0 matches any instance
  CHECK(fuxi_modem_lookup_matches(0x40u, 0x000u, 0x40u, 0x101u) == 1);
  CHECK(fuxi_modem_lookup_matches(0x40u, 0x202u, 0x40u, 0x101u) == 0);   // wrong version
  CHECK(fuxi_modem_lookup_matches(0x40u, 0x201u, 0x40u, 0x101u) == 0);   // wrong instance
  CHECK(fuxi_modem_lookup_matches(0x41u, 0x101u, 0x40u, 0x101u) == 0);   // wrong service

  // Build a NEW_LOOKUP from node 5 port 0x4001 for service 14 instance 0x100.
  uint8_t lookup[FUXI_MODEM_QRTR_HEADER + 12];
  std::memset(lookup, 0, sizeof(lookup));
  fuxi_modem_put32(lookup + 0, 1u);
  fuxi_modem_put32(lookup + 4, FUXI_MODEM_QRTR_NEW_LOOKUP);
  fuxi_modem_put32(lookup + 8, 5u);
  fuxi_modem_put32(lookup + 12, 0x4001u);
  fuxi_modem_put32(lookup + 20, 12u);
  fuxi_modem_put32(lookup + 32, 0xfffffffeu);
  fuxi_modem_put32(lookup + 36, 14u);
  fuxi_modem_put32(lookup + 40, 0x100u);
  uint32_t node = 0, port = 0, service = 0, instance = 0;
  CHECK(fuxi_modem_qrtr_lookup(lookup, sizeof(lookup), &node, &port, &service, &instance) == 0);
  CHECK(node == 5u && port == 0x4001u && service == 14u && instance == 0x100u);
  // Truncated header, wrong type, payload size larger than the packet, null arguments.
  CHECK(fuxi_modem_qrtr_lookup(lookup, FUXI_MODEM_QRTR_HEADER + 11u, &node, &port, &service, &instance) == -1);
  fuxi_modem_put32(lookup + 4, FUXI_MODEM_QRTR_NEW_SERVER);
  CHECK(fuxi_modem_qrtr_lookup(lookup, sizeof(lookup), &node, &port, &service, &instance) == -1);
  fuxi_modem_put32(lookup + 4, FUXI_MODEM_QRTR_NEW_LOOKUP);
  fuxi_modem_put32(lookup + 20, 13u);
  CHECK(fuxi_modem_qrtr_lookup(lookup, sizeof(lookup), &node, &port, &service, &instance) == -1);
  CHECK(fuxi_modem_qrtr_lookup(nullptr, sizeof(lookup), &node, &port, &service, &instance) == -1);
  CHECK(fuxi_modem_qrtr_lookup(lookup, sizeof(lookup), nullptr, &port, &service, &instance) == -1);

  // RESUME_TX packet layout.
  uint8_t resume[FUXI_MODEM_QRTR_CTRL_PACKET];
  CHECK(fuxi_modem_qrtr_resume_tx(resume, 1u, 2u, 3u, 4u) == FUXI_MODEM_QRTR_CTRL_PACKET);
  CHECK(fuxi_modem_le32(resume + 0) == 1u && fuxi_modem_le32(resume + 4) == FUXI_MODEM_QRTR_RESUME_TX);
  CHECK(fuxi_modem_le32(resume + 8) == 1u && fuxi_modem_le32(resume + 12) == 2u);
  CHECK(fuxi_modem_le32(resume + 20) == 20u && fuxi_modem_le32(resume + 24) == 3u && fuxi_modem_le32(resume + 28) == 4u);
  CHECK(fuxi_modem_le32(resume + 32) == FUXI_MODEM_QRTR_RESUME_TX && fuxi_modem_le32(resume + 36) == 1u);
  CHECK(fuxi_modem_le32(resume + 40) == 2u && fuxi_modem_le32(resume + 44) == 0u && fuxi_modem_le32(resume + 48) == 0u);
}

static void test_qrtr_data_packet() {
  uint8_t packet[40];
  std::memset(packet, 0xa5, sizeof(packet));
  const uint8_t payload[5] = {0x11u, 0x22u, 0x33u, 0x44u, 0x55u};
  CHECK(fuxi_modem_qrtr_data(packet, sizeof(packet), 1u, 2u, 3u, 4u, payload, sizeof(payload)) == 40u);
  CHECK(fuxi_modem_le32(packet + 0) == 1u && fuxi_modem_le32(packet + 4) == FUXI_MODEM_QRTR_DATA);
  CHECK(fuxi_modem_le32(packet + 8) == 1u && fuxi_modem_le32(packet + 12) == 2u);
  CHECK(fuxi_modem_le32(packet + 16) == 0u && fuxi_modem_le32(packet + 20) == 5u);
  CHECK(fuxi_modem_le32(packet + 24) == 3u && fuxi_modem_le32(packet + 28) == 4u);
  for (unsigned i = 0; i < 5; ++i) CHECK(packet[32 + i] == payload[i]);
  CHECK(packet[37] == 0u && packet[38] == 0u && packet[39] == 0u);
  // Exact capacity works; one byte less, null arguments, short buffers and overflow are rejected.
  CHECK(fuxi_modem_qrtr_data(packet, 39u, 1u, 2u, 3u, 4u, payload, sizeof(payload)) == 0u);
  CHECK(fuxi_modem_qrtr_data(packet, sizeof(packet), 1u, 2u, 3u, 4u, nullptr, 1u) == 0u);
  CHECK(fuxi_modem_qrtr_data(nullptr, sizeof(packet), 1u, 2u, 3u, 4u, payload, 1u) == 0u);
  CHECK(fuxi_modem_qrtr_data(packet, 31u, 1u, 2u, 3u, 4u, payload, 0u) == 0u);
  CHECK(fuxi_modem_qrtr_data(packet, sizeof(packet), 1u, 2u, 3u, 4u, nullptr, 0u) == 32u);
  CHECK(fuxi_modem_qrtr_data(packet, sizeof(packet), 1u, 2u, 3u, 4u, payload, 0xffffffffu) == 0u);
  CHECK(fuxi_modem_qrtr_data(packet, sizeof(packet), 1u, 2u, 3u, 4u, payload, 0xfffffffeu) == 0u);
  CHECK(fuxi_modem_qrtr_data(packet, 0xffffffffu, 1u, 2u, 3u, 4u, payload, 0u) == 32u);
}

static void test_rmtfs_protocol() {
  static uint8_t fileMain[2048];
  static uint8_t fileFsg[1024];
  static uint8_t window[4096];
  uint8_t request[128], answer[64];
  FuxiModemRmtfs rmtfs;
  fuxi_modem_rmtfs_init(&rmtfs);
  CHECK(std::strcmp(rmtfs.file[0].path, "/boot/modem_fs1") == 0 && std::strcmp(rmtfs.file[0].partition, "modemst1") == 0);
  CHECK(std::strcmp(rmtfs.file[1].path, "/boot/modem_fs2") == 0 && std::strcmp(rmtfs.file[1].partition, "modemst2") == 0);
  CHECK(std::strcmp(rmtfs.file[2].path, "/boot/modem_fsc") == 0 && std::strcmp(rmtfs.file[2].partition, "fsc") == 0);
  CHECK(std::strcmp(rmtfs.file[3].path, "/boot/modem_fsg") == 0 && std::strcmp(rmtfs.file[3].partition, "fsg") == 0);
  CHECK(rmtfs.file[0].data == nullptr && rmtfs.window == nullptr && rmtfs.shared == 0u);
  std::memset(fileMain, 0x5c, sizeof(fileMain));
  std::memset(fileFsg, 0x3a, sizeof(fileFsg));
  std::memset(window, 0, sizeof(window));
  rmtfs.file[0].data = fileMain;
  rmtfs.file[0].size = sizeof(fileMain);
  rmtfs.file[3].data = fileFsg;
  rmtfs.file[3].size = sizeof(fileFsg);
  rmtfs.window = window;
  rmtfs.pa = 0x9c900000ull;
  rmtfs.size = sizeof(window);
  rmtfs.shared = 1u;

  // OPEN /boot/modem_fs1 -> handle 1.
  size_t length = qmiOpen(request, 0x1234u, "/boot/modem_fs1");
  uint32_t n = fuxi_modem_rmtfs_answer(&rmtfs, request, (uint32_t)length, answer, sizeof(answer));
  CHECK(n == 21u);
  CHECK(answer[0] == 2u && answer[1] == 0x34u && answer[2] == 0x12u);
  CHECK(answer[3] == FUXI_MODEM_RMTFS_OPEN && answer[4] == 0u);
  CHECK((uint16_t)(answer[5] | (uint16_t)answer[6] << 8) == 14u);
  CHECK(answer[7] == 0x02u && answer[8] == 4u && answer[9] == 0u && answer[10] == 0u && answer[11] == 0u);
  CHECK(answer[12] == 0u && answer[13] == 0u);
  CHECK(answer[14] == 0x10u && answer[15] == 4u && answer[16] == 0u && fuxi_modem_le32(answer + 17) == 1u);
  CHECK(rmtfs.file[0].open == 1u && rmtfs.opens == 1u && rmtfs.requests == 1u && rmtfs.last_message == FUXI_MODEM_RMTFS_OPEN);
  CHECK(rmtfs.refused == 0u);

  // Wrong path, missing partition data and null data are refused with internal error 3.
  length = qmiOpen(request, 0x1235u, "/boot/modem_fs2");
  n = fuxi_modem_rmtfs_answer(&rmtfs, request, (uint32_t)length, answer, sizeof(answer));
  CHECK(n == 14u && answer[10] == 1u && answer[11] == 0u && answer[12] == 3u && answer[13] == 0u);
  CHECK(rmtfs.file[1].open == 0u && rmtfs.refused == 1u && rmtfs.last_error == FUXI_MODEM_QMI_ERR_INTERNAL);
  length = qmiOpen(request, 0x1236u, "/boot/modem_fs1/");
  n = fuxi_modem_rmtfs_answer(&rmtfs, request, (uint32_t)length, answer, sizeof(answer));
  CHECK(n == 14u && answer[10] == 1u && rmtfs.refused == 2u);
  rmtfs.file[0].data = nullptr;
  length = qmiOpen(request, 0x1237u, "/boot/modem_fs1");
  n = fuxi_modem_rmtfs_answer(&rmtfs, request, (uint32_t)length, answer, sizeof(answer));
  CHECK(n == 14u && answer[10] == 1u && answer[12] == 3u && rmtfs.refused == 3u);
  rmtfs.file[0].data = fileMain;

  // Open the fourth file -> handle 4.
  length = qmiOpen(request, 0x1238u, "/boot/modem_fsg");
  n = fuxi_modem_rmtfs_answer(&rmtfs, request, (uint32_t)length, answer, sizeof(answer));
  CHECK(n == 21u && fuxi_modem_le32(answer + 17) == 4u && rmtfs.file[3].open == 1u && rmtfs.opens == 2u);

  // ALLOC_BUFF: request 4096 bytes succeeds and returns the physical address; 4097 or unshared fails.
  const uint32_t allocSize = 4096u;
  length = qmiAlloc(request, 0x2000u, allocSize);
  n = fuxi_modem_rmtfs_answer(&rmtfs, request, (uint32_t)length, answer, sizeof(answer));
  CHECK(n == 25u && answer[14] == 0x10u && answer[15] == 8u && answer[16] == 0u);
  CHECK(fuxi_modem_le32(answer + 17) == 0x9c900000u && fuxi_modem_le32(answer + 21) == 0u);
  CHECK(answer[10] == 0u && answer[11] == 0u && rmtfs.allocs == 1u);
  const uint32_t tooBig = 4097u;
  length = qmiAlloc(request, 0x2001u, tooBig);
  n = fuxi_modem_rmtfs_answer(&rmtfs, request, (uint32_t)length, answer, sizeof(answer));
  CHECK(n == 14u && answer[10] == 1u && answer[12] == 3u && rmtfs.allocs == 1u);
  rmtfs.shared = 0u;
  length = qmiAlloc(request, 0x2002u, allocSize);
  n = fuxi_modem_rmtfs_answer(&rmtfs, request, (uint32_t)length, answer, sizeof(answer));
  CHECK(n == 14u && answer[10] == 1u && rmtfs.allocs == 1u);
  rmtfs.shared = 1u;

  // RW_IOVEC write: window at pa+512 -> fileMain sector 2 (offset 1024), one sector.
  for (unsigned i = 0; i < 512; ++i) window[512 + i] = (uint8_t)(i * 7u + 3u);
  uint8_t entries[1 + 2 * 12];
  entries[0] = 1u;
  putRwEntry(entries, 0, 2u, 0x9c900200u, 1u);
  length = qmiRw(request, 0x3000u, 1u, 1u, entries, (uint16_t)(1 + 12));
  n = fuxi_modem_rmtfs_answer(&rmtfs, request, (uint32_t)length, answer, sizeof(answer));
  CHECK(n == 14u && answer[10] == 0u && answer[11] == 0u && rmtfs.writes == 1u && rmtfs.sectors_written == 1u);
  for (unsigned i = 0; i < 512; ++i) CHECK(fileMain[1024 + i] == (uint8_t)(i * 7u + 3u));
  CHECK(fileMain[1023] == 0x5cu && fileMain[1536] == 0x5cu);

  // RW_IOVEC read with two iovecs: windows at pa+0 and pa+1024 from sectors 0 and 2.
  std::memset(window, 0, sizeof(window));
  for (unsigned i = 0; i < 512; ++i) fileMain[i] = (uint8_t)(i ^ 0x5au);
  entries[0] = 2u;
  putRwEntry(entries, 0, 0u, 0x9c900000u, 1u);
  putRwEntry(entries, 1, 2u, 0x9c900400u, 1u);
  length = qmiRw(request, 0x3001u, 1u, 0u, entries, (uint16_t)(1 + 2 * 12));
  n = fuxi_modem_rmtfs_answer(&rmtfs, request, (uint32_t)length, answer, sizeof(answer));
  CHECK(n == 14u && answer[10] == 0u && rmtfs.reads == 1u && rmtfs.sectors_read == 2u);
  for (unsigned i = 0; i < 512; ++i) CHECK(window[i] == (uint8_t)(i ^ 0x5au));
  for (unsigned i = 0; i < 512; ++i) CHECK(window[1024 + i] == (uint8_t)(i * 7u + 3u));
  CHECK(window[512] == 0u && window[1536] == 0u);

  // Atomicity: one valid write iovec followed by an out-of-range physical one leaves everything unchanged.
  std::memset(window, 0x77, 1024);
  const uint8_t sentinel = fileMain[0];
  const uint64_t writtenBefore = rmtfs.sectors_written;
  entries[0] = 2u;
  putRwEntry(entries, 0, 0u, 0x9c900000u, 1u);
  putRwEntry(entries, 1, 1u, (uint32_t)(rmtfs.pa + rmtfs.size), 1u);
  length = qmiRw(request, 0x3002u, 1u, 1u, entries, (uint16_t)(1 + 2 * 12));
  n = fuxi_modem_rmtfs_answer(&rmtfs, request, (uint32_t)length, answer, sizeof(answer));
  CHECK(n == 14u && answer[10] == 1u && answer[12] == 1u && rmtfs.sectors_written == writtenBefore);
  CHECK(fileMain[0] == sentinel && rmtfs.writes == 1u && rmtfs.refused == 6u);

  // Bounds: physical below pa, sector past end of file, and physical+size overflow past the shared buffer.
  entries[0] = 1u;
  putRwEntry(entries, 0, 0u, 0x9c8fffffu, 1u);
  length = qmiRw(request, 0x3003u, 1u, 0u, entries, (uint16_t)(1 + 12));
  n = fuxi_modem_rmtfs_answer(&rmtfs, request, (uint32_t)length, answer, sizeof(answer));
  CHECK(n == 14u && answer[10] == 1u && answer[12] == 1u && rmtfs.reads == 1u);
  putRwEntry(entries, 0, 4u, 0x9c900000u, 1u);
  length = qmiRw(request, 0x3004u, 1u, 0u, entries, (uint16_t)(1 + 12));
  n = fuxi_modem_rmtfs_answer(&rmtfs, request, (uint32_t)length, answer, sizeof(answer));
  CHECK(n == 14u && answer[10] == 1u && answer[12] == 1u && rmtfs.reads == 1u);
  putRwEntry(entries, 0, 0u, (uint32_t)(rmtfs.pa + rmtfs.size - 256u), 1u);
  length = qmiRw(request, 0x3005u, 1u, 0u, entries, (uint16_t)(1 + 12));
  n = fuxi_modem_rmtfs_answer(&rmtfs, request, (uint32_t)length, answer, sizeof(answer));
  CHECK(n == 14u && answer[10] == 1u && answer[12] == 1u && rmtfs.reads == 1u);

  // Invalid caller, unopened file, malformed direction/entries.
  uint8_t callerRequest[64];
  size_t callerLength = qmiCaller(callerRequest, 0x4000u, FUXI_MODEM_RMTFS_RW_IOVEC, 0u);
  callerLength = qmiTlv(callerRequest, callerLength, 2u, "\x00", 1u);
  entries[0] = 1u;
  putRwEntry(entries, 0, 0u, 0x9c900000u, 1u);
  callerLength = qmiTlv(callerRequest, callerLength, 3u, entries, (uint16_t)(1 + 12));
  qmiFinish(callerRequest, callerLength);
  n = fuxi_modem_rmtfs_answer(&rmtfs, callerRequest, (uint32_t)callerLength, answer, sizeof(answer));
  CHECK(n == 14u && answer[10] == 1u && answer[12] == 1u);
  length = qmiRw(request, 0x4001u, 2u, 0u, entries, (uint16_t)(1 + 12));
  n = fuxi_modem_rmtfs_answer(&rmtfs, request, (uint32_t)length, answer, sizeof(answer));
  CHECK(n == 14u && answer[10] == 1u && answer[12] == 1u);
  const uint8_t badDirection[2] = {0u, 0u};
  length = qmiCaller(request, 0x4002u, FUXI_MODEM_RMTFS_RW_IOVEC, 1u);
  length = qmiTlv(request, length, 2u, badDirection, 2u);
  length = qmiTlv(request, length, 3u, entries, (uint16_t)(1 + 12));
  qmiFinish(request, length);
  n = fuxi_modem_rmtfs_answer(&rmtfs, request, (uint32_t)length, answer, sizeof(answer));
  CHECK(n == 14u && answer[10] == 1u && answer[12] == 1u);
  entries[0] = 2u;
  length = qmiRw(request, 0x4003u, 1u, 0u, entries, (uint16_t)(1 + 12));
  n = fuxi_modem_rmtfs_answer(&rmtfs, request, (uint32_t)length, answer, sizeof(answer));
  CHECK(n == 14u && answer[10] == 1u && answer[12] == 1u);
  std::memset(request, 0, sizeof(request));
  length = qmiBegin(request, 0x4004u, FUXI_MODEM_RMTFS_RW_IOVEC);
  qmiFinish(request, length);
  n = fuxi_modem_rmtfs_answer(&rmtfs, request, (uint32_t)length, answer, sizeof(answer));
  CHECK(n == 14u && answer[10] == 1u && answer[12] == 1u);

  // CLOSE -> reopen, GET_DEV_ERROR, unknown message, and non-requests.
  length = qmiCaller(request, 0x5000u, FUXI_MODEM_RMTFS_CLOSE, 1u);
  qmiFinish(request, length);
  n = fuxi_modem_rmtfs_answer(&rmtfs, request, (uint32_t)length, answer, sizeof(answer));
  CHECK(n == 14u && answer[10] == 0u && rmtfs.file[0].open == 0u);
  entries[0] = 1u;
  length = qmiRw(request, 0x5001u, 1u, 0u, entries, (uint16_t)(1 + 12));
  n = fuxi_modem_rmtfs_answer(&rmtfs, request, (uint32_t)length, answer, sizeof(answer));
  CHECK(n == 14u && answer[10] == 1u && answer[12] == 1u);
  length = qmiCaller(request, 0x5002u, FUXI_MODEM_RMTFS_CLOSE, 99u);
  qmiFinish(request, length);
  n = fuxi_modem_rmtfs_answer(&rmtfs, request, (uint32_t)length, answer, sizeof(answer));
  CHECK(n == 14u && answer[10] == 1u && answer[12] == 1u);
  length = qmiOpen(request, 0x5003u, "/boot/modem_fs1");
  n = fuxi_modem_rmtfs_answer(&rmtfs, request, (uint32_t)length, answer, sizeof(answer));
  CHECK(n == 21u && rmtfs.file[0].open == 1u && fuxi_modem_le32(answer + 17) == 1u);
  length = qmiBegin(request, 0x5004u, FUXI_MODEM_RMTFS_GET_DEV_ERROR);
  qmiFinish(request, length);
  n = fuxi_modem_rmtfs_answer(&rmtfs, request, (uint32_t)length, answer, sizeof(answer));
  CHECK(n == 18u && answer[10] == 0u && answer[14] == 0x10u && answer[15] == 1u && answer[17] == 0u);
  length = qmiBegin(request, 0x5005u, 0x0077u);
  qmiFinish(request, length);
  n = fuxi_modem_rmtfs_answer(&rmtfs, request, (uint32_t)length, answer, sizeof(answer));
  CHECK(n == 14u && answer[10] == 1u && answer[12] == 1u);
  request[0] = 2u;
  CHECK(fuxi_modem_rmtfs_answer(&rmtfs, request, (uint32_t)length, answer, sizeof(answer)) == 0u);
  request[0] = 0u;
  CHECK(fuxi_modem_rmtfs_answer(&rmtfs, request, 6u, answer, sizeof(answer)) == 0u);
  CHECK(fuxi_modem_rmtfs_answer(&rmtfs, request, (uint32_t)length, answer, 31u) == 0u);
  CHECK(fuxi_modem_rmtfs_answer(nullptr, request, (uint32_t)length, answer, sizeof(answer)) == 0u);
  CHECK(fuxi_modem_rmtfs_answer(&rmtfs, nullptr, (uint32_t)length, answer, sizeof(answer)) == 0u);
  CHECK(fuxi_modem_rmtfs_answer(&rmtfs, request, (uint32_t)length, nullptr, sizeof(answer)) == 0u);

  // TLV helper bounds.
  uint32_t size = 0;
  CHECK(fuxi_modem_qmi_tlv(request, 6u, 1u, &size) == nullptr);
  uint8_t truncated[10] = {0u, 0u, 0u, 1u, 0u, 3u, 0u, 0x02u, 4u, 0u};
  CHECK(fuxi_modem_qmi_tlv(truncated, sizeof(truncated), 0x02u, &size) == nullptr);
  CHECK(fuxi_modem_qmi_tlv(nullptr, sizeof(truncated), 0x02u, &size) == nullptr);
}

int main() {
  test_assign_page_layout_and_bounds();
  test_qrtr_ctrl_and_lookup();
  test_qrtr_data_packet();
  test_rmtfs_protocol();
  std::printf("modem_protocol_host: PASS (%d checks)\n", gChecks);
  return 0;
}
