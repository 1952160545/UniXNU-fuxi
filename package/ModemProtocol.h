// SPDX-License-Identifier: MIT
// Pure, host-tested helpers for the fuxi modem (MPSS) board layer: no hardware, no allocation.
// Adapts the parameter-page and QRTR control layouts from the iOS 16 fuxi-modem prototype
// (fuxi_modem_proto.h, MIT), themselves following Linux qcom_scm_assign_mem() and
// drivers/soc/qcom/qrtr (net/qrtr/ns.c) and HakiOS hakios.mpss.c.
#ifndef FUXI_MODEM_PROTOCOL_H
#define FUXI_MODEM_PROTOCOL_H

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

// ---- TrustZone MP_ASSIGN (SIP svc 0x0c, cmd 0x16, arginfo 0x1117) ----
#define FUXI_MODEM_VMID_HLOS 3u
#define FUXI_MODEM_VMID_MSS_MSA 15u
#define FUXI_MODEM_PERM_RW 6u
#define FUXI_MODEM_ASSIGN_ARGINFO 0x1117u
#define FUXI_MODEM_ASSIGN_PAGE 4096u

static inline void fuxi_modem_put16(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

static inline void fuxi_modem_put32(uint8_t *p, uint32_t v)
{
    fuxi_modem_put16(p, v);
    fuxi_modem_put16(p + 2, v >> 16);
}

static inline void fuxi_modem_put64(uint8_t *p, uint64_t v)
{
    fuxi_modem_put32(p, (uint32_t)v);
    fuxi_modem_put32(p + 4, (uint32_t)(v >> 32));
}

static inline uint32_t fuxi_modem_le32(const uint8_t *p)
{
    return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

// Builds the MP_ASSIGN parameter page (page is 4096 bytes, page_pa its 4 KiB-aligned physical address):
// +0 memory list {pa, size}, +64 source VMID list, +128 destination entries {vmid, perms, u64 context, u32 context size, reserved},
// +240..271 the extra arguments that do not fit in registers x2..x5. Returns 0 and fills args[0..3] (x2..x5), or -1 on bad arguments.
static inline int fuxi_modem_assign_page(uint8_t *page, uint64_t page_pa, uint64_t mem_pa, uint64_t mem_size,
                                         const uint32_t *sources, unsigned source_count, const uint32_t *vmids,
                                         const uint32_t *perms, unsigned destination_count, uint64_t args[4])
{
    if (!page || !sources || !vmids || !perms || !args || !source_count || source_count > 3 || !destination_count ||
        destination_count > 3 || !mem_size || (page_pa & 0xfffu) || (mem_pa & 0xfffu))
        return -1;
    memset(page, 0, FUXI_MODEM_ASSIGN_PAGE);
    fuxi_modem_put64(page, mem_pa);
    fuxi_modem_put64(page + 8, mem_size);
    for (unsigned i = 0; i < source_count; ++i) fuxi_modem_put32(page + 64 + 4 * i, sources[i]);
    for (unsigned i = 0; i < destination_count; ++i) {
        uint8_t *dest = page + 128 + 24 * i;
        fuxi_modem_put32(dest, vmids[i]);
        fuxi_modem_put32(dest + 4, perms[i]);
    }
    fuxi_modem_put64(page + 240, (uint64_t)source_count * 4u);
    fuxi_modem_put64(page + 248, page_pa + 128u);
    fuxi_modem_put64(page + 256, (uint64_t)destination_count * 24u);
    fuxi_modem_put64(page + 264, 0);
    args[0] = page_pa;
    args[1] = 16;
    args[2] = page_pa + 64u;
    args[3] = page_pa + 240u;
    return 0;
}

// ---- QRTR v1 control packets (name-service queries and flow control) ----
#define FUXI_MODEM_QRTR_HEADER 32u
#define FUXI_MODEM_QRTR_CTRL_PACKET 52u
#define FUXI_MODEM_QRTR_PORT_CTRL 0xfffffffeu
#define FUXI_MODEM_QRTR_NEW_SERVER 4u
#define FUXI_MODEM_QRTR_DEL_SERVER 5u
#define FUXI_MODEM_QRTR_RESUME_TX 7u
#define FUXI_MODEM_QRTR_NEW_LOOKUP 10u
#define FUXI_MODEM_QRTR_DATA 1u

// ---- QMI helpers (shared by RMTFS and future service probes) ----
// Value of TLV type in a whole QMI message (7-byte header plus TLVs); returns NULL when absent or malformed.
static inline const uint8_t *fuxi_modem_qmi_tlv(const uint8_t *message, uint32_t length, uint8_t type, uint32_t *size)
{
    if (!message || length < 7u) return NULL;
    uint32_t payload = (uint32_t)message[5] | (uint32_t)message[6] << 8;
    if (payload > length - 7u) payload = length - 7u;
    for (uint32_t at = 7u; at + 3u <= 7u + payload;) {
        const uint32_t n = (uint32_t)message[at + 1] | (uint32_t)message[at + 2] << 8;
        if (n > 7u + payload - at - 3u) return NULL;
        if (message[at] == type) {
            if (size) *size = n;
            return message + at + 3u;
        }
        at += 3u + n;
    }
    return NULL;
}

// ---- RMTFS v1 (QMI service 14): modem opens /boot/modem_fsN, asks for the shared buffer, then reads/writes 512-byte sectors.
// The file data is an in-memory copy of the EFS partition: writes stay in RAM and never reach storage. ----
#define FUXI_MODEM_RMTFS_SERVICE 14u
#define FUXI_MODEM_RMTFS_INSTANCE 1u
#define FUXI_MODEM_RMTFS_SECTOR 512u
#define FUXI_MODEM_RMTFS_FILES 4u
#define FUXI_MODEM_RMTFS_OPEN 1u
#define FUXI_MODEM_RMTFS_CLOSE 2u
#define FUXI_MODEM_RMTFS_RW_IOVEC 3u
#define FUXI_MODEM_RMTFS_ALLOC_BUFF 4u
#define FUXI_MODEM_RMTFS_GET_DEV_ERROR 5u
#define FUXI_MODEM_QMI_RESULT_FAILURE 1u
#define FUXI_MODEM_QMI_ERR_MALFORMED 1u
#define FUXI_MODEM_QMI_ERR_INTERNAL 3u

typedef struct {
    const char *path, *partition;
    uint8_t *data;
    uint64_t size;
    uint8_t open;
} FuxiModemRmtfsFile;

typedef struct {
    FuxiModemRmtfsFile file[FUXI_MODEM_RMTFS_FILES];
    volatile uint8_t *window;  // shared buffer mapped write-combined in the kernel
    uint64_t pa;
    uint32_t size;
    uint8_t shared;
    uint32_t requests, refused, opens, reads, writes, allocs;
    uint64_t sectors_read, sectors_written;
    uint16_t last_message, last_error;
} FuxiModemRmtfs;

static inline void fuxi_modem_rmtfs_init(FuxiModemRmtfs *rmtfs)
{
    static const char *const paths[FUXI_MODEM_RMTFS_FILES] = {
        "/boot/modem_fs1", "/boot/modem_fs2", "/boot/modem_fsc", "/boot/modem_fsg"};
    static const char *const partitions[FUXI_MODEM_RMTFS_FILES] = {"modemst1", "modemst2", "fsc", "fsg"};
    memset(rmtfs, 0, sizeof *rmtfs);
    for (unsigned i = 0; i < FUXI_MODEM_RMTFS_FILES; ++i) {
        rmtfs->file[i].path = paths[i];
        rmtfs->file[i].partition = partitions[i];
    }
}

// Caller id from TLV 1: one-based file index (HakiOS convention). Returns FUXI_MODEM_RMTFS_FILES when invalid.
static inline unsigned fuxi_modem_rmtfs_caller(const uint8_t *message, uint32_t length)
{
    uint32_t size = 0;
    const uint8_t *value = fuxi_modem_qmi_tlv(message, length, 1u, &size);
    if (!value || size != 4u) return FUXI_MODEM_RMTFS_FILES;
    const uint32_t id = fuxi_modem_le32(value);
    return id >= 1u && id <= FUXI_MODEM_RMTFS_FILES ? id - 1u : FUXI_MODEM_RMTFS_FILES;
}

// Answers one QMI request into out; returns the response length, or 0 when the message is not a request or out is too small.
static inline uint32_t fuxi_modem_rmtfs_answer(FuxiModemRmtfs *rmtfs, const uint8_t *message, uint32_t length, uint8_t *out,
                                               uint32_t capacity)
{
    if (!rmtfs || !message || length < 7u || message[0] != 0u || !out || capacity < 32u) return 0;
    const uint16_t message_id = (uint16_t)(message[3] | (uint16_t)message[4] << 8);
    uint16_t result = 0, error = 0;
    uint32_t extra = 0, size = 0;
    uint8_t *tlv = out + 14;  // result TLV (7 bytes) comes first
    unsigned file = FUXI_MODEM_RMTFS_FILES;
    rmtfs->requests++;
    rmtfs->last_message = message_id;
    switch (message_id) {
    case FUXI_MODEM_RMTFS_OPEN: {
        const uint8_t *path = fuxi_modem_qmi_tlv(message, length, 1u, &size);
        for (unsigned i = 0; path && i < FUXI_MODEM_RMTFS_FILES; ++i) {
            const char *expected = rmtfs->file[i].path;
            uint32_t n = 0;
            while (expected[n]) ++n;
            uint32_t at = 0;
            if (n == size)
                while (at < n && (uint8_t)expected[at] == path[at]) ++at;
            if (n == size && at == n) file = i;
        }
        if (file == FUXI_MODEM_RMTFS_FILES || !rmtfs->file[file].data) {
            result = FUXI_MODEM_QMI_RESULT_FAILURE;
            error = FUXI_MODEM_QMI_ERR_INTERNAL;
            break;
        }
        rmtfs->file[file].open = 1;
        rmtfs->opens++;
        tlv[0] = 0x10; fuxi_modem_put16(tlv + 1, 4u); fuxi_modem_put32(tlv + 3, file + 1u);
        extra = 7u;
        break;
    }
    case FUXI_MODEM_RMTFS_CLOSE:
        file = fuxi_modem_rmtfs_caller(message, length);
        if (file < FUXI_MODEM_RMTFS_FILES) rmtfs->file[file].open = 0;
        else {result = FUXI_MODEM_QMI_RESULT_FAILURE; error = FUXI_MODEM_QMI_ERR_MALFORMED;}
        break;
    case FUXI_MODEM_RMTFS_ALLOC_BUFF: {
        const uint8_t *value = fuxi_modem_qmi_tlv(message, length, 2u, &size);
        if (!value || size != 4u || fuxi_modem_le32(value) > rmtfs->size || !rmtfs->window || !rmtfs->shared) {
            result = FUXI_MODEM_QMI_RESULT_FAILURE;
            error = FUXI_MODEM_QMI_ERR_INTERNAL;
            break;
        }
        rmtfs->allocs++;
        tlv[0] = 0x10; fuxi_modem_put16(tlv + 1, 8u); fuxi_modem_put64(tlv + 3, rmtfs->pa);
        extra = 11u;
        break;
    }
    case FUXI_MODEM_RMTFS_RW_IOVEC: {
        uint32_t direction_size = 0, entries_size = 0;
        const uint8_t *direction = fuxi_modem_qmi_tlv(message, length, 2u, &direction_size);
        const uint8_t *entries = fuxi_modem_qmi_tlv(message, length, 3u, &entries_size);
        file = fuxi_modem_rmtfs_caller(message, length);
        if (file == FUXI_MODEM_RMTFS_FILES || !rmtfs->file[file].open || !rmtfs->file[file].data || !direction ||
            direction_size != 1u || !entries || entries_size < 1u || entries_size != 1u + 12u * entries[0] || !rmtfs->window ||
            !rmtfs->shared) {
            result = FUXI_MODEM_QMI_RESULT_FAILURE;
            error = FUXI_MODEM_QMI_ERR_MALFORMED;
            break;
        }
        const int write = direction[0] != 0u;
        const unsigned count = entries[0];
        // Validate every iovec first: a request is applied completely or not at all.
        for (unsigned e = 0; e < count; ++e) {
            const uint64_t sector = fuxi_modem_le32(entries + 1 + 12 * e);
            const uint64_t physical = fuxi_modem_le32(entries + 5 + 12 * e);
            const uint64_t sectors = fuxi_modem_le32(entries + 9 + 12 * e);
            const uint64_t bytes = sectors * FUXI_MODEM_RMTFS_SECTOR;
            if (physical < rmtfs->pa || physical - rmtfs->pa > rmtfs->size || bytes > rmtfs->size - (physical - rmtfs->pa) ||
                sector > rmtfs->file[file].size / FUXI_MODEM_RMTFS_SECTOR ||
                bytes > rmtfs->file[file].size - sector * FUXI_MODEM_RMTFS_SECTOR) {
                result = FUXI_MODEM_QMI_RESULT_FAILURE;
                error = FUXI_MODEM_QMI_ERR_MALFORMED;
                break;
            }
        }
        for (unsigned e = 0; !result && e < count; ++e) {
            const uint64_t sector = fuxi_modem_le32(entries + 1 + 12 * e);
            const uint64_t physical = fuxi_modem_le32(entries + 5 + 12 * e);
            const uint64_t sectors = fuxi_modem_le32(entries + 9 + 12 * e);
            const uint64_t bytes = sectors * FUXI_MODEM_RMTFS_SECTOR;
            uint8_t *file_data = rmtfs->file[file].data + sector * FUXI_MODEM_RMTFS_SECTOR;
            volatile uint8_t *window = rmtfs->window + (physical - rmtfs->pa);
            if (write) {
                for (uint64_t i = 0; i < bytes; ++i) file_data[i] = window[i];
                rmtfs->sectors_written += sectors;
            } else {
                for (uint64_t i = 0; i < bytes; ++i) window[i] = file_data[i];
                rmtfs->sectors_read += sectors;
            }
        }
        if (!result) {
            if (write) rmtfs->writes++;
            else rmtfs->reads++;
        }
        break;
    }
    case FUXI_MODEM_RMTFS_GET_DEV_ERROR:
        tlv[0] = 0x10; fuxi_modem_put16(tlv + 1, 1u); tlv[3] = 0;
        extra = 4u;
        break;
    default:
        result = FUXI_MODEM_QMI_RESULT_FAILURE;
        error = FUXI_MODEM_QMI_ERR_MALFORMED;
        break;
    }
    if (result) {
        rmtfs->refused++;
        rmtfs->last_error = error;
        extra = 0;
    }
    out[0] = 2u;  // response
    out[1] = message[1];
    out[2] = message[2];
    out[3] = message[3];
    out[4] = message[4];
    fuxi_modem_put16(out + 5, 7u + extra);
    out[7] = 0x02; fuxi_modem_put16(out + 8, 4u); fuxi_modem_put16(out + 10, result); fuxi_modem_put16(out + 12, error);
    return 14u + extra;
}

// Packs a QRTR v1 DATA packet (header + padded payload); returns the packet length or 0 when it does not fit.
static inline uint32_t fuxi_modem_qrtr_data(uint8_t *packet, uint32_t capacity, uint32_t local_node, uint32_t from_port,
                                            uint32_t dst_node, uint32_t dst_port, const uint8_t *payload, uint32_t length)
{
    if (!packet || (!payload && length) || length > 0xffffffffu - 3u) return 0;
    const uint32_t padded = (length + 3u) & ~3u;
    if (padded > capacity || FUXI_MODEM_QRTR_HEADER > capacity - padded) return 0;
    fuxi_modem_put32(packet, 1u);
    fuxi_modem_put32(packet + 4, FUXI_MODEM_QRTR_DATA);
    fuxi_modem_put32(packet + 8, local_node);
    fuxi_modem_put32(packet + 12, from_port);
    fuxi_modem_put32(packet + 16, 0u);
    fuxi_modem_put32(packet + 20, length);
    fuxi_modem_put32(packet + 24, dst_node);
    fuxi_modem_put32(packet + 28, dst_port);
    for (uint32_t i = 0; i < padded; ++i) packet[FUXI_MODEM_QRTR_HEADER + i] = i < length ? payload[i] : 0u;
    return FUXI_MODEM_QRTR_HEADER + padded;
}

// A control packet from the local name service (local_node : PORT_CTRL) to node:port; returns the length (52).
static inline uint32_t fuxi_modem_qrtr_ctrl(uint8_t out[FUXI_MODEM_QRTR_CTRL_PACKET], uint32_t type, uint32_t local_node,
                                            uint32_t node, uint32_t port, const uint32_t words[4])
{
    fuxi_modem_put32(out, 1u);
    fuxi_modem_put32(out + 4, type);
    fuxi_modem_put32(out + 8, local_node);
    fuxi_modem_put32(out + 12, FUXI_MODEM_QRTR_PORT_CTRL);
    fuxi_modem_put32(out + 16, 0u);
    fuxi_modem_put32(out + 20, 20u);
    fuxi_modem_put32(out + 24, node);
    fuxi_modem_put32(out + 28, port);
    fuxi_modem_put32(out + 32, type);
    for (unsigned i = 0; i < 4; ++i) fuxi_modem_put32(out + 36 + 4 * i, words ? words[i] : 0u);
    return FUXI_MODEM_QRTR_CTRL_PACKET;
}

// Whether a lookup (service, instance) matches a local service. Low 8 bits are the version, high 24 bits the instance;
// zero in either field of the query means "any".
static inline int fuxi_modem_lookup_matches(uint32_t service, uint32_t instance, uint32_t ours_service, uint32_t ours_instance)
{
    if (service != ours_service) return 0;
    const uint32_t want_version = instance & 0xffu, ours_version = ours_instance & 0xffu;
    const uint32_t want_instance = instance >> 8, our_instance = ours_instance >> 8;
    return (!want_version || want_version == ours_version) && (!want_instance || want_instance == our_instance);
}

// Parses a NEW_LOOKUP control packet. Returns 0 and fills the requester (node, port) and (service, instance), or -1.
static inline int fuxi_modem_qrtr_lookup(const uint8_t *packet, uint32_t length, uint32_t *node, uint32_t *port,
                                         uint32_t *service, uint32_t *instance)
{
    if (!packet || !node || !port || !service || !instance) return -1;
    if (length < FUXI_MODEM_QRTR_HEADER + 12u || fuxi_modem_le32(packet) != 1u ||
        fuxi_modem_le32(packet + 4) != FUXI_MODEM_QRTR_NEW_LOOKUP)
        return -1;
    const uint32_t size = fuxi_modem_le32(packet + 20);
    if (size < 12u || size > length - FUXI_MODEM_QRTR_HEADER) return -1;
    *node = fuxi_modem_le32(packet + 8);
    *port = fuxi_modem_le32(packet + 12);
    *service = fuxi_modem_le32(packet + FUXI_MODEM_QRTR_HEADER + 4);
    *instance = fuxi_modem_le32(packet + FUXI_MODEM_QRTR_HEADER + 8);
    return 0;
}

// QRTR v1 RESUME_TX: from=(local_node, dst_port) to=(src_node, src_port); payload {cmd=7, client.node=local_node,
// client.port=dst_port, 0, 0}, matching Linux net/qrtr/af_qrtr.c qrtr_send_resume_tx().
static inline uint32_t fuxi_modem_qrtr_resume_tx(uint8_t out[FUXI_MODEM_QRTR_CTRL_PACKET], uint32_t local_node,
                                                uint32_t dst_port, uint32_t src_node, uint32_t src_port)
{
    fuxi_modem_put32(out, 1u);
    fuxi_modem_put32(out + 4, FUXI_MODEM_QRTR_RESUME_TX);
    fuxi_modem_put32(out + 8, local_node);
    fuxi_modem_put32(out + 12, dst_port);
    fuxi_modem_put32(out + 16, 0u);
    fuxi_modem_put32(out + 20, 20u);
    fuxi_modem_put32(out + 24, src_node);
    fuxi_modem_put32(out + 28, src_port);
    fuxi_modem_put32(out + 32, FUXI_MODEM_QRTR_RESUME_TX);
    fuxi_modem_put32(out + 36, local_node);
    fuxi_modem_put32(out + 40, dst_port);
    fuxi_modem_put32(out + 44, 0u);
    fuxi_modem_put32(out + 48, 0u);
    return FUXI_MODEM_QRTR_CTRL_PACKET;
}

#ifdef __cplusplus
}
#endif
#endif
