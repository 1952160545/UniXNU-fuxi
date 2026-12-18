// SPDX-License-Identifier: BSD-2-Clause-Patent
// Modem firmware files for ModemProbe.cpp: a private copy of the "modem:" reader in AdspFirmware.c with its own partition
// cache and image slots, so the ADSP and modem threads never share FatVolume/QcomMdtSplit state. Reads the device's own split
// image NAME.b00, NAME.b01, ... (or a single NAME.elf) in /image of modem_a (else modem_b), a FAT volume read in place through
// the UFS driver; nothing is installed and the boot image does not grow. Plain reads on the caller's thread (the modem thread is
// the only caller and runs no interrupt work). Also loads whole EFS partitions into RAM for RMTFS (writes stay in RAM).
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/errno.h>
#include <IOKit/IOLib.h>
#include "FatVolume.h"
#include "QcomMdt.h"

int fuxi_modem_fw_open(const char *name, void **handle, uint64_t *size);
int fuxi_modem_fw_read(void *handle, uint64_t offset, void *to, size_t length);
void fuxi_modem_fw_close(void *handle);
int fuxi_modem_fw_load_partition(const char *name, uint64_t max_bytes, void **out, uint64_t *size);
void fuxi_modem_fw_free_partition(void *data, uint64_t size);

extern int native_ufs_part_find(const char *name, uint32_t *lun, uint64_t *first, uint64_t *blocks) __attribute__((weak_import));
extern int native_ufs_part_read(uint32_t lun, uint64_t lba, uint32_t blocks, void *dst) __attribute__((weak_import));

struct partition {
    uint32_t lun;
    uint64_t first, blocks;
    uint64_t cached;  // block in block (UINT64_MAX: none)
    uint8_t block[4096];
};

struct fw_volume {
    struct partition part;
    FatVolume fat;
};
static struct fw_volume *gFw;

// Bytes of the partition: whole blocks straight into to, the ends of a range through the one-block cache.
static int partitionRead(void *context, uint64_t offset, void *to, size_t length)
{
    struct partition *p = context;
    uint8_t *out = to;
    if (!p || offset > p->blocks * 4096 || length > p->blocks * 4096 - offset) return EIO;
    while (length) {
        const uint64_t lba = offset / 4096;
        const size_t within = (size_t)(offset % 4096);
        if (!within && length >= 4096) {
            const uint32_t n = length / 4096 > 256 ? 256 : (uint32_t)(length / 4096);
            if (!native_ufs_part_read(p->lun, p->first + lba, n, out)) return EIO;
            out += (size_t)n * 4096; offset += (uint64_t)n * 4096; length -= (size_t)n * 4096;
            continue;
        }
        if (p->cached != lba) {
            p->cached = UINT64_MAX;
            if (!native_ufs_part_read(p->lun, p->first + lba, 1, p->block)) return EIO;
            p->cached = lba;
        }
        const size_t take = 4096 - within < length ? 4096 - within : length;
        memcpy(out, p->block + within, take);
        out += take; offset += take; length -= take;
    }
    return 0;
}

static int mountPartition(void)
{
    static const char *const names[] = {"modem_a", "modem_b"};
    if (gFw) return 0;
    if (!native_ufs_part_find || !native_ufs_part_read) return ENXIO;
    struct fw_volume *fv = IOMallocType(struct fw_volume);
    if (!fv) return ENOMEM;
    int rc = ENOENT;
    for (unsigned i = 0; i < 2 && rc; ++i) {
        uint32_t lun = 0;
        uint64_t first = 0, blocks = 0;
        // ENXIO while the UFS driver is not ready yet: the caller tries again later
        if (!native_ufs_part_find(names[i], &lun, &first, &blocks)) {rc = ENXIO; continue;}
        fv->part.lun = lun;
        fv->part.first = first;
        fv->part.blocks = blocks;
        fv->part.cached = UINT64_MAX;
        rc = fat_mount(&fv->fat, blocks * 4096, partitionRead, &fv->part) ? EFTYPE : 0;
    }
    if (rc) {IOFreeType(fv, struct fw_volume); return rc;}
    gFw = fv;
    return 0;
}

struct modem_image {
    FatVolume *volume;
    uint8_t single;
    QcomMdtSplit split;
    FatFile piece[QCOM_MDT_MAX_SEGMENTS];
    FatFile single_file;
};

static int pieceRead(void *context, unsigned piece, uint64_t offset, void *to, size_t length)
{
    struct modem_image *m = context;
    if (piece >= QCOM_MDT_MAX_SEGMENTS) return EIO;
    return fat_read(m->volume, &m->piece[piece], offset, to, length);
}

int fuxi_modem_fw_open(const char *name, void **handle, uint64_t *size)
{
    if (!name || !name[0] || !handle || !size) return EINVAL;
    int rc = mountPartition();
    if (rc) return rc;
    struct modem_image *m = IOMallocType(struct modem_image);
    if (!m) return ENOMEM;
    bzero(m, sizeof *m);
    m->volume = &gFw->fat;
    char path[48];
    snprintf(path, sizeof path, "image/%s.b00", name);
    FatFile headers;
    rc = fat_open(m->volume, path, &headers);
    if (rc == FatNotFound) {
        snprintf(path, sizeof path, "image/%s.elf", name);
        rc = fat_open(m->volume, path, &m->single_file);
        if (rc == FatNotFound) rc = ENOENT;
        else if (rc) rc = EIO;
        else if (m->single_file.directory || m->single_file.size < 52) rc = EFTYPE;
        if (rc) {IOFreeType(m, struct modem_image); return rc;}
        m->single = 1;
        *handle = m;
        *size = m->single_file.size;
        return 0;
    }
    if (rc) rc = EIO;
    else if (headers.size < 52 || headers.size > 64 * 1024) rc = EFTYPE;
    uint8_t *bytes = rc ? NULL : IOMallocData(headers.size);
    if (!rc && !bytes) rc = ENOMEM;
    if (!rc && fat_read(m->volume, &headers, 0, bytes, headers.size)) rc = EIO;
    if (!rc && qcom_mdt_split(&m->split, bytes, headers.size)) rc = EFTYPE;
    if (bytes) IOFreeData(bytes, headers.size);
    for (unsigned i = 0; !rc && i < m->split.count; ++i) {
        if (!m->split.piece[i].size) continue;
        snprintf(path, sizeof path, "image/%s.b%02u", name, i);
        if (fat_open(m->volume, path, &m->piece[i])) rc = ENOENT;
        else if (m->piece[i].size < m->split.piece[i].size) rc = EFTYPE;
    }
    if (rc) {IOFreeType(m, struct modem_image); return rc;}
    *handle = m;
    *size = m->split.size;
    return 0;
}

int fuxi_modem_fw_read(void *handle, uint64_t offset, void *to, size_t length)
{
    struct modem_image *m = handle;
    if (!m || !m->volume) return EBADF;
    if (m->single) return fat_read(m->volume, &m->single_file, offset, to, length) ? EIO : 0;
    return qcom_mdt_split_read(&m->split, pieceRead, m, offset, to, length) ? EIO : 0;
}

void fuxi_modem_fw_close(void *handle)
{
    struct modem_image *m = handle;
    if (m) IOFreeType(m, struct modem_image);
}

// Loads a whole UFS partition (for example modemst1) into RAM, with the same weak UFS hooks as the firmware reader. The caller owns
// the buffer and frees it with fuxi_modem_fw_free_partition; max_bytes bounds the allocation (and rejects oversized partitions).
int fuxi_modem_fw_load_partition(const char *name, uint64_t max_bytes, void **out, uint64_t *size)
{
    if (!name || !name[0] || !out || !size || !max_bytes) return EINVAL;
    *out = NULL;
    *size = 0;
    if (!native_ufs_part_find || !native_ufs_part_read) return ENXIO;
    uint32_t lun = 0;
    uint64_t first = 0, blocks = 0;
    if (!native_ufs_part_find(name, &lun, &first, &blocks)) return ENXIO;
    if (!blocks) return ENOENT;
    if (blocks > max_bytes / 4096) return EFBIG;
    const uint64_t bytes = blocks * 4096;
    uint8_t *data = IOMallocData((vm_size_t)bytes);
    if (!data) return ENOMEM;
    for (uint64_t done = 0; done < blocks;) {
        const uint32_t count = blocks - done > 256 ? 256 : (uint32_t)(blocks - done);
        if (!native_ufs_part_read(lun, first + done, count, data + done * 4096)) {
            IOFreeData(data, (vm_size_t)bytes);
            return EIO;
        }
        done += count;
    }
    *out = data;
    *size = bytes;
    return 0;
}

void fuxi_modem_fw_free_partition(void *data, uint64_t size)
{
    if (data && size) IOFreeData(data, (vm_size_t)size);
}
