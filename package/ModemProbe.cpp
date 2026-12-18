// SPDX-License-Identifier: BSD-2-Clause-Patent
// fuxi (Xiaomi 13, SM8550) modem (MPSS) board layer, off by default. Boot argument fuximodem=<n>:
//   0  disabled (default; no MMIO mapped, no SCM calls)
//   1  read-only survey: SMEM APPS<->MPSS partition and items, modem/adsp SMP2P slave-kernel bits, crash reason (SMEM 421),
//      AOSS/RSC/cmd-db (mss.lvl/cx.lvl), PAS query for modem(4)/dtb(0x26)/ipa(0xf)/adsp(1), and modem_dtb/modem firmware span/fit
//   2  core bring-up without GLINK/QRTR/RMTFS: wait for ADSP (when adsp>=2), SMP2P out item 428, AOSS load_state modem,
//      RPMh mss.lvl max on shared TCS 2, MP_ASSIGN DSM to MSS_MSA, PAS load/reset modem_dtb then modem, wait READY, drop mss vote
//      on HANDOVER, then poll SMP2P and log state/crash.
//   3  mode 2 plus the control plane: modem EFS partitions (modemst1/modemst2/fsc/fsg) are read into RAM for RMTFS (writes stay in
//      RAM and never touch storage), the 0x9c900000+0x280000 rmtfs buffer is shared with HLOS+MSS_MSA, and GLINK IPCRTR on SMEM
//      items 478/479/480 carries QRTR: name service lookup answers, the service locator (service 0x40) and RMTFS (service 14).
//      IPA, QMI service probes, AppleBaseband/CommCenter/SIM are not part of this stage; mode 4+ is capped to 3.
//
// Devicetree facts (from the fuxi iOS 16 prototype and the SM8550 DT): MPSS carveout 0x8a800000 + 0x10800000 (PAS 4), q6_mpss_dtb
// 0x9b000000 + 0x80000 (PAS 0x26), DSM 0xd4d00000 + 0x3300000 assigned to MSS_MSA, SMP2P item 428 out / 435 in with remote pid 1,
// IPCC client MPSS 2 (signal 0 GLINK, 2 SMP2P), AOSS message RAM 0xc300000, apps RSC DRV2 0x17a20000 (TCS block +0xd00), cmd-db
// 0x81c60000, SMEM 0x81d00000 + 0x200000, TCSR mutex 3 at 0x1f43000. MPSS PAS metadata must live below 4 GiB; the three 64 KiB
// slots at 0x9cc00000 (modem_dtb, modem, and the MP_ASSIGN parameter page) sit inside the never-started cdsp_region.
//
// Coexistence with AdspProbe (same rules as the iOS 16 fuxi_modem.c):
//   - IPCC receive stays owned by ADSP: this thread only writes IPCC_SEND doorbells and polls SMEM; it never enables MPSS receive
//     signals and never touches the GIC (SPI 229 remains ADSP's).
//   - The AOSS QMP channel opened by ADSP is reused as-is (QcomQmp sees it already open); the mailbox is checked empty before send.
//   - Shared apps RSC TCS 2 is used for the mss.lvl vote under AppsSmmuLock (same lock as Touch/CpuFreq/Audio/Video); RSC IRQ bit 2 is
//     never enabled, and completion is checked by polling irq_status or per-command CMD_STATUS_COMPL like CpuFreqProbe.
//   - SMC calls are serialized by the secure monitor; survey queries run before ADSP starts, bring-up runs after ADSP is ready + 3 s.
//   - The modem firmware reader (ModemFirmware.c) owns its own partition/FAT cache and never shares AdspFirmware's globals.
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <kern/thread.h>
#include <kern/clock.h>
#include <mach/mach_time.h>
#include <string.h>
#include <sys/errno.h>
#include <pexpert/pexpert.h>
extern "C" {
#include "QcomMdt.h"
#include "QcomGlink.h"
#include "QcomQmp.h"
#include "QcomQrtr.h"
#include "QcomRpmh.h"
#include "QcomScm.h"
#include "QcomSmem.h"
#include "QcomSmp2p.h"
int fuxi_modem_fw_open(const char *name, void **handle, uint64_t *size);
int fuxi_modem_fw_read(void *handle, uint64_t offset, void *to, size_t length);
void fuxi_modem_fw_close(void *handle);
int fuxi_modem_fw_load_partition(const char *name, uint64_t max_bytes, void **out, uint64_t *size);
void fuxi_modem_fw_free_partition(void *data, uint64_t size);
}
#include "ModemProtocol.h"
#include "AppsSmmuLock.h"

extern "C" {volatile int32_t native_modem_stats[16]; char native_modem_text[96];}

namespace {
enum Stage {
    StMapped = 1, StSurveyed = 2, StAdspWait = 3, StFirmware = 4, StSmp2p = 5, StLoadState = 6, StRails = 7, StDsm = 8, StDtb = 9,
    StLoaded = 10, StStarted = 11, StReady = 12, StGlink = 13, StChannel = 14, StHello = 15, StRmtfs = 16,
};
constexpr uint64_t kSmem = 0x81d00000, kSmemSize = 0x200000, kMutex = 0x1f40000 + 3 * 0x1000, kIpcc = 0x408000, kAoss = 0xc300000;
constexpr uint64_t kRscDrv = 0x17a20000, kRscTcs = 0xd00, kCmdDb = 0x81c60000, kCmdDbSize = 0x20000;
constexpr uint64_t kMpssBase = 0x8a800000, kMpssSize = 0x10800000, kDtbBase = 0x9b000000, kDtbSize = 0x80000;
constexpr uint64_t kDsmBase = 0xd4d00000, kDsmSize = 0x3300000;
constexpr uint64_t kRmtfsBase = 0x9c900000, kRmtfsSize = 0x280000, kMetaBase = 0x9cc00000, kMetaSlot = 0x10000;
constexpr uint64_t kAssignPage = kMetaBase + 2 * kMetaSlot, kCdspEnd = 0x9e900000;
static_assert(kMetaBase >= kRmtfsBase + kRmtfsSize && kAssignPage + FUXI_MODEM_ASSIGN_PAGE <= kCdspEnd &&
              kAssignPage + FUXI_MODEM_ASSIGN_PAGE <= 0x100000000ull,
              "modem metadata/assign slots must stay in cdsp_region below 4 GiB");
constexpr uint32_t kPasModem = 4u, kPasDtb = 0x26u, kPasIpa = 0x0fu, kPasAdsp = 1u;
constexpr uint32_t kSvcMp = 0x0cu, kMpAssign = 0x16u;
constexpr uint32_t kRemotePid = 1u, kAdspPid = 2u;
constexpr uint16_t kItemIn = 435, kItemOut = 428, kItemCrash = 421, kItemGlinkDesc = 478, kItemGlinkTx = 479, kItemGlinkRx = 480;
constexpr uint16_t kAdspItemIn = 443;
constexpr uint32_t kIpccClientMpss = 2u;
constexpr uint32_t kFatal = 1u << 0, kReady = 1u << 1, kHandover = 1u << 2;
constexpr unsigned kSharedTcs = 2u;
constexpr uint32_t kGlinkFifo = 0x4000u, kIntentSize = 0x4400u, kIntentCount = 8u;
constexpr uint32_t kLinkQueue = 64u, kLinkQueueBytes = 4128u;
constexpr uint32_t kQrtrLocalNode = 1u, kLocatorPort = 1u, kRmtfsPort = 2u;
constexpr uint64_t kEfsMaxSize = 16ull << 20;

// [0] stage (negative: failed step), [1] last error, [2] MPSS slave bits (-1 unknown), [3] survey items bitmap,
// [4] ADSP slave bits (-1 unknown), [5] QMP state, [6] RSC DRV id, [7] modem_dtb KiB, [8] modem KiB, [9] ready ms,
// [10] last SCM x0, [11] last SCM x1 low word, [12] PAS supported bits 0..3 (modem, dtb, ipa, adsp) | failed query bit 8,
// [13] voted bit 0 | handed over bit 1, [14] DSM assign rc, [15] flags (bit0 mapped, 1 MPSS partition, 2 global partition,
// 3 AOSS magic, 4..7 AOSS link words up at 0x0c/0x24/0x14/0x2c, 8 crash text, 9 voted, 10 handed over, 11 ready)

struct Window {IOMemoryMap *map; volatile uint8_t *va;};
bool mapWindow(Window &w, uint64_t base, uint64_t size, IOOptionBits cache = kIOMapInhibitCache) {
    IODeviceMemory *memory = IODeviceMemory::withRange(base, size);
    w.map = memory ? memory->map(kIOMapAnywhere | cache) : nullptr;
    if (memory) memory->release();
    w.va = w.map ? reinterpret_cast<volatile uint8_t *>(w.map->getVirtualAddress()) : nullptr;
    return w.va != nullptr;
}
void unmap(Window &w) {if (w.map) w.map->release(); w = {};}
uint32_t rd(const Window &w, uint64_t at) {return *reinterpret_cast<volatile uint32_t *>(w.va + at);}
void wr(const Window &w, uint64_t at, uint32_t value) {*reinterpret_cast<volatile uint32_t *>(w.va + at) = value; __asm__ volatile("dsb sy" ::: "memory");}

void stage(int value) {native_modem_stats[0] = value;}
void fail(int step, int error) {
    native_modem_stats[1] = error;
    native_modem_stats[0] = -step;
    printf("[fuxi-modem] failed stage=%d err=%d scm=%d/%#x\n", step, error, native_modem_stats[10], (uint32_t)native_modem_stats[11]);
}
void setText(const char *prefix, const char *text) {
    size_t at = 0;
    for (; prefix[at] && at < sizeof native_modem_text - 1; ++at) native_modem_text[at] = prefix[at];
    for (size_t i = 0; text[i] && at < sizeof native_modem_text - 1; ++i) native_modem_text[at++] = text[i];
    native_modem_text[at] = 0;
}

Window gSmemW, gMutex, gIpcc, gAoss, gRsc;
QcomSmem gSmem;
QcomSmemPartition gPart;
bool gPartOk;
QcomSmp2p gP2p;
QcomQmp gQmp;
QcomRscLayout gLayout;
QcomRpmhResource gMss;
bool gRailsKnown;
uint32_t gSlave;
bool gSlaveKnown, gVoted, gHandedOver;
unsigned gMode, gFastTicks;
uint64_t gBegan;

// ---- mode 3 link state (allocations are dynamic: no large __DATA arrays in the prelinked kernel) ----
struct LinkQueueEntry {uint32_t length; uint8_t data[kLinkQueueBytes];};
QcomGlink gGlink;
QcomGlinkChannel *gIpcrtr;
bool gGlinkStarted, gRmtfsLoaded;
uint8_t *gIntents;
LinkQueueEntry *gQueue;
uint32_t gQueueHead, gQueueCount, gQueueDropped;
QcomQrtr gQrtr;
FuxiModemRmtfs gRmtfs;
Window gRmtfsW;
uint32_t gLinkUps, gServers, gLookups, gLookupAnswers, gServloc, gServlocAnswers, gRmtfsErrorLogs;
char gServerText[200];
unsigned gServerTextAt, gServerLines;

// ---- SMEM (allocation under the TCSR hardware mutex; short critical section, never held across waits) ----
bool lockSmem() {
    for (unsigned i = 0; i < 1000; ++i) {
        wr(gMutex, 0, 1);
        if (rd(gMutex, 0) == 1) return true;
        IODelay(10);
    }
    return false;
}
void unlockSmem() {wr(gMutex, 0, 0);}
int allocItem(uint16_t itemId, uint32_t size) {
    if (!lockSmem()) return -16;
    const int rc = qcom_smem_alloc(&gSmem, &gPart, itemId, size);
    unlockSmem();
    return rc == QcomSmemExists ? 0 : rc;
}
volatile uint8_t *item(uint16_t id, uint32_t *size) {
    if (!gPartOk) return nullptr;
    uint32_t at = 0, bytes = 0;
    if (qcom_smem_find(&gSmem, &gPart, id, &at, &bytes)) return nullptr;
    if (size) *size = bytes;
    return gSmemW.va + at;
}
int slaveValue(uint16_t remotePid, uint16_t itemId, uint32_t *value) {
    QcomSmemPartition part;
    if (qcom_smem_partition(&gSmem, QCOM_SMEM_HOST_APPS, remotePid, &part)) return -1;
    uint32_t at = 0, bytes = 0;
    if (qcom_smem_find(&gSmem, &part, itemId, &at, &bytes)) return -1;
    QcomSmp2p view = {};
    view.in = reinterpret_cast<volatile uint32_t *>(gSmemW.va + at);
    view.local_pid = 0;
    view.remote_pid = remotePid;
    if (qcom_smp2p_check_in(view.in, 0, remotePid)) return -1;
    const int index = qcom_smp2p_find_in(&view, "slave-kernel");
    if (index < 0) return -1;
    *value = qcom_smp2p_in_value(&view, index);
    return 0;
}
void readCrashReason() {
    QcomSmemPartition global;
    uint32_t at = 0, size = 0;
    if (qcom_smem_partition(&gSmem, QCOM_SMEM_HOST_GLOBAL, QCOM_SMEM_HOST_GLOBAL, &global) ||
        qcom_smem_find(&gSmem, &global, kItemCrash, &at, &size) || !size)
        return;
    char text[80];
    size_t n = 0;
    for (; n < sizeof text - 1 && n < size; ++n) {
        const char c = (char)gSmemW.va[at + n];
        if (!c) break;
        text[n] = c >= 32 && c < 127 ? c : '.';
    }
    text[n] = 0;
    if (n) {setText("crash: ", text); native_modem_stats[15] = native_modem_stats[15] | (1 << 8);}
}

// ---- secure world calls (svc/cmd, four arguments x2..x5 for MP_ASSIGN, x0/x1 result) ----
struct ScmResult {int64_t x0; uint64_t x1;};
ScmResult scm4(uint32_t svc, uint32_t command, uint32_t arginfo, uint64_t a, uint64_t b, uint64_t c, uint64_t d) {
    ScmResult result = {-1, 0};
    for (unsigned busy = 0; busy < 20; ++busy) {
        uint64_t function = qcom_scm_fn(svc, command), session = 0;
        unsigned resumes = 0;
        for (;;) {
            register uint64_t x0 __asm__("x0") = function, x1 __asm__("x1") = arginfo, x2 __asm__("x2") = a, x3 __asm__("x3") = b,
                              x4 __asm__("x4") = c, x5 __asm__("x5") = d, x6 __asm__("x6") = session, x7 __asm__("x7") = 0;
            __asm__ volatile("smc #0" : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3), "+r"(x4), "+r"(x5), "+r"(x6), "+r"(x7)
                             :: "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
            result = {(int64_t)x0, x1};
            if ((int64_t)x0 != QCOM_SCM_INTERRUPTED || ++resumes > 100000) break;
            function = QCOM_SCM_INTERRUPTED;
            session = x6;
        }
        if (result.x0 != QCOM_SCM_V2_EBUSY) break;
        IOSleep(30);
    }
    native_modem_stats[10] = (int32_t)result.x0;
    native_modem_stats[11] = (int32_t)(uint32_t)result.x1;
    return result;
}
bool scmOk(const ScmResult &r) {return r.x0 == 0 && r.x1 == 0;}
int pasSupported(uint32_t pas) {
    const ScmResult r = scm4(QCOM_SCM_SVC_PIL, QCOM_SCM_PAS_IS_SUPPORTED, qcom_scm_args(1, 0, 0, 0), pas, 0, 0, 0);
    return r.x0 == 0 ? (r.x1 != 0 ? 1 : 0) : -1;
}

// Copies normal cached memory to a write-combined/device mapping with strictly aligned volatile stores (see AdspProbe.cpp).
void copyToDevice(volatile uint8_t *dst, const uint8_t *src, size_t len) {
    for (; len && ((uintptr_t)dst & 7); --len) *dst++ = *src++;
    for (; len >= 8; len -= 8, dst += 8, src += 8) {
        uint64_t word;
        memcpy(&word, src, sizeof word);
        *reinterpret_cast<volatile uint64_t *>(dst) = word;
    }
    for (; len; --len) *dst++ = *src++;
}

// ---- firmware images (dynamic QcomMdtImage: no multi-KiB static tables in __DATA) ----
struct Image {
    void *file;
    uint64_t size;
    QcomMdtImage mdt;
    Window meta;
    bool metaMapped;
};
Image *gDtbImage, *gModemImage;
int fileRead(void *context, uint64_t offset, void *to, size_t length) {return fuxi_modem_fw_read(context, offset, to, length);}
void release(Image *&image) {
    if (!image) return;
    if (image->file) fuxi_modem_fw_close(image->file);
    if (image->metaMapped) unmap(image->meta);
    IOFreeType(image, Image);
    image = nullptr;
}
int openImage(Image *&out, const char *name) {
    Image *image = IOMallocType(Image);
    if (!image) return ENOMEM;
    memset(image, 0, sizeof *image);
    int rc = fuxi_modem_fw_open(name, &image->file, &image->size);
    if (rc) {IOFreeType(image, Image); return rc;}
    rc = qcom_mdt_parse(&image->mdt, image->size, fileRead, image->file);
    if (rc) {release(image); return 1000 - rc;}
    out = image;
    return 0;
}
int openPair() {
    int rc = openImage(gDtbImage, "modem_dtb");
    if (rc) return rc;
    rc = openImage(gModemImage, "modem");
    if (rc) release(gDtbImage);
    return rc;
}
int openFirmware(bool retry) {
    static const uint32_t pauses[] = {1, 2, 4, 8, 16, 30, 30, 30};
    for (unsigned i = 0;; ++i) {
        const int rc = openPair();
        if (!rc) return 0;
        if (!retry || (rc != ENOENT && rc != ENXIO && rc != EIO) || i == sizeof pauses / sizeof pauses[0]) return rc;
        IOSleep(pauses[i] * 1000);
    }
}
unsigned checkFit(const char *name, const Image *image, uint64_t base, uint64_t size) {
    unsigned bad = 0, loads = 0;
    uint64_t largest = 0, total = 0;
    for (unsigned i = 0; i < image->mdt.count; ++i) {
        const QcomMdtSegment &s = image->mdt.segment[i];
        uint64_t at = 0;
        if (!s.load) continue;
        ++loads;
        total += s.file_size;
        if (s.file_size > largest) largest = s.file_size;
        if (qcom_mdt_place(&image->mdt, i, base, size, &at) || at > size || s.memory_size > size - at) ++bad;
    }
    const uint64_t span = qcom_mdt_span(&image->mdt);
    printf("[fuxi-modem] fw %s %llu KiB segs=%u loads=%u file=%llu KiB largest=%llu KiB %s span=%#llx/%#llx %s\n",
           name, (unsigned long long)(image->size >> 10), image->mdt.count, loads, (unsigned long long)(total >> 10),
           (unsigned long long)(largest >> 10), image->mdt.relocatable ? "relocatable" : "fixed", (unsigned long long)span,
           (unsigned long long)size, bad || span > size ? "DOES NOT FIT" : "fits");
    return bad + (span > size);
}
int authenticateHeader(Image *image, uint32_t pas, uint64_t base, uint64_t metaPa) {
    const uint64_t bytes = qcom_mdt_metadata_size(&image->mdt);
    if (!bytes || bytes > kMetaSlot) return -22;
    if (!mapWindow(image->meta, metaPa, kMetaSlot, kIOMapWriteCombineCache)) return -12;
    image->metaMapped = true;
    for (uint64_t at = 0; at < kMetaSlot; at += 8) *reinterpret_cast<volatile uint64_t *>(image->meta.va + at) = 0;
    uint8_t *bounce = static_cast<uint8_t *>(IOMallocData((vm_size_t)bytes));
    if (!bounce) return -12;
    int rc = qcom_mdt_metadata(&image->mdt, fileRead, image->file, bounce, bytes) ? -5 : 0;
    if (!rc) {
        copyToDevice(image->meta.va, bounce, (size_t)bytes);
        __asm__ volatile("dsb sy" ::: "memory");
    }
    IOFreeData(bounce, (vm_size_t)bytes);
    if (rc) return rc;
    printf("[fuxi-modem] pas %#x metadata %llu B at %#llx\n", pas, (unsigned long long)bytes, (unsigned long long)metaPa);
    if (!scmOk(scm4(QCOM_SCM_SVC_PIL, QCOM_SCM_PAS_INIT_IMAGE, qcom_scm_args(2, QCOM_SCM_VAL, QCOM_SCM_RW, 0), pas, metaPa, 0, 0)))
        return -1;
    if (image->mdt.relocatable &&
        !scmOk(scm4(QCOM_SCM_SVC_PIL, QCOM_SCM_PAS_MEM_SETUP, qcom_scm_args(3, 0, 0, 0), pas, base, qcom_mdt_span(&image->mdt), 0)))
        return -2;
    return 0;
}
int loadSegments(Image *image, uint64_t base, uint64_t size) {
    constexpr size_t kChunk = 256 * 1024;
    uint8_t *bounce = static_cast<uint8_t *>(IOMallocData(kChunk));
    int rc = bounce ? 0 : -12;
    unsigned loaded = 0;
    for (unsigned i = 0; !rc && i < image->mdt.count; ++i) {
        const QcomMdtSegment &s = image->mdt.segment[i];
        uint64_t at = 0;
        if (!s.load) continue;
        if (qcom_mdt_place(&image->mdt, i, base, size, &at) || at > size || s.memory_size > size - at) {rc = -7; break;}
        ++loaded;
        const uint64_t start = (base + at) & ~0xfffull;
        const uint64_t end = (base + at + s.memory_size + 0xfffull) & ~0xfffull;
        Window w = {};
        if (!mapWindow(w, start, end - start, kIOMapWriteCombineCache)) {rc = -12; break;}
        volatile uint8_t *to = w.va + (base + at - start);
        for (uint64_t done = 0; !rc && done < s.file_size;) {
            const size_t n = s.file_size - done < kChunk ? (size_t)(s.file_size - done) : kChunk;
            if (fuxi_modem_fw_read(image->file, s.file_offset + done, bounce, n)) {rc = -5; break;}
            copyToDevice(to + done, bounce, n);
            done += n;
        }
        if (!rc && s.memory_size > s.file_size) {
            volatile uint8_t *z = to + s.file_size;
            uint64_t left = s.memory_size - s.file_size;
            for (; left && ((uintptr_t)z & 7); --left) *z++ = 0;
            for (; left >= 8; left -= 8, z += 8) *reinterpret_cast<volatile uint64_t *>(z) = 0;
            for (; left; --left) *z++ = 0;
        }
        __asm__ volatile("dsb sy" ::: "memory");
        unmap(w);
    }
    uint64_t ns = 0;
    if (gBegan) absolutetime_to_nanoseconds(mach_absolute_time() - gBegan, &ns);
    printf("[fuxi-modem] load base=%#llx segs=%u rc=%d %llu ms\n", (unsigned long long)base, loaded, rc, (unsigned long long)(ns / 1000000));
    if (bounce) IOFreeData(bounce, kChunk);
    return rc;
}
void shutdownModem(bool dtb, bool modem) {
    if (modem) scm4(QCOM_SCM_SVC_PIL, QCOM_SCM_PAS_SHUTDOWN, qcom_scm_args(1, 0, 0, 0), kPasModem, 0, 0, 0);
    if (dtb) scm4(QCOM_SCM_SVC_PIL, QCOM_SCM_PAS_SHUTDOWN, qcom_scm_args(1, 0, 0, 0), kPasDtb, 0, 0, 0);
}

// ---- ownership transfer (MP_ASSIGN; parameter page built in normal memory and copied to slot 2) ----
int assignMemory(uint64_t pa, uint64_t size, const uint32_t *vmids, const uint32_t *perms, unsigned destinations) {
    uint8_t *page = static_cast<uint8_t *>(IOMallocData(FUXI_MODEM_ASSIGN_PAGE));
    if (!page) return -12;
    const uint32_t sources[1] = {FUXI_MODEM_VMID_HLOS};
    uint64_t args[4] = {};
    int rc = fuxi_modem_assign_page(page, kAssignPage, pa, size, sources, 1, vmids, perms, destinations, args) ? -22 : 0;
    Window w = {};
    if (!rc && !mapWindow(w, kAssignPage, FUXI_MODEM_ASSIGN_PAGE, kIOMapWriteCombineCache)) rc = -12;
    if (!rc) {
        copyToDevice(w.va, page, FUXI_MODEM_ASSIGN_PAGE);
        __asm__ volatile("dsb sy" ::: "memory");
        const ScmResult r = scm4(kSvcMp, kMpAssign, FUXI_MODEM_ASSIGN_ARGINFO, args[0], args[1], args[2], args[3]);
        rc = scmOk(r) ? 0 : -1;
    }
    if (w.map) unmap(w);
    IOFreeData(page, FUXI_MODEM_ASSIGN_PAGE);
    return rc;
}

// ---- RPMh mss.lvl vote on shared TCS 2 (never enables IRQ bit 2; polled completion like CpuFreqProbe) ----
bool tcs2Complete(const QcomRscLayout &l, unsigned cmdCount) {
    const uint32_t bit = 1u << kSharedTcs;
    const uint32_t base = l.tcs_stride * kSharedTcs;
    if (rd(gRsc, kRscTcs + l.irq_status) & bit) return true;
    if (!(rd(gRsc, kRscTcs + base + l.status) & 1u)) return false;
    const uint32_t cmdStatus = l.cmd_data + 4u;
    for (unsigned c = 0; c < cmdCount; ++c)
        if (!(rd(gRsc, kRscTcs + base + l.cmd_stride * c + cmdStatus) & (1u << 16))) return false;
    return cmdCount > 0;
}
int rpmhVoteMss(bool on) {
    uint32_t level = 0;
    if (on && qcom_rpmh_level_index(&gMss, 0xffffffffu, &level)) return -22;
    int rc = -EBUSY;
    for (unsigned attempt = 0; attempt < 50; ++attempt) {
        {
            AppsSmmuLock owner;
            if (!owner.ready()) return -16;
            const uint32_t base = gLayout.tcs_stride * kSharedTcs;
            const uint32_t bit = 1u << kSharedTcs;
            unsigned idle = 0;
            for (; idle < 1000; ++idle) {
                if (rd(gRsc, kRscTcs + base + gLayout.status) && !rd(gRsc, kRscTcs + base + gLayout.control) &&
                    !rd(gRsc, kRscTcs + base + gLayout.cmd_enable) && !rd(gRsc, kRscTcs + base + gLayout.wait_for_cmpl) &&
                    !(rd(gRsc, kRscTcs + gLayout.irq_status) & bit)) break;
                IODelay(10);
            }
            if (idle == 1000) {
                rc = -EBUSY;
            } else {
                QcomRpmhWrite writes[16];
                const unsigned n = qcom_rpmh_active_request(&gLayout, kSharedTcs, &gMss.address, &level, 1, writes, 16);
                if (!n) return -22;
                for (unsigned i = 0; i < n; ++i) wr(gRsc, kRscTcs + writes[i].offset, writes[i].value);
                bool done = false;
                for (unsigned t = 0; t < 1000 && !done; ++t) {
                    done = tcs2Complete(gLayout, 1);
                    if (!done) IODelay(10);
                }
                const unsigned m = qcom_rpmh_finish(&gLayout, kSharedTcs, writes, 16);
                for (unsigned i = 0; i < m; ++i) wr(gRsc, kRscTcs + writes[i].offset, writes[i].value);
                const bool clean = !rd(gRsc, kRscTcs + base + gLayout.control) && !rd(gRsc, kRscTcs + base + gLayout.cmd_enable) &&
                                   !rd(gRsc, kRscTcs + base + gLayout.wait_for_cmpl) && !(rd(gRsc, kRscTcs + gLayout.irq_status) & bit);
                rc = !done ? -60 : !clean ? -5 : 0;
            }
        }
        if (rc == -EBUSY && attempt < 49) {IOSleep(20); continue;}
        if (!rc) {
            gVoted = on;
            native_modem_stats[15] = (native_modem_stats[15] & ~(1 << 9)) | (on ? 1 << 9 : 0);
            native_modem_stats[13] = (native_modem_stats[13] & ~1) | (on ? 1 : 0);
        }
        printf("[fuxi-modem] rpmh mss.lvl %s idx=%u rc=%d\n", on ? "max" : "off", level, rc);
        return rc;
    }
    return rc;
}

// ---- survey (mode 1 and the first step of mode 2): reads only except PAS_IS_SUPPORTED queries ----
void lookupRails() {
    gRailsKnown = false;
    uint8_t *db = static_cast<uint8_t *>(IOMallocData(kCmdDbSize));
    if (!db) return;
    Window dbw = {};
    const bool mapped = mapWindow(dbw, kCmdDb, kCmdDbSize);
    if (mapped) {
        for (uint64_t i = 0; i < kCmdDbSize; i += 4) {const uint32_t w = rd(dbw, i); memcpy(db + i, &w, 4);}
        unmap(dbw);
    }
    QcomRpmhResource mss = {}, cx = {};
    const bool mssOk = mapped && !qcom_cmd_db_find(db, kCmdDbSize, "mss.lvl", &mss);
    const bool cxOk = mapped && !qcom_cmd_db_find(db, kCmdDbSize, "cx.lvl", &cx);
    if (mssOk) {gMss = mss; gRailsKnown = true;}
    printf("[fuxi-modem] cmd-db mss.lvl=%#x(%u) cx.lvl=%#x(%u) %s\n", mssOk ? mss.address : 0u, mssOk ? mss.level_count : 0u,
           cxOk ? cx.address : 0u, cxOk ? cx.level_count : 0u, mssOk ? "ok" : "mss missing");
    IOFreeData(db, kCmdDbSize);
}
void survey() {
    int32_t flags = 1;  // mapped
    int32_t bits = 0;
    gPartOk = !qcom_smem_partition(&gSmem, QCOM_SMEM_HOST_APPS, kRemotePid, &gPart);
    if (gPartOk) {
        bits |= 1 << 8;
        flags |= 1 << 1;
        const uint16_t ids[5] = {kItemIn, kItemOut, kItemGlinkDesc, kItemGlinkTx, kItemGlinkRx};
        for (unsigned i = 0; i < 5; ++i) if (item(ids[i], nullptr)) bits |= 1 << i;
    }
    QcomSmemPartition global;
    if (!qcom_smem_partition(&gSmem, QCOM_SMEM_HOST_GLOBAL, QCOM_SMEM_HOST_GLOBAL, &global)) {bits |= 1 << 9; flags |= 1 << 2;}
    native_modem_stats[3] = bits;
    gSlaveKnown = !slaveValue(kRemotePid, kItemIn, &gSlave);
    native_modem_stats[2] = gSlaveKnown ? (int32_t)gSlave : -1;
    uint32_t adspValue = 0;
    const bool adspKnown = !slaveValue(kAdspPid, kAdspItemIn, &adspValue);
    native_modem_stats[4] = adspKnown ? (int32_t)adspValue : -1;
    native_modem_stats[6] = (int32_t)rd(gRsc, 0);
    const uint32_t up = 0xffff;
    if (rd(gAoss, 0) == 0x4d41494cu) flags |= 1 << 3;
    if (rd(gAoss, 0x0c) == up) flags |= 1 << 4;
    if (rd(gAoss, 0x24) == up) flags |= 1 << 5;
    if (rd(gAoss, 0x14) == up) flags |= 1 << 6;
    if (rd(gAoss, 0x2c) == up) flags |= 1 << 7;
    native_modem_stats[15] = flags;
    readCrashReason();
    const int pm = pasSupported(kPasModem), pd = pasSupported(kPasDtb), pi = pasSupported(kPasIpa), pa = pasSupported(kPasAdsp);
    int mask = 0;
    if (pm > 0) mask |= 1;
    if (pd > 0) mask |= 2;
    if (pi > 0) mask |= 4;
    if (pa > 0) mask |= 8;
    if (pm < 0 || pd < 0 || pi < 0 || pa < 0) mask |= 1 << 8;
    native_modem_stats[12] = mask;
    lookupRails();
    printf("[fuxi-modem-survey] items=%#x slave=%s%#x adsp=%s%#x rsc=%#x pas=%#x aoss=%#x\n", bits,
           gSlaveKnown ? "" : "none/", gSlave, adspKnown ? "" : "none/", adspValue, rd(gRsc, 0), mask, rd(gAoss, 0));
}
void waitForAdsp() {
    unsigned adspMode = 0;
    if (!PE_parse_boot_argn("adsp", &adspMode, sizeof adspMode)) adspMode = 2;
    if (adspMode < 2) return;
    stage(StAdspWait);
    uint32_t value = 0;
    unsigned ms = 0;
    for (; ms < 180000; ms += 100) {
        if (!slaveValue(kAdspPid, kAdspItemIn, &value) && (value & (kReady | kFatal))) break;
        IOSleep(100);
    }
    printf("[fuxi-modem] adsp slave-kernel %#x after %u ms; starting 3 s later\n", value, ms);
    IOSleep(3000);
}

// ---- SMP2P polling and state changes ----
void kickSmp2p() {wr(gIpcc, QCOM_IPCC_SEND, qcom_ipcc_id(kIpccClientMpss, QCOM_IPCC_SIGNAL_SMP2P));}
void kickGlink(void *) {wr(gIpcc, QCOM_IPCC_SEND, qcom_ipcc_id(kIpccClientMpss, QCOM_IPCC_SIGNAL_GLINK_QMP));}
void kickAop() {wr(gIpcc, QCOM_IPCC_SEND, qcom_ipcc_id(QCOM_IPCC_CLIENT_AOP, QCOM_IPCC_SIGNAL_GLINK_QMP));}
void qmpKick(void *) {kickAop();}
void serviceSmp2p() {
    if (!gP2p.out) return;
    if (!gP2p.in) {
        if (volatile uint8_t *in = item(kItemIn, nullptr)) gP2p.in = reinterpret_cast<volatile uint32_t *>(in);
        else return;
    }
    if (qcom_smp2p_check_in(gP2p.in, 0, kRemotePid)) return;
    uint32_t value = 0, changed = 0;
    if (qcom_smp2p_service(&gP2p, "slave-kernel", &value, &changed)) kickSmp2p();
    if (!gSlaveKnown || value != gSlave) {
        printf("[fuxi-modem] slave-kernel %#x -> %#x\n", gSlaveKnown ? gSlave : 0u, value);
        gFastTicks = 250;
    }
    gSlave = value;
    gSlaveKnown = true;
    native_modem_stats[2] = (int32_t)value;
    if (changed & value & kFatal) {
        readCrashReason();
        printf("[fuxi-modem] fatal text=\"%.48s\"\n", native_modem_text);
    }
    if ((value & kHandover) && !gHandedOver) {
        gHandedOver = true;
        native_modem_stats[13] = native_modem_stats[13] | 2;
        native_modem_stats[15] = native_modem_stats[15] | (1 << 10);
        if (gVoted) {
            const int rc = rpmhVoteMss(false);
            printf("[fuxi-modem] handover: rpmh mss off rc=%d\n", rc);
        }
    }
}

// ---- QMP handshake and load_state ----
bool qmpWaitOpen(uint32_t ms) {
    for (unsigned waited = 0; waited < ms; ++waited) {
        const int state = qcom_qmp_step(&gQmp);
        if (state == QcomQmpOpen) return true;
        if (state < 0) return false;
        IOSleep(1);
    }
    return qcom_qmp_step(&gQmp) == QcomQmpOpen;
}

// ---- mode 3: EFS in RAM, shared RMTFS buffer, GLINK/QRTR, service locator and RMTFS ----
void loadEfs() {
    fuxi_modem_rmtfs_init(&gRmtfs);
    gRmtfsLoaded = true;
    for (unsigned f = 0; f < FUXI_MODEM_RMTFS_FILES; ++f) {
        FuxiModemRmtfsFile &file = gRmtfs.file[f];
        void *data = nullptr;
        uint64_t size = 0;
        const int rc = fuxi_modem_fw_load_partition(file.partition, kEfsMaxSize, &data, &size);
        if (rc) {
            printf("[fuxi-modem] rmtfs partition %s not loaded rc=%d\n", file.partition, rc);
            continue;
        }
        file.data = static_cast<uint8_t *>(data);
        file.size = size;
        printf("[fuxi-modem] rmtfs %s <- %s %llu KiB in RAM (writes not stored)\n", file.path, file.partition,
               (unsigned long long)(size >> 10));
    }
}
int shareRmtfsBuffer() {
    if (!mapWindow(gRmtfsW, kRmtfsBase, kRmtfsSize, kIOMapWriteCombineCache)) return -12;
    volatile uint64_t *words = reinterpret_cast<volatile uint64_t *>(gRmtfsW.va);
    for (uint64_t i = 0; i < kRmtfsSize / 8; ++i) words[i] = 0;
    __asm__ volatile("dsb sy" ::: "memory");
    const uint32_t vmids[2] = {FUXI_MODEM_VMID_HLOS, FUXI_MODEM_VMID_MSS_MSA};
    const uint32_t perms[2] = {FUXI_MODEM_PERM_RW, FUXI_MODEM_PERM_RW};
    const int rc = assignMemory(kRmtfsBase, kRmtfsSize, vmids, perms, 2);
    gRmtfs.window = gRmtfsW.va;
    gRmtfs.pa = kRmtfsBase;
    gRmtfs.size = (uint32_t)kRmtfsSize;
    gRmtfs.shared = rc == 0 ? 1 : 0;
    printf("[fuxi-modem] rmtfs buffer %#llx+%#x HLOS+MSS_MSA rc=%d\n", (unsigned long long)kRmtfsBase, (unsigned)kRmtfsSize, rc);
    return rc;
}

int queueSend(void *, const uint8_t *packet, uint32_t length) {
    if (!gQueue || !packet || !length || length > kLinkQueueBytes || gQueueCount == kLinkQueue) {
        ++gQueueDropped;
        return -1;
    }
    const uint32_t slot = (gQueueHead + gQueueCount) % kLinkQueue;
    memcpy(gQueue[slot].data, packet, length);
    gQueue[slot].length = length;
    ++gQueueCount;
    return 0;
}
void pumpSends() {
    while (gQueue && gQueueCount && gIpcrtr && gIpcrtr->up) {
        const int rc = qcom_glink_send(&gGlink, gIpcrtr, gQueue[gQueueHead].data, gQueue[gQueueHead].length);
        if (rc == QcomGlinkAgain) break;
        if (rc != QcomGlinkOk) ++gQueueDropped;
        gQueueHead = (gQueueHead + 1) % kLinkQueue;
        --gQueueCount;
    }
}
void hexAppend(uint32_t value) {
    char digits[8];
    unsigned n = 0;
    do {digits[n++] = "0123456789abcdef"[value & 15]; value >>= 4;} while (value && n < 8);
    while (n && gServerTextAt + 1 < sizeof gServerText) gServerText[gServerTextAt++] = digits[--n];
    gServerText[gServerTextAt] = 0;
}
void flushServers() {
    if (!gServerTextAt) return;
    if (gServerLines++ < 40) printf("[fuxi-modem] qrtr servers [%s]\n", gServerText);
    gServerTextAt = 0;
    gServerText[0] = 0;
}
void noteServer(const uint8_t *packet, uint32_t length) {
    if (length < FUXI_MODEM_QRTR_HEADER + 20u || fuxi_modem_le32(packet) != 1u) return;
    const uint32_t type = fuxi_modem_le32(packet + 4);
    if (type != FUXI_MODEM_QRTR_NEW_SERVER) return;
    const uint8_t *words = packet + FUXI_MODEM_QRTR_HEADER + 4u;
    const uint32_t service = fuxi_modem_le32(words), instance = fuxi_modem_le32(words + 4);
    if (!service && !instance) return;
    ++gServers;
    if (gServerTextAt + 30 >= sizeof gServerText) flushServers();
    if (gServerTextAt) gServerText[gServerTextAt++] = ' ';
    hexAppend(service);
    gServerText[gServerTextAt++] = ':';
    hexAppend(instance);
    gServerText[gServerTextAt++] = '@';
    hexAppend(fuxi_modem_le32(words + 12));
}

const char *const kAudio[] = {"avs/audio", nullptr};
const char *const kGps[] = {"gps/gps_service", nullptr};
const QcomPdDomain kDomains[] = {
    {"msm/adsp/audio_pd", 74, kAudio}, {"msm/adsp/root_pd", 74, nullptr}, {"msm/adsp/charger_pd", 74, nullptr},
    {"msm/adsp/sensor_pd", 74, nullptr}, {"msm/cdsp/root_pd", 76, nullptr}, {"msm/modem/root_pd", 180, kGps},
};
void locator(void *, QcomQrtr *q, uint32_t port, uint32_t node, uint32_t from, const uint8_t *data, uint32_t length) {
    uint8_t answer[480];
    ++gServloc;
    const uint32_t n = qcom_servloc_answer(kDomains, sizeof kDomains / sizeof kDomains[0], data, length, answer, sizeof answer);
    if (n && !qcom_qrtr_send_data(q, port, node, from, answer, n)) ++gServlocAnswers;
    if (gServloc <= 16) printf("[fuxi-modem] servloc #%u answered=%u bytes\n", gServloc, n);
}
void rmtfs(void *, QcomQrtr *q, uint32_t port, uint32_t node, uint32_t from, const uint8_t *data, uint32_t length) {
    uint8_t answer[64];
    const uint32_t before = gRmtfs.requests, refusedBefore = gRmtfs.refused;
    const uint32_t n = fuxi_modem_rmtfs_answer(&gRmtfs, data, length, answer, sizeof answer);
    __asm__ volatile("dsb sy" ::: "memory");  // sectors copied to the shared buffer are visible before the reply
    if (n) qcom_qrtr_send_data(q, port, node, from, answer, n);
    const bool errored = gRmtfs.refused != refusedBefore;
    if (gRmtfs.requests != before && (gRmtfs.requests <= 24 || (errored && gRmtfsErrorLogs < 24))) {
        if (errored) ++gRmtfsErrorLogs;
        const unsigned ok = n && answer[10] == 0 ? 1u : 0u;
        printf("[fuxi-modem] rmtfs msg=%u ok=%u err=%u open=%u read=%u write=%u alloc=%u refuse=%u sec=%llu/%llu\n",
               gRmtfs.last_message, ok, ok ? 0u : gRmtfs.last_error, gRmtfs.opens, gRmtfs.reads, gRmtfs.writes, gRmtfs.allocs,
               gRmtfs.refused, (unsigned long long)gRmtfs.sectors_read, (unsigned long long)gRmtfs.sectors_written);
    }
    if (gRmtfs.reads && native_modem_stats[0] > 0 && native_modem_stats[0] < StRmtfs) stage(StRmtfs);
}

int answerLookup(const uint8_t *packet, uint32_t length) {
    uint32_t node = 0, port = 0, service = 0, instance = 0;
    if (fuxi_modem_qrtr_lookup(packet, length, &node, &port, &service, &instance)) return 0;
    uint8_t reply[FUXI_MODEM_QRTR_CTRL_PACKET];
    ++gLookups;
    for (uint32_t i = 0; i < gQrtr.local_count; ++i) {
        if (!fuxi_modem_lookup_matches(service, instance, gQrtr.local[i].service, gQrtr.local[i].instance)) continue;
        const uint32_t words[4] = {gQrtr.local[i].service, gQrtr.local[i].instance, gQrtr.local_node, gQrtr.local[i].port};
        if (!queueSend(nullptr, reply, fuxi_modem_qrtr_ctrl(reply, FUXI_MODEM_QRTR_NEW_SERVER, gQrtr.local_node, node, port, words)))
            ++gLookupAnswers;
    }
    queueSend(nullptr, reply, fuxi_modem_qrtr_ctrl(reply, FUXI_MODEM_QRTR_NEW_SERVER, gQrtr.local_node, node, port, nullptr));
    if (gLookups <= 24) printf("[fuxi-modem] qrtr lookup %#x:%#x from %u:%#x answers=%u\n", service, instance, node, port,
                                gLookupAnswers);
    return 1;
}
void linkState(void *, QcomGlinkChannel *, int up) {
    printf("[fuxi-modem] glink IPCRTR %s\n", up ? "up" : "down");
    if (!up) return;
    ++gLinkUps;
    stage(StChannel);
    gQrtr.hello_sent = gQrtr.hello_received = 0;
    gQrtr.remote_count = 0;
    gQrtr.remote_node = QCOM_QRTR_NODE_BROADCAST;
    qcom_qrtr_start(&gQrtr);
}
void linkReceive(void *, QcomGlinkChannel *, const uint8_t *data, uint32_t length) {
    if (length >= FUXI_MODEM_QRTR_HEADER && fuxi_modem_le32(data) == 1u && fuxi_modem_le32(data + 4) == FUXI_MODEM_QRTR_DATA) {
        const uint32_t srcNode = fuxi_modem_le32(data + 8), srcPort = fuxi_modem_le32(data + 12);
        const uint32_t confirm = fuxi_modem_le32(data + 16), size = fuxi_modem_le32(data + 20);
        const uint32_t dstNode = fuxi_modem_le32(data + 24), dstPort = fuxi_modem_le32(data + 28);
        if (size > length - FUXI_MODEM_QRTR_HEADER) {++gQrtr.rx_bad; return;}
        ++gQrtr.rx_packets;
        ++gQrtr.rx_data;
        const uint8_t *payload = data + FUXI_MODEM_QRTR_HEADER;
        bool routed = false;
        for (uint32_t i = 0; i < gQrtr.local_count; ++i) {
            if (gQrtr.local[i].port == dstPort) {
                gQrtr.local[i].receive(gQrtr.local[i].context, &gQrtr, dstPort, srcNode, srcPort, payload, size);
                routed = true;
                break;
            }
        }
        if (!routed) ++gQrtr.rx_unrouted;
        if (confirm) {
            const uint32_t resumeNode = dstNode != QCOM_QRTR_NODE_BROADCAST ? dstNode : gQrtr.local_node;
            uint8_t resume[FUXI_MODEM_QRTR_CTRL_PACKET];
            if (!queueSend(nullptr, resume, fuxi_modem_qrtr_resume_tx(resume, resumeNode, dstPort, srcNode, srcPort))) {
                ++gQrtr.tx_packets;
                ++gQrtr.resumes_sent;
            } else {
                ++gQrtr.tx_refused;
            }
        }
        return;
    }
    if (answerLookup(data, length)) return;
    noteServer(data, length);
    const bool hadHello = gQrtr.hello_received != 0;
    qcom_qrtr_receive(&gQrtr, data, length);
    if (!hadHello && gQrtr.hello_received) {
        stage(StHello);
        printf("[fuxi-modem] qrtr hello from node %u services=%u\n", gQrtr.remote_node, gQrtr.remote_count);
    }
}

void freeLinkAllocations() {
    if (gIntents) {IOFreeData(gIntents, (vm_size_t)kIntentSize * kIntentCount); gIntents = nullptr;}
    if (gQueue) {IOFreeData(gQueue, sizeof(LinkQueueEntry) * kLinkQueue); gQueue = nullptr;}
}
int startGlink() {
    int rc = allocItem(kItemGlinkDesc, 32);
    if (!rc) rc = allocItem(kItemGlinkTx, kGlinkFifo);
    uint32_t size = 0, descSize = 0;
    volatile uint8_t *desc = item(kItemGlinkDesc, &descSize), *txf = item(kItemGlinkTx, &size);
    if (!gIntents) gIntents = static_cast<uint8_t *>(IOMallocData((vm_size_t)kIntentSize * kIntentCount));
    if (!gQueue) gQueue = static_cast<LinkQueueEntry *>(IOMallocData(sizeof(LinkQueueEntry) * kLinkQueue));
    if (rc || !desc || !txf || descSize < 16u || size < 64u || !gIntents || !gQueue) {
        freeLinkAllocations();
        return rc ? rc : -2;
    }
    volatile uint32_t *d = reinterpret_cast<volatile uint32_t *>(desc);
    const QcomGlinkFifo tx = {&d[1], &d[0], txf, size}, rx = {&d[3], &d[2], nullptr, 0};
    qcom_glink_init(&gGlink, tx, rx, kickGlink, nullptr);
    qcom_qrtr_init(&gQrtr, kQrtrLocalNode, queueSend, nullptr);
    if (qcom_qrtr_add_service(&gQrtr, QCOM_SERVLOC_SERVICE, QCOM_SERVLOC_INSTANCE, kLocatorPort, locator, nullptr) ||
        qcom_qrtr_add_service(&gQrtr, FUXI_MODEM_RMTFS_SERVICE, FUXI_MODEM_RMTFS_INSTANCE, kRmtfsPort, rmtfs, nullptr)) {
        freeLinkAllocations();
        return -28;
    }
    static const QcomGlinkClient glue = {linkState, linkReceive};
    gIpcrtr = qcom_glink_channel(&gGlink, "IPCRTR", kIntentSize, kIntentCount, gIntents, &glue, nullptr, 0);
    if (!gIpcrtr) {freeLinkAllocations(); return -28;}
    gGlinkStarted = true;
    gQueueHead = gQueueCount = 0;
    printf("[fuxi-modem] glink started fifo=%#x intents=%#x*%u\n", size, kIntentSize, kIntentCount);
    return 0;
}
void serviceGlink() {
    if (!gGlinkStarted || gGlink.broken) return;
    if (!gGlink.rx.data) {
        uint32_t size = 0;
        volatile uint8_t *rx = item(kItemGlinkRx, &size);
        if (rx) qcom_glink_set_rx(&gGlink, rx, size);
    }
    const bool agreedBefore = gGlink.version_agreed != 0;
    const uint32_t before = gGlink.rx_messages;
    const int rc = qcom_glink_poll(&gGlink);
    pumpSends();
    if (gGlink.broken) {
        printf("[fuxi-modem] glink broken rc=%d rx=%u\n", rc, gGlink.rx_messages);
        return;
    }
    if (gGlink.rx_messages != before) gFastTicks = 250;
    if (!agreedBefore && gGlink.version_agreed) {
        printf("[fuxi-modem] glink version agreed\n");
        stage(StGlink);
    }
}

// ---- bring-up (mode 2) ----
bool start() {
    int rc;
    if (!gPartOk) {fail(StSmp2p, -2); return false;}
    if ((rc = openFirmware(true))) {fail(StFirmware, rc); return false;}
    native_modem_stats[7] = (int32_t)(gDtbImage->size >> 10);
    native_modem_stats[8] = (int32_t)(gModemImage->size >> 10);
    const unsigned misfit = checkFit("modem_dtb", gDtbImage, kDtbBase, kDtbSize) + checkFit("modem", gModemImage, kMpssBase, kMpssSize);
    stage(StFirmware);
    if (misfit) {fail(StFirmware, -27); release(gDtbImage); release(gModemImage); return false;}
    if (gSlaveKnown && gSlave) {fail(StFirmware, -114); release(gDtbImage); release(gModemImage); return false;}
    if (gMode >= 3) {
        loadEfs();
        const int rmtfsRc = shareRmtfsBuffer();
        if (rmtfsRc) printf("[fuxi-modem] rmtfs buffer share failed rc=%d (RMTFS requests will be refused)\n", rmtfsRc);
    }

    if ((rc = allocItem(kItemOut, QCOM_SMP2P_ITEM_BYTES))) {fail(StSmp2p, rc); release(gDtbImage); release(gModemImage); return false;}
    volatile uint8_t *out = item(kItemOut, nullptr);
    if (!out) {fail(StSmp2p, -2); release(gDtbImage); release(gModemImage); return false;}
    qcom_smp2p_init_out(&gP2p, reinterpret_cast<volatile uint32_t *>(out), 0, kRemotePid);
    if (qcom_smp2p_add_entry(&gP2p, "master-kernel") < 0) {fail(StSmp2p, -28); release(gDtbImage); release(gModemImage); return false;}
    kickSmp2p();
    stage(StSmp2p);

    qcom_qmp_init(&gQmp, reinterpret_cast<volatile uint32_t *>(gAoss.va), 0x400, qmpKick, nullptr);
    for (unsigned phase = 0; phase < 4 && gQmp.state != QcomQmpOpen; ++phase)
        if (!qmpWaitOpen(1000)) break;
    native_modem_stats[5] = gQmp.state;
    if (gQmp.state != QcomQmpOpen) {
        fail(StLoadState, gQmp.state); release(gDtbImage); release(gModemImage); return false;
    }
    int sent = QcomQmpBusy;
    for (unsigned tries = 0; gQmp.state == QcomQmpOpen && tries < 100; ++tries) {
        sent = qcom_qmp_send(&gQmp, "{class: image, res: load_state, name: modem, val: on}");
        if (sent != QcomQmpBusy) break;
        IOSleep(10);
    }
    if (sent != QcomQmpSending || !qmpWaitOpen(1000)) {
        const int qmpState = gQmp.state;
        if (gQmp.state == QcomQmpSending) qcom_qmp_abandon(&gQmp);
        native_modem_stats[5] = gQmp.state;
        fail(StLoadState, qmpState < 0 ? qmpState : -60); release(gDtbImage); release(gModemImage); return false;
    }
    native_modem_stats[5] = gQmp.state;
    stage(StLoadState);
    printf("[fuxi-modem] aoss load_state modem on\n");

    if (!gRailsKnown) {fail(StRails, -2); release(gDtbImage); release(gModemImage); return false;}
    if ((rc = rpmhVoteMss(true))) {fail(StRails, rc); release(gDtbImage); release(gModemImage); return false;}
    stage(StRails);

    const uint32_t dsmVmids[1] = {FUXI_MODEM_VMID_MSS_MSA};
    const uint32_t dsmPerms[1] = {FUXI_MODEM_PERM_RW};
    rc = assignMemory(kDsmBase, kDsmSize, dsmVmids, dsmPerms, 1);
    native_modem_stats[14] = rc;
    printf("[fuxi-modem] dsm %#llx+%#llx -> MSS_MSA rc=%d\n", (unsigned long long)kDsmBase, (unsigned long long)kDsmSize, rc);
    if (rc) {fail(StDsm, rc); rpmhVoteMss(false); release(gDtbImage); release(gModemImage); return false;}
    stage(StDsm);

    gBegan = mach_absolute_time();
    if ((rc = authenticateHeader(gDtbImage, kPasDtb, kDtbBase, kMetaBase)) ||
        (rc = loadSegments(gDtbImage, kDtbBase, kDtbSize)) ||
        (rc = scmOk(scm4(QCOM_SCM_SVC_PIL, QCOM_SCM_PAS_AUTH_AND_RESET, qcom_scm_args(1, 0, 0, 0), kPasDtb, 0, 0, 0)) ? 0 : -3)) {
        fail(StDtb, rc); rpmhVoteMss(false); release(gDtbImage); release(gModemImage); return false;
    }
    stage(StDtb);
    if ((rc = authenticateHeader(gModemImage, kPasModem, kMpssBase, kMetaBase + kMetaSlot)) ||
        (rc = loadSegments(gModemImage, kMpssBase, kMpssSize))) {
        fail(StLoaded, rc); shutdownModem(true, false); rpmhVoteMss(false); release(gDtbImage); release(gModemImage); return false;
    }
    stage(StLoaded);
    const ScmResult auth = scm4(QCOM_SCM_SVC_PIL, QCOM_SCM_PAS_AUTH_AND_RESET, qcom_scm_args(1, 0, 0, 0), kPasModem, 0, 0, 0);
    printf("[fuxi-modem] auth_and_reset pas=%#x x0=%lld x1=%#llx\n", kPasModem, (long long)auth.x0, (unsigned long long)auth.x1);
    if (!scmOk(auth)) {
        fail(StStarted, -3); shutdownModem(true, false); rpmhVoteMss(false); release(gDtbImage); release(gModemImage); return false;
    }
    stage(StStarted);
    release(gDtbImage);
    release(gModemImage);
    if (gMode >= 3) {
        const int glinkRc = startGlink();
        if (glinkRc) fail(StGlink, glinkRc);
    }

    bool ready = false;
    for (unsigned elapsed = 0; elapsed < 15000; elapsed += 5) {
        serviceSmp2p();
        if (gMode >= 3) serviceGlink();
        if (gSlave & (kReady | kFatal)) {ready = (gSlave & kReady) && !(gSlave & kFatal); break;}
        IOSleep(5);
    }
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time() - gBegan, &ns);
    native_modem_stats[9] = (int32_t)(ns / 1000000u);
    if (!ready) {
        const bool fatal = (gSlave & kFatal) != 0;
        readCrashReason();
        fail(StReady, fatal ? -5 : -60);
        printf("[fuxi-modem] wait ready failed slave=%#x ms=%d text=\"%.48s\"\n", gSlave, native_modem_stats[9], native_modem_text);
        return false;
    }
    native_modem_stats[15] = native_modem_stats[15] | (1 << 11);
    stage(StReady);
    printf("[fuxi-modem] ready in %d ms (slave=%#x)\n", native_modem_stats[9], gSlave);
    return true;
}

void reportLink() {
    if (!gGlinkStarted && !gRmtfsLoaded) return;
    flushServers();
    unsigned files = 0;
    for (unsigned i = 0; i < FUXI_MODEM_RMTFS_FILES; ++i) if (gRmtfs.file[i].data) ++files;
    printf("[fuxi-modem] link glink=%d ver=%u ch=%d up=%u rx=%u tx=%u unk=%u queue=%u/%u drop=%u\n", gGlinkStarted ? 1 : 0,
           (unsigned)gGlink.version_agreed, gIpcrtr && gIpcrtr->up ? 1 : 0, gLinkUps, gGlink.rx_messages, gGlink.tx_messages,
           gGlink.unknown_opens, gQueueCount, kLinkQueue, gQueueDropped);
    printf("[fuxi-modem] qrtr node=%d rx=%u data=%u bad=%u tx=%u ref=%u res=%u unr=%u local=%u remote=%u srv=%u lookups=%u/%u servloc=%u/%u\n",
           gQrtr.hello_received ? (int)gQrtr.remote_node : -1, gQrtr.rx_packets, gQrtr.rx_data, gQrtr.rx_bad, gQrtr.tx_packets,
           gQrtr.tx_refused, gQrtr.resumes_sent, gQrtr.rx_unrouted, gQrtr.local_count, gQrtr.remote_count, gServers, gLookups,
           gLookupAnswers, gServloc, gServlocAnswers);
    printf("[fuxi-modem] rmtfs files=%u shared=%u req=%u open=%u read=%u write=%u alloc=%u refuse=%u sec=%llu/%llu\n", files,
           (unsigned)gRmtfs.shared, gRmtfs.requests, gRmtfs.opens, gRmtfs.reads, gRmtfs.writes, gRmtfs.allocs, gRmtfs.refused,
           (unsigned long long)gRmtfs.sectors_read, (unsigned long long)gRmtfs.sectors_written);
}
void report() {
    printf("[fuxi-modem] st %d err %d slave %#x adsp %#x items %#x qmp %d drv %#x ready %dms pas %#x flags %#x\n",
           native_modem_stats[0], native_modem_stats[1], native_modem_stats[2], native_modem_stats[4], native_modem_stats[3],
           native_modem_stats[5], native_modem_stats[6], native_modem_stats[9], native_modem_stats[12], native_modem_stats[15]);
    printf("[fuxi-modem] scm %d/%#x dtb %dK modem %dK voted %d ho %d rc %d text=\"%.48s\"\n",
           native_modem_stats[10], (uint32_t)native_modem_stats[11], native_modem_stats[7], native_modem_stats[8],
           native_modem_stats[13] & 1, (native_modem_stats[13] >> 1) & 1, native_modem_stats[14], native_modem_text);
    reportLink();
}

void modemThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "fuxi-modem");
    const unsigned mode = gMode;
    // Let early UFS/Wi-Fi/touch bring-up settle; mode 1 waits longer because it does a one-shot firmware read.
    IOSleep(mode >= 2 ? 1000 : 10000);
    if (!mapWindow(gSmemW, kSmem, kSmemSize) || !mapWindow(gMutex, kMutex, 0x1000) || !mapWindow(gIpcc, kIpcc, 0x1000) ||
        !mapWindow(gAoss, kAoss, 0x1000) || !mapWindow(gRsc, kRscDrv, 0x10000)) {
        fail(StMapped, -12);
        return;
    }
    gSmem = {gSmemW.va, (uint32_t)kSmemSize};
    gLayout = qcom_rsc_layout(rd(gRsc, 0));
    native_modem_stats[15] = native_modem_stats[15] | 1;
    stage(StMapped);
    survey();
    stage(StSurveyed);
    report();
    if (mode < 2) {
        const int rc = openFirmware(false);
        if (!rc) {
            native_modem_stats[7] = (int32_t)(gDtbImage->size >> 10);
            native_modem_stats[8] = (int32_t)(gModemImage->size >> 10);
            checkFit("modem_dtb", gDtbImage, kDtbBase, kDtbSize);
            checkFit("modem", gModemImage, kMpssBase, kMpssSize);
            release(gDtbImage);
            release(gModemImage);
        } else {
            printf("[fuxi-modem] firmware not readable yet rc=%d\n", rc);
        }
        report();
        return;
    }
    waitForAdsp();
    start();
    report();
    if (!gP2p.out) return;
    unsigned slowTicks = 0;
    for (;;) {
        const uint32_t before = gSlave;
        const bool knownBefore = gSlaveKnown;
        serviceSmp2p();
        if (gMode >= 3) serviceGlink();
        if (knownBefore != gSlaveKnown || gSlave != before) gFastTicks = 250;
        const unsigned sleepMs = gFastTicks ? 2u : (gGlinkStarted ? 50u : 200u);
        IOSleep(sleepMs);
        if (gFastTicks) {--gFastTicks; slowTicks = 0;}
        else {
            slowTicks += sleepMs;
            if (slowTicks >= 30000u) {slowTicks = 0; report();}
        }
    }
}
}  // namespace

extern "C" void fuxi_modem_probe(void) {
    unsigned mode = 0;
    if (!PE_parse_boot_argn("fuximodem", &mode, sizeof mode)) mode = 0;
    if (!mode || native_modem_stats[0]) return;
    if (mode > 3) mode = 3;  // mode 3 adds GLINK/QRTR/RMTFS; QMI/IPA/AppleBaseband are later stages
    gMode = mode;
    thread_t thread = nullptr;
    if (kernel_thread_start(modemThread, nullptr, &thread) != KERN_SUCCESS) {fail(StMapped, -7); return;}
    thread_deallocate(thread);
}
