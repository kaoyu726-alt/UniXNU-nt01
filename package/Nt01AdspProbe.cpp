// SPDX-License-Identifier: BSD-2-Clause-Patent
// SM8650-AB Audio/PMIC DSP (ADSP / LPASS) bring-up & GLINK transport for NT01.
// Exact NT01 DTB / MemoryMapLib facts:
//   SMEM 0x81d00000 (2 MiB), TCSR mutex 3 @ 0x01f43000
//   IPCC 0x00406000 (SPI 229 -> INTID 261)  [SM8650 delta vs SM8550 0x00408000]
//   AOSS QMP message RAM 0x0c300000 (0x400 B)
//   ADSP DTB carveout 0x9de80000 (0x80000 B), PAS id 36
//   ADSP SLPI carveout 0x9df00000 (0x4080000 B), PAS id 1
//   Proxy ARC rails: lcx.lvl, lmx.lvl via shared RPMh TCS 2 (nt01_rpmh_tcs2_lock)
//   SCM calls serialized via nt01_scm_lock(); handles SM8650 QCOM_SCM_WAITQ_WAKE (3).
// Boot arg `adsp`: 0 disabled, 1 read-only survey, 2 boot ADSP from modem_a + GLINK.
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <sys/errno.h>
#include <sys/sysctl.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include <string.h>
#include "Nt01Adsp.h"
#include "Nt01Hardware.h"
#include "Nt01Rpmh.h"
#include "QcomGlink.h"
#include "QcomMdt.h"
#include "QcomQmp.h"
#include "QcomScm.h"
#include "QcomSmem.h"
#include "QcomSmp2p.h"

extern "C" {
IOReturn armcpu_spi_attach(uint32_t intid, bool edge, void (*handler)(void *), void *context,
                           uint32_t *out_flags, uint64_t *out_token);
IOLock *nt01_rpmh_tcs2_lock(void);
uint32_t nt01_rpmh_irq_update(uintptr_t address, uint32_t mask, uint32_t value);
void nt01_scm_lock(void);
void nt01_scm_unlock(void);
int nt01_fw_open(const char *path, void **handle, uint64_t *size);
int nt01_fw_read(void *handle, uint64_t offset, void *to, size_t length);
void nt01_fw_close(void *handle);

volatile int32_t nt01_adsp_stats[16];
char nt01_adsp_text[96];
}

struct Nt01AdspChannel {
    char name[QCOM_GLINK_NAME];
    uint32_t intent_size;
    uint32_t intent_count;
    int initiator;
    Nt01AdspClient client;
    void *context;
    uint8_t *storage;
    QcomGlinkChannel *glink;
    uint64_t epoch;
    struct Message {
        uint64_t epoch, deadline;
        uint32_t length;
        uint8_t data[NT01_ADSP_MAX_MESSAGE];
    } *queue;
    uint32_t head;
    uint32_t count;
};

namespace {

enum Stage {
    StMapped = 1, StSurveyed = 2, StFirmware = 3, StSmp2p = 4, StDoorbells = 5,
    StLoadState = 6, StRails = 7, StDtb = 8, StLoaded = 9, StStarted = 10,
    StReady = 11, StGlink = 12, StChannel = 13,
};

constexpr uint32_t kRemotePid = 2u;
constexpr uint32_t kItemCrash = 423u;
constexpr uint32_t kItemOut = 429u;
constexpr uint32_t kItemIn = 443u;
constexpr uint32_t kItemGlinkDesc = 478u;
constexpr uint32_t kItemGlinkTx = 479u;
constexpr uint32_t kItemGlinkRx = 480u;
constexpr uint32_t kGlinkFifo = 0x4000u;

constexpr uint32_t kFatal = 1u << 0;
constexpr uint32_t kReady = 1u << 1;
constexpr uint32_t kHandover = 1u << 2;
constexpr uint32_t kEvSmp2p = 1u << 0;
constexpr uint32_t kEvGlink = 1u << 1;
constexpr uint32_t kEvAop = 1u << 2;
constexpr uint32_t kEvSend = 1u << 4;
constexpr unsigned kClients = 5u;
constexpr unsigned kQueue = 32u;

struct Window {
    IOMemoryMap *map;
    volatile uint8_t *va;
};

bool mapWindow(Window &w, uint64_t base, uint64_t size, IOOptionBits cache = kIOMapInhibitCache) {
    const uint64_t granule = PAGE_SIZE;
    const uint64_t offset = base & (granule - 1u);
    const uint64_t span = (size + offset + granule - 1u) & ~(granule - 1u);
    IODeviceMemory *memory = IODeviceMemory::withRange(base - offset, span);
    w.map = memory ? memory->map(kIOMapAnywhere | cache) : nullptr;
    if (memory) memory->release();
    w.va = w.map ? reinterpret_cast<volatile uint8_t *>(w.map->getVirtualAddress() + offset) : nullptr;
    return w.va != nullptr;
}

void unmapWindow(Window &w) {
    if (w.map) w.map->release();
    w = {};
}

uint32_t rd32(const Window &w, uint64_t at) {
    return *reinterpret_cast<volatile uint32_t *>(w.va + at);
}

void wr32(const Window &w, uint64_t at, uint32_t value) {
    *reinterpret_cast<volatile uint32_t *>(w.va + at) = value;
    __asm__ volatile("dsb sy" ::: "memory");
}

void fail(int step, int error) {
    __atomic_store_n(&nt01_adsp_stats[1], error, __ATOMIC_RELEASE);
    __atomic_store_n(&nt01_adsp_stats[0], -step, __ATOMIC_RELEASE);
}

void setStage(int value) {
    __atomic_store_n(&nt01_adsp_stats[0], value, __ATOMIC_RELEASE);
}

void note(const char *prefix, const char *text) {
    size_t at = 0u;
    for (; prefix[at] && at < sizeof(nt01_adsp_text) - 1u; ++at) nt01_adsp_text[at] = prefix[at];
    for (size_t i = 0u; text[i] && at < sizeof(nt01_adsp_text) - 1u; ++i) nt01_adsp_text[at++] = text[i];
    nt01_adsp_text[at] = 0;
}

Window gSmemW, gMutex, gIpcc, gAoss, gRsc;
QcomSmem gSmem;
QcomSmemPartition gPart;
QcomSmp2p gP2p;
QcomQmp gQmp;
QcomGlink gGlink;
bool gGlinkStarted;
QcomRscLayout gLayout;
QcomRpmhResource gLcx, gLmx;
uint32_t gPending;
uint32_t gSlave;
bool gHandedOver;
volatile uint32_t gPrepared;
volatile uint32_t gStarted;

Nt01AdspChannel gClients[kClients];
uint32_t gClientCount;
IOLock *gClientLock;

struct sysctl_oid gAdspDiagOid;
int gAdspDiagRegistered;

int adspDiagSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    char buf[320];
    snprintf(buf, sizeof(buf),
             "ST=%d E=%d IRQ=%d SLV=%X ITEMS=%X QMP=%X RSC=%X KB=%d MS=%d RX=%d TX=%d UP=%X UNK=%d SCM=%X/%X V=%X TXT=%s",
             static_cast<int>(__atomic_load_n(&nt01_adsp_stats[0], __ATOMIC_RELAXED)),
             static_cast<int>(__atomic_load_n(&nt01_adsp_stats[1], __ATOMIC_RELAXED)),
             static_cast<int>(__atomic_load_n(&nt01_adsp_stats[2], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_adsp_stats[3], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_adsp_stats[4], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_adsp_stats[5], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_adsp_stats[6], __ATOMIC_RELAXED)),
             static_cast<int>(__atomic_load_n(&nt01_adsp_stats[7], __ATOMIC_RELAXED)),
             static_cast<int>(__atomic_load_n(&nt01_adsp_stats[8], __ATOMIC_RELAXED)),
             static_cast<int>(__atomic_load_n(&nt01_adsp_stats[9], __ATOMIC_RELAXED)),
             static_cast<int>(__atomic_load_n(&nt01_adsp_stats[10], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_adsp_stats[11], __ATOMIC_RELAXED)),
             static_cast<int>(__atomic_load_n(&nt01_adsp_stats[12], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_adsp_stats[13], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_adsp_stats[14], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_adsp_stats[15], __ATOMIC_RELAXED)),
             nt01_adsp_text);
    return SYSCTL_OUT(req, buf, strlen(buf) + 1u);
}

void registerAdspDiagSysctl() {
    if (gAdspDiagRegistered) return;
    gAdspDiagRegistered = 1;
    gAdspDiagOid.oid_parent = &sysctl__kern_children;
    gAdspDiagOid.oid_number = OID_AUTO;
    gAdspDiagOid.oid_kind = int(CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_OID2);
    gAdspDiagOid.oid_name = "nt01_adsp_diag";
    gAdspDiagOid.oid_handler = adspDiagSysctl;
    gAdspDiagOid.oid_fmt = "A";
    gAdspDiagOid.oid_descr = "NT01 SM8650 ADSP/GLINK bring-up telemetry";
    gAdspDiagOid.oid_version = SYSCTL_OID_VERSION;
    sysctl_register_oid(&gAdspDiagOid);
}

void wake(uint32_t bits) {
    __atomic_fetch_or(&gPending, bits, __ATOMIC_RELEASE);
    thread_wakeup(reinterpret_cast<event_t>(&gPending));
}

void ipccIrq(void *) {
    uint32_t bits = 0u;
    for (unsigned n = 0u; n < 32u; ++n) {
        const uint32_t id = rd32(gIpcc, QCOM_IPCC_RECV_ID);
        if (id == QCOM_IPCC_NONE) break;
        wr32(gIpcc, QCOM_IPCC_RECV_CLEAR, id);
        if (id == qcom_ipcc_id(QCOM_IPCC_CLIENT_LPASS, QCOM_IPCC_SIGNAL_SMP2P)) bits |= kEvSmp2p;
        else if (id == qcom_ipcc_id(QCOM_IPCC_CLIENT_LPASS, QCOM_IPCC_SIGNAL_GLINK_QMP)) bits |= kEvGlink;
        else if (id == qcom_ipcc_id(QCOM_IPCC_CLIENT_AOP, QCOM_IPCC_SIGNAL_GLINK_QMP)) bits |= kEvAop;
    }
    nt01_adsp_stats[2] = nt01_adsp_stats[2] + 1;
    if (bits) wake(bits);
}

uint32_t waitEvents(uint32_t ms) {
    uint32_t bits = __atomic_exchange_n(&gPending, 0u, __ATOMIC_ACQ_REL);
    if (bits) return bits;
    assert_wait_timeout(reinterpret_cast<event_t>(&gPending), THREAD_UNINT, ms, kMillisecondScale);
    bits = __atomic_exchange_n(&gPending, 0u, __ATOMIC_ACQ_REL);
    if (bits) {
        clear_wait(current_thread(), THREAD_AWAKENED);
        return bits;
    }
    thread_block(THREAD_CONTINUE_NULL);
    return __atomic_exchange_n(&gPending, 0u, __ATOMIC_ACQ_REL);
}

void ringDoorbell(uint32_t client, uint32_t signal) {
    wr32(gIpcc, QCOM_IPCC_SEND, qcom_ipcc_id(client, signal));
}
void kickAop(void *) { ringDoorbell(QCOM_IPCC_CLIENT_AOP, QCOM_IPCC_SIGNAL_GLINK_QMP); }
void kickGlink(void *) { ringDoorbell(QCOM_IPCC_CLIENT_LPASS, QCOM_IPCC_SIGNAL_GLINK_QMP); }
void kickSmp2p() { ringDoorbell(QCOM_IPCC_CLIENT_LPASS, QCOM_IPCC_SIGNAL_SMP2P); }

bool lockSmem() {
    for (unsigned i = 0u; i < 1000u; ++i) {
        wr32(gMutex, 0u, 1u);
        if (rd32(gMutex, 0u) == 1u) return true;
        IODelay(10);
    }
    return false;
}
void unlockSmem() { wr32(gMutex, 0u, 0u); }

int allocItem(uint16_t itemId, uint32_t size) {
    if (!lockSmem()) return -16;
    const int rc = qcom_smem_alloc(&gSmem, &gPart, itemId, size);
    unlockSmem();
    return (rc == QcomSmemExists) ? 0 : rc;
}

volatile uint8_t *findItem(uint16_t id, uint32_t *size) {
    uint32_t at = 0u, bytes = 0u;
    if (qcom_smem_find(&gSmem, &gPart, id, &at, &bytes)) return nullptr;
    if (size) *size = bytes;
    return gSmemW.va + at;
}

void readCrashReason() {
    QcomSmemPartition global = {};
    uint32_t at = 0u, size = 0u;
    if (qcom_smem_partition(&gSmem, QCOM_SMEM_HOST_GLOBAL, QCOM_SMEM_HOST_GLOBAL, &global) ||
        qcom_smem_find(&gSmem, &global, kItemCrash, &at, &size) || !size) {
        return;
    }
    char text[80];
    size_t n = 0u;
    for (; n < sizeof(text) - 1u && n < size; ++n) {
        const char c = static_cast<char>(gSmemW.va[at + n]);
        if (!c) break;
        text[n] = (c >= 32 && c < 127) ? c : '.';
    }
    text[n] = 0;
    if (n) note("crash: ", text);
}

void survey() {
    int32_t bits = 0;
    if (!qcom_smem_partition(&gSmem, QCOM_SMEM_HOST_APPS, kRemotePid, &gPart)) {
        bits |= 1 << 8;
        const uint16_t ids[5] = {kItemIn, kItemOut, kItemGlinkDesc, kItemGlinkTx, kItemGlinkRx};
        for (unsigned i = 0u; i < 5u; ++i) {
            if (findItem(ids[i], nullptr)) bits |= 1 << i;
        }
    }
    QcomSmemPartition global = {};
    if (!qcom_smem_partition(&gSmem, QCOM_SMEM_HOST_GLOBAL, QCOM_SMEM_HOST_GLOBAL, &global)) {
        bits |= 1 << 9;
    }
    nt01_adsp_stats[4] = bits;
    nt01_adsp_stats[3] = -1;
    if (volatile uint8_t *in = findItem(kItemIn, nullptr)) {
        QcomSmp2p view = {};
        view.in = reinterpret_cast<volatile uint32_t *>(in);
        view.local_pid = 0u;
        view.remote_pid = kRemotePid;
        const int idx = qcom_smp2p_check_in(view.in, 0u, kRemotePid) ? -1 : qcom_smp2p_find_in(&view, "slave-kernel");
        if (idx >= 0) nt01_adsp_stats[3] = static_cast<int32_t>(qcom_smp2p_in_value(&view, idx));
    }
    const uint32_t up = 0xffffu;
    nt01_adsp_stats[5] =
        ((rd32(gAoss, 0u) == 0x4d41494cu) ? 1 : 0) << 12 |
        ((rd32(gAoss, 0xcu) == up) ? 1 : 0) << 8 |
        ((rd32(gAoss, 0x24u) == up) ? 1 : 0) << 9 |
        ((rd32(gAoss, 0x14u) == up) ? 1 : 0) << 10 |
        ((rd32(gAoss, 0x2cu) == up) ? 1 : 0) << 11;
    nt01_adsp_stats[6] = static_cast<int32_t>(rd32(gRsc, 0u));
    readCrashReason();
}

bool readCmdDb(uint8_t *copy) {
    Window db = {};
    if (!mapWindow(db, NT01_CMD_DB_BASE, NT01_CMD_DB_SIZE)) return false;
    for (uint64_t i = 0ull; i < NT01_CMD_DB_SIZE; i += 4ull) {
        const uint32_t w = rd32(db, i);
        memcpy(copy + i, &w, 4u);
    }
    unmapWindow(db);
    return true;
}

int voteRails(uint32_t lcx, uint32_t lmx) {
    IOLock *lock = nt01_rpmh_tcs2_lock();
    if (!lock) return -12;
    IOLockLock(lock);
    const uint32_t bit = 1u << NT01_RPMH_SHARED_TCS;
    const uint32_t own = NT01_RPMH_RSC_TCS_OFFSET + NT01_RPMH_SHARED_TCS * gLayout.tcs_stride;
    const uintptr_t irqReg = reinterpret_cast<uintptr_t>(gRsc.va) + NT01_RPMH_RSC_TCS_OFFSET;
    const uint32_t addresses[2] = {gLcx.address, gLmx.address};
    const uint32_t values[2] = {lcx, lmx};
    QcomRpmhWrite writes[16];
    const unsigned n = qcom_rpmh_active_request(&gLayout, NT01_RPMH_SHARED_TCS, addresses, values, 2u, writes, 16u);
    const uint32_t waitMask = rd32(gRsc, own + gLayout.wait_for_cmpl);
    if (!n || waitMask == UINT32_MAX ||
        (rd32(gRsc, NT01_RPMH_RSC_TCS_OFFSET + gLayout.irq_status) & bit) ||
        rd32(gRsc, own + gLayout.status) != 1u) {
        IOLockUnlock(lock);
        return -16;
    }
    if (nt01_rpmh_irq_update(irqReg, bit, bit) == UINT32_MAX) {
        IOLockUnlock(lock);
        return -5;
    }
    for (unsigned i = 0u; i < n; ++i) {
        wr32(gRsc, NT01_RPMH_RSC_TCS_OFFSET + writes[i].offset, writes[i].value);
    }
    bool done = false;
    for (unsigned i = 0u; i < 3000u; ++i) {
        if ((rd32(gRsc, NT01_RPMH_RSC_TCS_OFFSET + gLayout.irq_status) & bit) &&
            rd32(gRsc, own + gLayout.status) == 1u) {
            done = true;
            break;
        }
        IODelay(i < 25u ? 2u : 10u);
    }
    wr32(gRsc, own + gLayout.control, 1u << 16u);
    const unsigned m = qcom_rpmh_finish(&gLayout, NT01_RPMH_SHARED_TCS, writes, 16u);
    for (unsigned i = 0u; i < m; ++i) {
        wr32(gRsc, NT01_RPMH_RSC_TCS_OFFSET + writes[i].offset, writes[i].value);
    }
    wr32(gRsc, own + gLayout.wait_for_cmpl, 0u);
    (void)nt01_rpmh_irq_update(irqReg, bit, 0u);
    IOLockUnlock(lock);
    nt01_adsp_stats[15] = static_cast<int32_t>(lcx | (lmx << 8) | (done ? (1u << 16) : (1u << 15)));
    return 0;
}

struct ScmResult {
    int64_t x0;
    uint64_t x1;
};

ScmResult scmCall(uint32_t command, uint32_t arginfo, uint64_t a, uint64_t b, uint64_t c) {
    ScmResult result = {-1, 0u};
    const uint64_t baseFn = qcom_scm_fn(QCOM_SCM_SVC_PIL, command);
    for (unsigned busy = 0u; busy < 20u; ++busy) {
        uint64_t fn = baseFn, curArgInfo = arginfo;
        uint64_t cur0 = a, cur1 = b, cur2 = c, session = 0u;
        nt01_scm_lock();
        for (unsigned resumes = 0u; resumes < 100000u; ++resumes) {
            register uint64_t x0 __asm__("x0") = fn;
            register uint64_t x1 __asm__("x1") = curArgInfo;
            register uint64_t x2 __asm__("x2") = cur0;
            register uint64_t x3 __asm__("x3") = cur1;
            register uint64_t x4 __asm__("x4") = cur2;
            register uint64_t x5 __asm__("x5") = 0u;
            register uint64_t x6 __asm__("x6") = session;
            register uint64_t x7 __asm__("x7") = 0u;
            __asm__ volatile("smc #0"
                             : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3), "+r"(x4), "+r"(x5), "+r"(x6), "+r"(x7)
                             :
                             : "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
            const int64_t st = static_cast<int64_t>(x0);
            if (st == QCOM_SCM_INTERRUPTED) {
                fn = QCOM_SCM_INTERRUPTED;
                session = x6;
                continue;
            }
            if (st == QCOM_SCM_WAITQ_WAKE) {
                fn = qcom_scm_fn(QCOM_SCM_SVC_WAITQ, QCOM_SCM_WAITQ_ACK);
                curArgInfo = 1u;
                cur0 = x2 & 0xffffffffu;
                cur1 = 0u;
                cur2 = 0u;
                session = 0u;
                continue;
            }
            result = {st, x1};
            break;
        }
        nt01_scm_unlock();
        if (result.x0 != QCOM_SCM_V2_EBUSY) break;
        IOSleep(30);
    }
    nt01_adsp_stats[13] = static_cast<int32_t>(result.x0);
    nt01_adsp_stats[14] = static_cast<int32_t>(result.x1);
    return result;
}

bool scmOk(const ScmResult &r) { return r.x0 == 0 && r.x1 == 0u; }

void cleanToPoc(const void *start, size_t length) {
    uint64_t ctr = 0ull;
    __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
    const uintptr_t line = static_cast<uintptr_t>(4u) << ((ctr >> 16) & 15u);
    const uintptr_t begin = reinterpret_cast<uintptr_t>(start) & ~(line - 1u);
    const uintptr_t end = reinterpret_cast<uintptr_t>(start) + length;
    for (uintptr_t a = begin; a < end; a += line) {
        __asm__ volatile("dc civac, %0" :: "r"(a) : "memory");
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

struct Image {
    void *file;
    uint64_t size;
    QcomMdtImage mdt;
    IOBufferMemoryDescriptor *meta;
};

Image gDtbImage, gAdspImage;

int fileRead(void *ctx, uint64_t offset, void *to, size_t length) {
    return nt01_fw_read(ctx, offset, to, length);
}

void releaseImage(Image &image) {
    if (image.file) nt01_fw_close(image.file);
    if (image.meta) image.meta->release();
    image.file = nullptr;
    image.meta = nullptr;
}

int openImage(Image &image, const char *path) {
    int rc = nt01_fw_open(path, &image.file, &image.size);
    if (rc) {
        image.file = nullptr;
        return rc;
    }
    rc = qcom_mdt_parse(&image.mdt, image.size, fileRead, image.file);
    if (rc) {
        releaseImage(image);
        return 1000 - rc;
    }
    return 0;
}

int authenticateHeader(Image &image, uint32_t pas, uint64_t base) {
    const uint64_t bytes = qcom_mdt_metadata_size(&image.mdt);
    image.meta = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task,
        static_cast<IOOptionBits>(kIODirectionInOut) | static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous),
        bytes, 0xfffffffffffff000ull);
    if (!image.meta || image.meta->prepare() != kIOReturnSuccess) return -12;
    uint8_t *va = static_cast<uint8_t *>(image.meta->getBytesNoCopy());
    if (!va || qcom_mdt_metadata(&image.mdt, fileRead, image.file, va, bytes)) return -5;
    cleanToPoc(va, static_cast<size_t>(bytes));
    const uint64_t phys = image.meta->getPhysicalSegment(0u, nullptr, kIOMemoryMapperNone);
    if (!scmOk(scmCall(QCOM_SCM_PAS_INIT_IMAGE, qcom_scm_args(2u, QCOM_SCM_VAL, QCOM_SCM_RW, 0u), pas, phys, 0u))) {
        return -1;
    }
    if (image.mdt.relocatable &&
        !scmOk(scmCall(QCOM_SCM_PAS_MEM_SETUP, qcom_scm_args(3u, 0u, 0u, 0u), pas, base, qcom_mdt_span(&image.mdt)))) {
        return -2;
    }
    return 0;
}

int loadSegments(Image &image, uint64_t base, uint64_t size) {
    Window region = {};
    if (!mapWindow(region, base, size, kIOMapWriteCombineCache)) return -12;
    constexpr size_t kChunk = 256u * 1024u;
    uint8_t *bounce = static_cast<uint8_t *>(IOMallocData(kChunk));
    int rc = bounce ? 0 : -12;
    for (unsigned i = 0u; !rc && i < image.mdt.count; ++i) {
        const QcomMdtSegment &s = image.mdt.segment[i];
        uint64_t at = 0ull;
        if (!s.load) continue;
        if (qcom_mdt_place(&image.mdt, i, base, size, &at)) { rc = -7; break; }
        uint8_t *to = const_cast<uint8_t *>(region.va) + at;
        for (uint64_t done = 0ull; !rc && done < s.file_size;) {
            const size_t n = (s.file_size - done < kChunk) ? static_cast<size_t>(s.file_size - done) : kChunk;
            if (nt01_fw_read(image.file, s.file_offset + done, bounce, n)) { rc = -5; break; }
            memcpy(to + done, bounce, n);
            done += n;
        }
        if (!rc && s.memory_size > s.file_size) {
            bzero(to + s.file_size, static_cast<size_t>(s.memory_size - s.file_size));
        }
    }
    __asm__ volatile("dsb sy" ::: "memory");
    if (bounce) IOFreeData(bounce, kChunk);
    unmapWindow(region);
    return rc;
}

void serviceSmp2p();
void applyClients();
void pumpSends();

void serviceGlink() {
    if (!gGlinkStarted) return;
    if (!gGlink.rx.data) {
        uint32_t size = 0u;
        if (volatile uint8_t *rx = findItem(kItemGlinkRx, &size)) qcom_glink_set_rx(&gGlink, rx, size);
    }
    (void)qcom_glink_poll(&gGlink);
    pumpSends();
    uint32_t up = 0u;
    for (unsigned i = 0u; i < gClientCount; ++i) {
        if (gClients[i].glink && gClients[i].glink->up) up |= 1u << i;
    }
    nt01_adsp_stats[9] = static_cast<int32_t>(gGlink.rx_messages);
    nt01_adsp_stats[10] = static_cast<int32_t>(gGlink.tx_messages);
    nt01_adsp_stats[11] = static_cast<int32_t>(up | (static_cast<uint32_t>(gGlink.version_agreed) << 14) |
                                               (static_cast<uint32_t>(gGlink.broken) << 15));
    nt01_adsp_stats[12] = static_cast<int32_t>(gGlink.unknown_opens);
    if (gGlink.unknown_opens && strncmp(nt01_adsp_text, "crash: ", 7u) != 0) {
        note("open: ", gGlink.unknown_names);
    }
    if (gGlink.version_agreed && nt01_adsp_stats[0] >= StReady && nt01_adsp_stats[0] < StGlink) setStage(StGlink);
    if (up && nt01_adsp_stats[0] >= StGlink) setStage(StChannel);
}

void serviceSmp2p() {
    if (!gP2p.in) {
        if (volatile uint8_t *in = findItem(kItemIn, nullptr)) {
            gP2p.in = reinterpret_cast<volatile uint32_t *>(in);
        } else {
            return;
        }
    }
    uint32_t value = 0u, changed = 0u;
    if (qcom_smp2p_service(&gP2p, "slave-kernel", &value, &changed)) kickSmp2p();
    gSlave = value;
    nt01_adsp_stats[3] = static_cast<int32_t>(value);
    if (changed & value & kFatal) readCrashReason();
    if ((value & kHandover) && !gHandedOver) {
        gHandedOver = true;
        (void)voteRails(0u, 0u);
    }
}

void service(uint32_t bits) {
    if (bits & kEvAop) (void)qcom_qmp_step(&gQmp);
    if (bits & (kEvSmp2p | kEvGlink)) serviceSmp2p();
    if (bits & (kEvGlink | kEvSend)) {
        applyClients();
        serviceGlink();
    }
}

template <typename F>
bool waitUntil(uint32_t ms, F done) {
    uint64_t deadline = 0ull;
    clock_interval_to_deadline(ms, kMillisecondScale, &deadline);
    while (!done()) {
        const uint64_t now = mach_absolute_time();
        if (now >= deadline) return done();
        uint64_t left = 0ull;
        absolutetime_to_nanoseconds(deadline - now, &left);
        service(waitEvents(static_cast<uint32_t>(left / 1000000ull) + 1u));
    }
    return true;
}

void clientState(void *ctx, QcomGlinkChannel *, int up) {
    Nt01AdspChannel *c = static_cast<Nt01AdspChannel *>(ctx);
    const uint64_t old = __atomic_load_n(&c->epoch, __ATOMIC_RELAXED);
    // Each new connection gets a distinct odd value. This callback and the
    // send pump run on the same ADSP worker; producers only load the epoch.
    __atomic_store_n(&c->epoch, ((old + 2u) & ~1ull) | (up ? 1ull : 0ull), __ATOMIC_RELEASE);
    if (c->client.state) c->client.state(c->context, up);
}

void clientReceive(void *ctx, QcomGlinkChannel *, const uint8_t *data, uint32_t length) {
    Nt01AdspChannel *c = static_cast<Nt01AdspChannel *>(ctx);
    if (c->client.receive) c->client.receive(c->context, data, length);
}

void applyClients() {
    if (!gGlinkStarted || !gClientLock) return;
    const QcomGlinkClient glue = {clientState, clientReceive};
    IOLockLock(gClientLock);
    for (unsigned i = 0u; i < gClientCount; ++i) {
        Nt01AdspChannel &c = gClients[i];
        if (!c.glink) {
            c.glink = qcom_glink_channel(&gGlink, c.name, c.intent_size, c.intent_count, c.storage, &glue, &c, c.initiator);
        }
    }
    IOLockUnlock(gClientLock);
}

void pumpSends() {
    if (!gClientLock) return;
    for (unsigned i = 0u; i < gClientCount; ++i) {
        Nt01AdspChannel &c = gClients[i];
        if (!c.glink || !c.glink->up) continue;
        for (;;) {
            IOLockLock(gClientLock);
            if (!c.count) { IOLockUnlock(gClientLock); break; }
            Nt01AdspChannel::Message *m = &c.queue[c.head];
            if (m->deadline && (m->epoch != nt01_adsp_channel_epoch(&c) ||
                                mach_absolute_time() >= m->deadline)) {
                c.head = (c.head + 1u) % kQueue;
                c.count -= 1u;
                IOLockUnlock(gClientLock);
                continue;
            }
            IOLockUnlock(gClientLock);
            const int rc = qcom_glink_send(&gGlink, c.glink, m->data, m->length);
            if (rc != QcomGlinkOk) break;
            IOLockLock(gClientLock);
            c.head = (c.head + 1u) % kQueue;
            c.count -= 1u;
            IOLockUnlock(gClientLock);
        }
    }
}

bool attachIrqs() {
    int rc = 0;
    for (unsigned tries = 0u;; ++tries) {
        rc = armcpu_spi_attach(32u + NT01_IPCC_SPI, false, ipccIrq, nullptr, nullptr, nullptr);
        if (rc != kIOReturnNotReady || tries == 240u) break;
        IOSleep(250);
    }
    if (rc) {
        fail(StDoorbells, rc);
        return false;
    }
    const uint32_t enable[3] = {
        qcom_ipcc_id(QCOM_IPCC_CLIENT_LPASS, QCOM_IPCC_SIGNAL_SMP2P),
        qcom_ipcc_id(QCOM_IPCC_CLIENT_LPASS, QCOM_IPCC_SIGNAL_GLINK_QMP),
        qcom_ipcc_id(QCOM_IPCC_CLIENT_AOP, QCOM_IPCC_SIGNAL_GLINK_QMP),
    };
    for (uint32_t id : enable) wr32(gIpcc, QCOM_IPCC_RECV_ENABLE, id);
    return true;
}

int openPair(Image &dtb, Image &adsp, const char *source, char *path, size_t size) {
    const bool modem = (strcmp(source, "modem:") == 0);
    snprintf(path, size, modem ? "%sadsp_dtb" : "%s/adsp_dtb.mbn", source);
    int rc = openImage(dtb, path);
    if (rc) return rc;
    snprintf(path, size, modem ? "%sadsp" : "%s/adsp.mbn", source);
    rc = openImage(adsp, path);
    if (rc) releaseImage(dtb);
    return rc;
}

int openFirmware(Image &dtb, Image &adsp, char *path, size_t size, const char *chosen) {
    const char *sources[2] = {"modem:", "/private/var/firmware/qcom/sm8650/nt01"};
    const unsigned count = chosen ? 1u : 2u;
    if (chosen) sources[0] = chosen;
    int rc = ENOENT;
    for (unsigned attempt = 0u; attempt < 120u; ++attempt) {
        int first = 0;
        for (unsigned s = 0u; s < count; ++s) {
            rc = openPair(dtb, adsp, sources[s], path, size);
            if (!rc) return 0;
            if (!s) first = rc;
            if (rc != ENOENT && rc != ENXIO && rc != EIO) return rc;
        }
        rc = first;
        IOSleep(250);
    }
    return rc;
}

void shutdownDsp(bool dtb, bool adsp) {
    if (adsp) (void)scmCall(QCOM_SCM_PAS_SHUTDOWN, qcom_scm_args(1u, 0u, 0u, 0u), NT01_ADSP_PAS_ID, 0u, 0u);
    if (dtb) (void)scmCall(QCOM_SCM_PAS_SHUTDOWN, qcom_scm_args(1u, 0u, 0u, 0u), NT01_ADSP_DTB_PAS_ID, 0u, 0u);
}

bool startAdsp() {
    char dir[80] = "";
    const bool chosen = PE_parse_boot_argn("adsp-fw", dir, sizeof(dir)) && dir[0];
    char path[112] = "";
    int rc = openFirmware(gDtbImage, gAdspImage, path, sizeof(path), chosen ? dir : nullptr);
    if (rc) {
        note("fw: ", path);
        fail(StFirmware, rc);
        IOLog("NT01 ADSP: firmware open failed path=%s rc=%d\n", path, rc);
        return false;
    }
    nt01_adsp_stats[7] = static_cast<int32_t>(gAdspImage.size >> 10);
    setStage(StFirmware);
    if (nt01_adsp_stats[3] > 0) {
        fail(StFirmware, -114);
        releaseImage(gDtbImage);
        releaseImage(gAdspImage);
        return false;
    }

    if ((rc = allocItem(kItemOut, QCOM_SMP2P_ITEM_BYTES))) {
        fail(StSmp2p, rc);
        releaseImage(gDtbImage);
        releaseImage(gAdspImage);
        return false;
    }
    qcom_smp2p_init_out(&gP2p, reinterpret_cast<volatile uint32_t *>(findItem(kItemOut, nullptr)), 0u, kRemotePid);
    (void)qcom_smp2p_add_entry(&gP2p, "master-kernel");
    setStage(StSmp2p);
    if (!attachIrqs()) {
        releaseImage(gDtbImage);
        releaseImage(gAdspImage);
        return false;
    }
    kickSmp2p();
    setStage(StDoorbells);

    qcom_qmp_init(&gQmp, reinterpret_cast<volatile uint32_t *>(gAoss.va), NT01_AOSS_QMP_SIZE, kickAop, nullptr);
    for (int phase = 0; phase < 4 && qcom_qmp_step(&gQmp) > 0 && gQmp.state != QcomQmpOpen; ++phase) {
        (void)waitUntil(1000u, [] { return qcom_qmp_step(&gQmp) == QcomQmpOpen || gQmp.state < 0; });
    }
    nt01_adsp_stats[5] = (nt01_adsp_stats[5] & ~0xff) | (gQmp.state & 0xff);
    if (gQmp.state != QcomQmpOpen) {
        fail(StLoadState, gQmp.state);
        releaseImage(gDtbImage);
        releaseImage(gAdspImage);
        return false;
    }
    (void)qcom_qmp_send(&gQmp, "{class: image, res: load_state, name: adsp, val: on}");
    if (!waitUntil(1000u, [] { return qcom_qmp_step(&gQmp) == QcomQmpOpen; })) {
        qcom_qmp_abandon(&gQmp);
        fail(StLoadState, -60);
        releaseImage(gDtbImage);
        releaseImage(gAdspImage);
        return false;
    }
    setStage(StLoadState);

    uint8_t *db = static_cast<uint8_t *>(IOMallocData(NT01_CMD_DB_SIZE));
    uint32_t lcx = 0u, lmx = 0u;
    const bool railsOk = db && readCmdDb(db) &&
                         qcom_cmd_db_find(db, NT01_CMD_DB_SIZE, "lcx.lvl", &gLcx) == QcomRpmhOk &&
                         qcom_cmd_db_find(db, NT01_CMD_DB_SIZE, "lmx.lvl", &gLmx) == QcomRpmhOk &&
                         qcom_rpmh_level_index(&gLcx, 0xffffffffu, &lcx) == QcomRpmhOk &&
                         qcom_rpmh_level_index(&gLmx, 0xffffffffu, &lmx) == QcomRpmhOk;
    if (db) IOFreeData(db, NT01_CMD_DB_SIZE);
    if (!railsOk) {
        fail(StRails, -2);
        releaseImage(gDtbImage);
        releaseImage(gAdspImage);
        return false;
    }
    if ((rc = voteRails(lcx, lmx))) {
        fail(StRails, rc);
        releaseImage(gDtbImage);
        releaseImage(gAdspImage);
        return false;
    }
    setStage(StRails);

    if ((rc = authenticateHeader(gDtbImage, NT01_ADSP_DTB_PAS_ID, NT01_ADSP_DTB_BASE)) ||
        (rc = loadSegments(gDtbImage, NT01_ADSP_DTB_BASE, NT01_ADSP_DTB_SIZE)) ||
        (rc = scmOk(scmCall(QCOM_SCM_PAS_AUTH_AND_RESET, qcom_scm_args(1u, 0u, 0u, 0u), NT01_ADSP_DTB_PAS_ID, 0u, 0u)) ? 0 : -3)) {
        fail(StDtb, rc);
        (void)voteRails(0u, 0u);
        releaseImage(gDtbImage);
        releaseImage(gAdspImage);
        return false;
    }
    setStage(StDtb);

    if ((rc = authenticateHeader(gAdspImage, NT01_ADSP_PAS_ID, NT01_ADSP_SLPI_BASE)) ||
        (rc = loadSegments(gAdspImage, NT01_ADSP_SLPI_BASE, NT01_ADSP_SLPI_SIZE))) {
        fail(StLoaded, rc);
        shutdownDsp(true, false);
        (void)voteRails(0u, 0u);
        releaseImage(gDtbImage);
        releaseImage(gAdspImage);
        return false;
    }
    setStage(StLoaded);

    const uint64_t began = mach_absolute_time();
    if (!scmOk(scmCall(QCOM_SCM_PAS_AUTH_AND_RESET, qcom_scm_args(1u, 0u, 0u, 0u), NT01_ADSP_PAS_ID, 0u, 0u))) {
        fail(StStarted, -3);
        shutdownDsp(true, false);
        (void)voteRails(0u, 0u);
        releaseImage(gDtbImage);
        releaseImage(gAdspImage);
        return false;
    }
    setStage(StStarted);

    const bool ready = waitUntil(5000u, [] { return (gSlave & (kReady | kFatal)) != 0u; });
    uint64_t ns = 0ull;
    absolutetime_to_nanoseconds(mach_absolute_time() - began, &ns);
    nt01_adsp_stats[8] = static_cast<int32_t>(ns / 1000000ull);
    releaseImage(gDtbImage);
    releaseImage(gAdspImage);
    if (!ready || (gSlave & kFatal)) {
        readCrashReason();
        fail(StReady, ready ? -5 : -60);
        shutdownDsp(true, true);
        if (!gHandedOver) (void)voteRails(0u, 0u);
        IOLog("NT01 ADSP: ready timeout/fatal slave=0x%x txt=%s\n", gSlave, nt01_adsp_text);
        return false;
    }
    setStage(StReady);
    IOLog("NT01 ADSP: ready in %d ms (adsp=%d KiB)\n", nt01_adsp_stats[8], nt01_adsp_stats[7]);
    return true;
}

bool startGlink() {
    int rc = allocItem(kItemGlinkDesc, 32u);
    if (!rc) rc = allocItem(kItemGlinkTx, kGlinkFifo);
    uint32_t size = 0u;
    volatile uint8_t *desc = findItem(kItemGlinkDesc, nullptr);
    volatile uint8_t *txf = findItem(kItemGlinkTx, &size);
    if (rc || !desc || !txf) {
        fail(StGlink, rc ? rc : -2);
        return false;
    }
    volatile uint32_t *d = reinterpret_cast<volatile uint32_t *>(desc);
    const QcomGlinkFifo tx = {&d[1], &d[0], txf, size};
    const QcomGlinkFifo rx = {&d[3], &d[2], nullptr, 0u};
    qcom_glink_init(&gGlink, tx, rx, kickGlink, nullptr);
    gGlinkStarted = true;
    applyClients();
    serviceGlink();
    return true;
}

void adspWorker(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "nt01-adsp");
    unsigned mode = 0u;
    PE_parse_boot_argn("adsp", &mode, sizeof(mode));
    if (!mapWindow(gSmemW, NT01_SMEM_BASE, NT01_SMEM_SIZE) ||
        !mapWindow(gMutex, NT01_TCSR_MUTEX3_BASE, 0x1000ull) ||
        !mapWindow(gIpcc, NT01_IPCC_BASE, 0x1000ull) ||
        !mapWindow(gAoss, NT01_AOSS_QMP_BASE, NT01_AOSS_QMP_SIZE) ||
        !mapWindow(gRsc, NT01_RPMH_RSC_DRV2_BASE, NT01_RPMH_RSC_SIZE)) {
        fail(StMapped, -12);
        thread_terminate(current_thread());
        return;
    }
    gSmem = {gSmemW.va, static_cast<uint32_t>(NT01_SMEM_SIZE)};
    gLayout = qcom_rsc_layout(rd32(gRsc, 0u));
    setStage(StMapped);
    survey();
    setStage(StSurveyed);
    if (mode < 2u || !startAdsp() || !startGlink()) {
        thread_terminate(current_thread());
        return;
    }
    for (;;) {
        bool pending = false;
        for (unsigned i = 0u; i < gClientCount; ++i) pending |= (gClients[i].count != 0u);
        service(waitEvents(pending ? 1000u : 3600u * 1000u) | (pending ? kEvSend : 0u));
    }
}

}  // namespace

extern "C" void nt01_adsp_prepare(void) {
    registerAdspDiagSysctl();
    if (__atomic_exchange_n(&gPrepared, 1u, __ATOMIC_ACQ_REL) != 0u) return;
    gClientLock = IOLockAlloc();
}

extern "C" void nt01_adsp_probe(void) {
    unsigned mode = 0u;
    if (!PE_parse_boot_argn("adsp", &mode, sizeof(mode)) || !mode) return;
    nt01_adsp_prepare();
    if (__atomic_exchange_n(&gStarted, 1u, __ATOMIC_ACQ_REL) != 0u) return;
    thread_t thread = THREAD_NULL;
    if (!gClientLock || kernel_thread_start(adspWorker, nullptr, &thread) != KERN_SUCCESS) {
        fail(StMapped, -7);
        return;
    }
    thread_deallocate(thread);
}

extern "C" Nt01AdspChannel *nt01_adsp_channel(const char *name, uint32_t intent_size, uint32_t intent_count,
                                              int initiator, const Nt01AdspClient *client, void *context) {
    if (!gClientLock || !name || !client || !intent_size || !intent_count || intent_count > QCOM_GLINK_MAX_LOCAL_INTENTS) {
        return nullptr;
    }
    uint8_t *storage = static_cast<uint8_t *>(IOMallocData(static_cast<vm_size_t>(intent_size) * intent_count));
    auto *queue = static_cast<Nt01AdspChannel::Message *>(IOMallocData(sizeof(Nt01AdspChannel::Message) * kQueue));
    IOLockLock(gClientLock);
    Nt01AdspChannel *c = (gClientCount < kClients && storage && queue) ? &gClients[gClientCount] : nullptr;
    if (c) {
        bzero(c, sizeof(*c));
        strlcpy(c->name, name, sizeof(c->name));
        c->intent_size = intent_size;
        c->intent_count = intent_count;
        c->initiator = initiator;
        c->client = *client;
        c->context = context;
        c->storage = storage;
        c->queue = queue;
        __atomic_store_n(&gClientCount, gClientCount + 1u, __ATOMIC_RELEASE);
    }
    IOLockUnlock(gClientLock);
    if (!c) {
        if (storage) IOFreeData(storage, static_cast<vm_size_t>(intent_size) * intent_count);
        if (queue) IOFreeData(queue, sizeof(Nt01AdspChannel::Message) * kQueue);
        return nullptr;
    }
    wake(kEvSend);
    return c;
}

extern "C" uint64_t nt01_adsp_channel_epoch(const Nt01AdspChannel *c) {
    return c ? __atomic_load_n(&c->epoch, __ATOMIC_ACQUIRE) : 0ull;
}

static int enqueueAdsp(Nt01AdspChannel *c, const void *data, uint32_t length,
                       uint64_t epoch, uint64_t deadline) {
    if (!gClientLock || !c || !data || !length) return -2;
    if (length > NT01_ADSP_MAX_MESSAGE) return -1;
    IOLockLock(gClientLock);
    if (c->count == kQueue || (deadline && (!(epoch & 1u) ||
        epoch != nt01_adsp_channel_epoch(c) || mach_absolute_time() >= deadline))) {
        IOLockUnlock(gClientLock);
        return -1;
    }
    Nt01AdspChannel::Message &m = c->queue[(c->head + c->count) % kQueue];
    memcpy(m.data, data, length);
    m.length = length;
    m.epoch = epoch;
    m.deadline = deadline;
    c->count += 1u;
    IOLockUnlock(gClientLock);
    wake(kEvSend);
    return 0;
}

extern "C" int nt01_adsp_send(Nt01AdspChannel *c, const void *data, uint32_t length) {
    return enqueueAdsp(c, data, length, 0ull, 0ull);
}

extern "C" int nt01_adsp_send_until(Nt01AdspChannel *c, const void *data, uint32_t length,
                                    uint64_t epoch, uint64_t deadline) {
    if (!deadline) return -2;
    return enqueueAdsp(c, data, length, epoch, deadline);
}
