#!/usr/bin/env python3
"""Build libNativeLegacyDisplay.late.a for nubia Pad Pro (NT01 / SM8650) on macOS 27.3 (26C5035r, arm64e).

Compiles:
  - GopFramebuffer (NativeLegacyDisplay + NativeGOPPresenter) against legacy-display-26C5035r.json
  - AppleKeyStoreState (NativeKeyStoreEvents) + Nt01KeyStoreProbe.cpp
  - SoftwareAES (NativeAES) against software-aes-26C5035r.json + Nt01SoftwareAesProbe.cpp
  - Self-contained NT01 native drivers under package/Nt01*.{c,cpp}

Emits build/native-legacy-display/libNativeLegacyDisplay.late.a and build-report.json
matching the hash check in UniXNU/scripts/build-xnu-4k-baseline.sh.
"""
from __future__ import annotations

import argparse
import concurrent.futures
import hashlib
import json
import os
from pathlib import Path
import struct
import subprocess
import sys

# Ensure UniXNU scripts/ is importable when invoked via `device:scripts/build-nt01-drivers-27.py`.
ROOT = Path.cwd().resolve()
sys.path.insert(0, str(ROOT / 'scripts'))
from kernel_target import ARCH, IOS_VERSION, TRIPLE, check_object  # noqa: E402

DEVICE = Path(os.environ.get('UNIXNU_DEVICE') or Path(__file__).resolve().parents[1]).resolve()
PACKAGE = DEVICE / 'package'
FIXTURES = Path(__file__).resolve().parent
OUT = ROOT / 'build/native-legacy-display'

NT01_C_SOURCES = [
    'Nt01BootPolicy.c',
    'Nt01Rpmh.c',
    'Nt01GeniI2c.c',
    'Nt01GeniSpi.c',
    'Nt01Novatek.c',
    'Nt01Hid.c',
    'Nt01DiagOverlay.c',
    'Nt01Aw882xx.c',
    'Nt01AudioReach.c',
    'Nt01MicProbe.c',
    'Nt01SwrPassive.c',
    'Nt01SwrCold.c',
    'Nt01SwrCmd.c',
    'Nt01Capture.c',
    'Nt01LpassPrm.c',
    'Nt01WcnPower.c',
    'FatVolume.c',
    'QcomMdt.c',
    'QcomSmem.c',
    'QcomSmp2p.c',
    'QcomQmp.c',
    'QcomGlink.c',
    'Nt01Battmgr.c',
]

NT01_CPP_SOURCES = [
    'Nt01OptionalStubs.cpp',
    'Nt01BootReset.cpp',
    'Nt01ThermalProbe.cpp',
    'Nt01SoftwareAesProbe.cpp',
    'Nt01KeyStoreProbe.cpp',
    'Nt01Buttons.cpp',
    'Nt01TouchProbe.cpp',
    'Nt01CpuFreqProbe.cpp',
    'Nt01AudioProbe.cpp',
    'Nt01AdspFirmware.cpp',
    'Nt01AdspProbe.cpp',
    'Nt01WifiProbe.cpp',
    'Nt01WifiRuntime.cpp',
    'WifiNet.cpp',
    'Nt01WifiPowerPolicy.cpp',
    'Nt01BluetoothProbe.cpp',
    'Nt01GpuProbe.cpp',
]

NT01_LATE_CPP_SOURCES = [
    'Nt01Backlight.cpp',
    'Nt01BatteryProbe.cpp',
    'Nt01UsbProbe.cpp',
    'Nt01AudioService.cpp',
]

NT01_TOUCH_FW_SIZE = 245760
NT01_TOUCH_FW_SHA256 = '9d50047d32f26cf5840f398cff59402f46c8553ef310df4381fa3f002914966a'


def run(cmd, **kw):
    return subprocess.check_output([str(x) for x in cmd], timeout=300, **kw)


def require(cond: bool, msg: str) -> None:
    if not cond:
        raise SystemExit(msg)


def sha(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def macho(data: bytes) -> dict:
    magic, cpu, _, _, count = struct.unpack_from('<5I', data)
    require(magic == 0xfeedfacf and cpu == 0x100000c, 'arm64 Mach-O object required')
    commands, segments, offset = [], [], 32
    for _ in range(count):
        command, size = struct.unpack_from('<2I', data, offset)
        commands.append((command, offset, size))
        if command == 0x19:
            nsects = struct.unpack_from('<I', data, offset + 64)[0]
            sections = []
            for i in range(nsects):
                at = offset + 72 + 80 * i
                va, length, fileoff = struct.unpack_from('<QQI', data, at + 32)
                sections.append({
                    'name': data[at:at + 16].rstrip(b'\0').decode(),
                    'va': va, 'size': length, 'fileoff': fileoff, 'command_offset': at,
                })
            segments.append({'sections': sections})
        offset += size
    return {'commands': commands, 'segments': segments}


def object_symbols(data: bytes) -> list[tuple[str, int, int]]:
    commands = macho(data)['commands']
    st = next(p for c, p, _ in commands if c == 2)
    sy, count, strings, _ = struct.unpack_from('<4I', data, st + 8)
    found = []
    for i in range(count):
        ix, kind, _, _, va = struct.unpack_from('<IBBHQ', data, sy + i * 16)
        found.append((data[strings + ix:data.index(b'\0', strings + ix)].decode(), va, kind))
    return found


def object_vtable(data: bytes, found: list[tuple[str, int, int]], name: str, count: int):
    va = next(v for n, v, _ in found if n == name)
    entries = {}
    for segment in macho(data)['segments']:
        for sec in segment['sections']:
            if sec['va'] <= va < sec['va'] + sec['size']:
                ro, rc = struct.unpack_from('<2I', data, sec['command_offset'] + 56)
                for i in range(rc):
                    offset, bits = struct.unpack_from('<2I', data, ro + i * 8)
                    if (bits >> 27 & 1) and (bits >> 25 & 3 == 3) and (bits >> 28 == 11):
                        entries[sec['va'] + offset] = (
                            found[bits & 0xffffff][0],
                            struct.unpack_from('<Q', data, sec['fileoff'] + offset)[0],
                        )
    return [entries.get(va + 16 + i * 8) for i in range(count)]


def discriminator(name: str) -> int:
    """clang ptrauth_string_discriminator: SipHash-2-4 modulo 0xffff + 1."""
    mask = (1 << 64) - 1
    rotl = lambda x, b: ((x << b) | (x >> (64 - b))) & mask  # noqa: E731
    key = bytes([0xb5, 0xd4, 0xc9, 0xeb, 0x79, 0x10, 0x4a, 0x79,
                 0x6f, 0xec, 0x8b, 0x1b, 0x42, 0x87, 0x81, 0xd4])
    k0, k1 = struct.unpack('<2Q', key)
    v = [0x736f6d6570736575 ^ k0, 0x646f72616e646f6d ^ k1,
         0x6c7967656e657261 ^ k0, 0x7465646279746573 ^ k1]

    def rounds(n: int) -> None:
        for _ in range(n):
            v[0] = (v[0] + v[1]) & mask; v[1] = rotl(v[1], 13) ^ v[0]; v[0] = rotl(v[0], 32)
            v[2] = (v[2] + v[3]) & mask; v[3] = rotl(v[3], 16) ^ v[2]
            v[0] = (v[0] + v[3]) & mask; v[3] = rotl(v[3], 21) ^ v[0]
            v[2] = (v[2] + v[1]) & mask; v[1] = rotl(v[1], 17) ^ v[2]; v[2] = rotl(v[2], 32)

    data = name.encode()
    full = len(data) & ~7
    for i in range(0, full, 8):
        m = struct.unpack_from('<Q', data, i)[0]
        v[3] ^= m; rounds(2); v[0] ^= m
    b = (len(data) << 56) & mask
    for i, c in enumerate(data[full:]):
        b |= c << (8 * i)
    v[3] ^= b; rounds(2); v[0] ^= b; v[2] ^= 0xff; rounds(4)
    return (v[0] ^ v[1] ^ v[2] ^ v[3]) % 0xffff + 1


def stage_legacy_display_source(src: Path, dst: Path) -> None:
    """Stage NativeLegacyDisplay.cpp with NT01 landscape fb-rotate (1=90 CCW, 3=90 CW) support."""
    text = src.read_text(encoding='utf-8').replace('\r\n', '\n')

    def replace_once(old: str, new: str, label: str) -> None:
        nonlocal text
        require(text.count(old) == 1, f'stage_legacy_display_source anchor mismatch ({label}): count={text.count(old)}')
        text = text.replace(old, new, 1)

    rot_helpers = '''extern "C" {
extern volatile uint32_t nt01_diag_overlay_enabled;
extern volatile uint32_t nt01_diag_overlay_swap_gen;
volatile uint32_t nt01_gop_par_attr = 0xffu;
volatile uint64_t nt01_flush_last_ticks = 0ull;
volatile uint32_t nt01_copy_kb_last = 0u;
volatile uint32_t nt01_copy_fmt_last = 0u;
void nt01_backlight_on_frame_presented(void);
void nt01_diag_overlay_render(volatile void *fb, uint64_t fbBytes, uint64_t fbStride,
                              uint32_t physW, uint32_t physH, unsigned rot);
void nt01_interaction_hint(uint64_t now);
}
static uint32_t nt01ProbeParAttr(uintptr_t va) {
    uint64_t daif = 0ull, par = 1ull;
    __asm__ volatile(
        "mrs %0, daif\\n\\t"
        "msr daifset, #2\\n\\t"
        "at s1e1w, %2\\n\\t"
        "isb\\n\\t"
        "mrs %1, par_el1\\n\\t"
        "msr daif, %0\\n\\t"
        : "=&r"(daif), "=&r"(par)
        : "r"(va)
        : "memory");
    return (par & 1ull) ? 0xffu : static_cast<uint32_t>((par >> 56) & 0xffull);
}
static volatile uint32_t gNt01UserSleep = 0u;
static bool gNt01LastHudOn = false;
struct Nt01MapCacheEntry {
    IOMemoryDescriptor *desc;
    IOMemoryMap *map;
    uint64_t len;
    uint64_t stamp;
};
static Nt01MapCacheEntry gNt01MapCache[4];
static uint64_t gNt01MapCacheSeq = 0ull;
static void nt01MapCacheClear() {
    for (unsigned i = 0u; i < 4u; ++i) {
        OSSafeReleaseNULL(gNt01MapCache[i].map);
        OSSafeReleaseNULL(gNt01MapCache[i].desc);
        gNt01MapCache[i].len = 0ull;
        gNt01MapCache[i].stamp = 0ull;
    }
}
static IOMemoryMap *nt01MapSourceCopyback(IOMemoryDescriptor *memory, uint64_t needLen) {
    if (!memory) return nullptr;
    static int cacheOff = -1;
    if (cacheOff < 0) {
        unsigned v = 1u;
        PE_parse_boot_argn("fb-map-cache", &v, sizeof(v));
        cacheOff = (v == 0u) ? 1 : 0;
    }
    const IOOptionBits opts = kIOMapAnywhere | kIOMapReadOnly | kIOMapCopybackCache;
    if (cacheOff) return memory->map(opts);
    for (unsigned i = 0u; i < 4u; ++i) {
        if (gNt01MapCache[i].desc == memory && gNt01MapCache[i].map &&
            gNt01MapCache[i].map->getVirtualAddress() && gNt01MapCache[i].len >= needLen) {
            gNt01MapCache[i].stamp = ++gNt01MapCacheSeq;
            gNt01MapCache[i].map->retain();
            return gNt01MapCache[i].map;
        }
    }
    IOMemoryMap *m = memory->map(opts);
    if (m && m->getVirtualAddress() && m->getLength() >= needLen) {
        unsigned victim = 0u;
        for (unsigned i = 0u; i < 4u; ++i) {
            if (!gNt01MapCache[i].map) { victim = i; break; }
            if (gNt01MapCache[i].stamp < gNt01MapCache[victim].stamp) victim = i;
        }
        OSSafeReleaseNULL(gNt01MapCache[victim].map);
        OSSafeReleaseNULL(gNt01MapCache[victim].desc);
        memory->retain();
        m->retain();
        gNt01MapCache[victim].desc = memory;
        gNt01MapCache[victim].map = m;
        gNt01MapCache[victim].len = m->getLength();
        gNt01MapCache[victim].stamp = ++gNt01MapCacheSeq;
    }
    return m;
}
static inline bool nt01HudRect(uint32_t logW, uint32_t logH,
                               uint32_t *hx0, uint32_t *hy0, uint32_t *hx1, uint32_t *hy1) {
    if (!__atomic_load_n(&nt01_diag_overlay_enabled, __ATOMIC_ACQUIRE) || logW <= 64u || logH <= 80u) return false;
    uint32_t bw = 1400u;
    if (bw > logW - 64u) bw = logW - 64u;
    uint32_t bh = 110u;
    if (bh > logH - 80u) bh = logH - 80u;
    if (bw < 24u || bh < 96u) return false;
    *hx0 = 48u;
    *hy0 = 64u;
    *hx1 = 48u + bw;
    *hy1 = 64u + bh;
    return true;
}
// NT01 landscape rotation helpers (fb-rotate=1: 90 CCW / USB-C right; fb-rotate=3: 90 CW / USB-C left).
static inline unsigned nt01FbRotate() {
    unsigned rot=0;PE_parse_boot_argn("fb-rotate",&rot,sizeof(rot));
    return (rot==1u || rot==3u)?rot:0u;
}
static inline bool nt01RotFenceReady() {
    unsigned en=1u;PE_parse_boot_argn("fb-rot-fence",&en,sizeof(en));
    if(en==0u)return false;
    uint32_t a=0u,b=0u,c=0u,d=0u;
    if(&native_adreno_both_rings_fences && native_adreno_both_rings_fences(&a,&b,&c,&d))return true;
    if(&native_adreno_fences && native_adreno_fences(&a,&b))return true;
    return false;
}
struct Nt01RotJob {
    volatile uint8_t *dstBytes;
    uint64_t dstStride;
    uint32_t physW, physH;
    const uint8_t *srcBytes;
    uint64_t srcStride;
    uint32_t logW, logH;
    unsigned rot;
    uint8_t *shBytes;
    uint64_t shStride;
    bool shadowValid;
    bool hudOn;
    uint32_t hx0, hy0, hx1, hy1;
    uint32_t bandCount;
    uint64_t written[4];
};
static uint64_t nt01CopyRotatedBgraBand(const Nt01RotJob &j, uint32_t bandIdx, uint32_t bandCount) {
    const uint32_t tilesY = (j.logH + 15u) / 16u;
    const uint32_t byStart = ((bandIdx * tilesY) / bandCount) * 16u;
    const uint32_t byEnd = (bandIdx + 1u == bandCount) ? j.logH : (((bandIdx + 1u) * tilesY) / bandCount) * 16u;
    uint64_t written = 0ull;
    alignas(8) uint32_t tile[16][16];
    for (uint32_t by = byStart; by < byEnd; by += 16u) {
        const uint32_t th = (byEnd - by < 16u) ? (byEnd - by) : 16u;
        for (uint32_t bx = 0u; bx < j.logW; bx += 16u) {
            const uint32_t tw = (j.logW - bx < 16u) ? (j.logW - bx) : 16u;
            const size_t rowBytes = size_t(tw) * 4u;
            if (j.shBytes && j.shadowValid) {
                bool dirty = false;
                for (uint32_t sy = 0u; sy < th; ++sy) {
                    const uint8_t *sPtr = j.srcBytes + j.srcStride * (by + sy) + uint64_t(bx) * 4ull;
                    const uint8_t *hPtr = j.shBytes + j.shStride * (by + sy) + uint64_t(bx) * 4ull;
                    if (tw == 16u && (((reinterpret_cast<uintptr_t>(sPtr) | reinterpret_cast<uintptr_t>(hPtr)) & 7u) == 0u)) {
                        const uint64_t *s64 = reinterpret_cast<const uint64_t *>(static_cast<const void *>(sPtr));
                        const uint64_t *h64 = reinterpret_cast<const uint64_t *>(static_cast<const void *>(hPtr));
                        const uint64_t diff = (s64[0] ^ h64[0]) | (s64[1] ^ h64[1]) |
                                              (s64[2] ^ h64[2]) | (s64[3] ^ h64[3]) |
                                              (s64[4] ^ h64[4]) | (s64[5] ^ h64[5]) |
                                              (s64[6] ^ h64[6]) | (s64[7] ^ h64[7]);
                        if (diff != 0ull) { dirty = true; break; }
                    } else if (memcmp(sPtr, hPtr, rowBytes) != 0) {
                        dirty = true;
                        break;
                    }
                }
                if (!dirty) continue;
            }
            const bool tileHitsHud = j.hudOn && bx < j.hx1 && (bx + tw) > j.hx0 && by < j.hy1 && (by + th) > j.hy0;
            if (j.rot == 1u) {
                for (uint32_t sy = 0u; sy < th; ++sy) {
                    const uint32_t *inRow = reinterpret_cast<const uint32_t *>(j.srcBytes + j.srcStride * (by + sy)) + bx;
                    if (j.shBytes) {
                        memcpy(j.shBytes + j.shStride * (by + sy) + uint64_t(bx) * 4ull, inRow, rowBytes);
                    }
                    const uint32_t col = th - 1u - sy;
                    for (uint32_t sx = 0u; sx < tw; ++sx) tile[sx][col] = inRow[sx];
                }
                const uint32_t px0 = j.physW - by - th;
                for (uint32_t sx = 0u; sx < tw; ++sx) {
                    volatile uint32_t *outRow = reinterpret_cast<volatile uint32_t *>(j.dstBytes + j.dstStride * (bx + sx)) + px0;
                    if (!tileHitsHud && ((reinterpret_cast<uintptr_t>(outRow) & 7u) == 0u) && ((th & 1u) == 0u)) {
                        volatile uint64_t *out64 = reinterpret_cast<volatile uint64_t *>(reinterpret_cast<volatile void *>(outRow));
                        const uint64_t *in64 = reinterpret_cast<const uint64_t *>(static_cast<const void *>(tile[sx]));
                        for (uint32_t i = 0u; i < th / 2u; ++i) out64[i] = in64[i];
                    } else if (!tileHitsHud) {
                        for (uint32_t i = 0u; i < th; ++i) outRow[i] = tile[sx][i];
                    } else {
                        const uint32_t lx = bx + sx;
                        for (uint32_t i = 0u; i < th; ++i) {
                            const uint32_t ly = by + (th - 1u - i);
                            if (lx >= j.hx0 && lx < j.hx1 && ly >= j.hy0 && ly < j.hy1) continue;
                            outRow[i] = tile[sx][i];
                        }
                    }
                }
            } else {
                for (uint32_t sy = 0u; sy < th; ++sy) {
                    const uint32_t *inRow = reinterpret_cast<const uint32_t *>(j.srcBytes + j.srcStride * (by + sy)) + bx;
                    if (j.shBytes) {
                        memcpy(j.shBytes + j.shStride * (by + sy) + uint64_t(bx) * 4ull, inRow, rowBytes);
                    }
                    for (uint32_t sx = 0u; sx < tw; ++sx) tile[sx][sy] = inRow[sx];
                }
                for (uint32_t sx = 0u; sx < tw; ++sx) {
                    volatile uint32_t *outRow = reinterpret_cast<volatile uint32_t *>(j.dstBytes + j.dstStride * (j.physH - 1u - (bx + sx))) + by;
                    if (!tileHitsHud && ((reinterpret_cast<uintptr_t>(outRow) & 7u) == 0u) && ((th & 1u) == 0u)) {
                        volatile uint64_t *out64 = reinterpret_cast<volatile uint64_t *>(reinterpret_cast<volatile void *>(outRow));
                        const uint64_t *in64 = reinterpret_cast<const uint64_t *>(static_cast<const void *>(tile[sx]));
                        for (uint32_t i = 0u; i < th / 2u; ++i) out64[i] = in64[i];
                    } else if (!tileHitsHud) {
                        for (uint32_t sy = 0u; sy < th; ++sy) outRow[sy] = tile[sx][sy];
                    } else {
                        const uint32_t lx = bx + sx;
                        for (uint32_t sy = 0u; sy < th; ++sy) {
                            const uint32_t ly = by + sy;
                            if (lx >= j.hx0 && lx < j.hx1 && ly >= j.hy0 && ly < j.hy1) continue;
                            outRow[sy] = tile[sx][sy];
                        }
                    }
                }
            }
            written += uint64_t(tw) * th * 4ull;
        }
    }
    return written;
}
static IOLock *gNt01RotLock = nullptr;
static bool gNt01RotPoolInit = false;
static uint32_t gNt01RotActiveWorkers = 0u;
static uint32_t gNt01RotGen = 0u;
static uint32_t gNt01RotDone = 0u;
static Nt01RotJob gNt01RotJob;
static void nt01RotWorker(void *arg, wait_result_t) {
    const uint32_t idx = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(arg));
    uint32_t seenGen = 0u;
    for (;;) {
        IOLockLock(gNt01RotLock);
        while (gNt01RotGen == seenGen) {
            IOLockSleep(gNt01RotLock, &gNt01RotGen, THREAD_UNINT);
        }
        seenGen = gNt01RotGen;
        const Nt01RotJob job = gNt01RotJob;
        IOLockUnlock(gNt01RotLock);
        const uint64_t w = nt01CopyRotatedBgraBand(job, idx, job.bandCount);
        IOLockLock(gNt01RotLock);
        gNt01RotJob.written[idx] = w;
        gNt01RotDone += 1u;
        if (gNt01RotDone >= gNt01RotActiveWorkers) {
            IOLockWakeup(gNt01RotLock, &gNt01RotDone, true);
        }
        IOLockUnlock(gNt01RotLock);
    }
}
static void nt01EnsureRotPool() {
    if (gNt01RotPoolInit) return;
    gNt01RotPoolInit = true;
    gNt01RotLock = IOLockAlloc();
    if (!gNt01RotLock) return;
    for (uint32_t i = 1u; i <= 3u; ++i) {
        thread_t th = THREAD_NULL;
        if (kernel_thread_start(nt01RotWorker, reinterpret_cast<void *>(static_cast<uintptr_t>(i)), &th) == KERN_SUCCESS) {
            thread_deallocate(th);
            gNt01RotActiveWorkers += 1u;
        }
    }
}
static bool nt01CopyRotatedBgra(volatile void *dst,uint64_t dstLength,uint64_t dstStride,uint32_t physW,uint32_t physH,
                                const void *src,uint64_t srcLength,uint64_t srcStride,uint32_t logW,uint32_t logH,unsigned rot,
                                void *shadow,bool shadowValid,uint64_t *storedBytes) {
    if((rot!=1u && rot!=3u) || physW!=logH || physH!=logW || !physW || !physH ||
       dstStride<uint64_t(physW)*4 || srcStride<uint64_t(logW)*4 ||
       dstStride*(physH-1)+uint64_t(physW)*4>dstLength || srcStride*(logH-1)+uint64_t(logW)*4>srcLength)return false;
    uint32_t hx0=0u,hy0=0u,hx1=0u,hy1=0u;
    const bool hudOn=nt01HudRect(logW,logH,&hx0,&hy0,&hx1,&hy1);
    if(hudOn!=gNt01LastHudOn){shadowValid=false;gNt01LastHudOn=hudOn;}
    static int mtOff=-1;
    if(mtOff<0){unsigned v=1u;PE_parse_boot_argn("fb-rot-mt",&v,sizeof(v));mtOff=(v==0u)?1:0;}
    if(!mtOff && logH>=256u)nt01EnsureRotPool();
    uint64_t written=0ull;
    if(!mtOff && gNt01RotLock && gNt01RotActiveWorkers>0u && logH>=256u) {
        const uint32_t bands=gNt01RotActiveWorkers+1u;
        IOLockLock(gNt01RotLock);
        gNt01RotJob.dstBytes=static_cast<volatile uint8_t *>(dst);
        gNt01RotJob.dstStride=dstStride;
        gNt01RotJob.physW=physW;gNt01RotJob.physH=physH;
        gNt01RotJob.srcBytes=static_cast<const uint8_t *>(src);
        gNt01RotJob.srcStride=srcStride;
        gNt01RotJob.logW=logW;gNt01RotJob.logH=logH;
        gNt01RotJob.rot=rot;
        gNt01RotJob.shBytes=static_cast<uint8_t *>(shadow);
        gNt01RotJob.shStride=uint64_t(logW)*4ull;
        gNt01RotJob.shadowValid=shadowValid;
        gNt01RotJob.hudOn=hudOn;
        gNt01RotJob.hx0=hx0;gNt01RotJob.hy0=hy0;gNt01RotJob.hx1=hx1;gNt01RotJob.hy1=hy1;
        gNt01RotJob.bandCount=bands;
        for(uint32_t i=0u;i<4u;++i)gNt01RotJob.written[i]=0ull;
        const Nt01RotJob localJob=gNt01RotJob;
        gNt01RotDone=0u;
        gNt01RotGen+=1u;
        IOLockWakeup(gNt01RotLock,&gNt01RotGen,false);
        IOLockUnlock(gNt01RotLock);
        written=nt01CopyRotatedBgraBand(localJob,0u,bands);
        IOLockLock(gNt01RotLock);
        while(gNt01RotDone<gNt01RotActiveWorkers) {
            IOLockSleep(gNt01RotLock,&gNt01RotDone,THREAD_UNINT);
        }
        for(uint32_t i=1u;i<=gNt01RotActiveWorkers;++i)written+=gNt01RotJob.written[i];
        IOLockUnlock(gNt01RotLock);
    } else {
        Nt01RotJob job={
            static_cast<volatile uint8_t *>(dst),dstStride,physW,physH,
            static_cast<const uint8_t *>(src),srcStride,logW,logH,rot,
            static_cast<uint8_t *>(shadow),uint64_t(logW)*4ull,shadowValid,
            hudOn,hx0,hy0,hx1,hy1,1u,{0ull,0ull,0ull,0ull}
        };
        written=nt01CopyRotatedBgraBand(job,0u,1u);
    }
    if(hudOn){nt01_diag_overlay_render(dst,dstLength,dstStride,physW,physH,rot);__atomic_fetch_add(&nt01_diag_overlay_swap_gen,1u,__ATOMIC_RELEASE);}
    if(storedBytes)*storedBytes=written;
    return true;
}
static bool nt01CopyRotatedHalf(volatile void *dst,uint64_t dstLength,uint64_t dstStride,uint32_t physW,uint32_t physH,
                                const void *src,uint64_t srcLength,uint64_t srcStride,uint32_t logW,uint32_t logH,unsigned rot) {
    const uint8_t *table=halfTable();
    if(!table || (rot!=1u && rot!=3u) || physW!=logH || physH!=logW || !physW || !physH ||
       dstStride<uint64_t(physW)*4 || srcStride<uint64_t(logW)*8 ||
       dstStride*(physH-1)+uint64_t(physW)*4>dstLength || srcStride*(logH-1)+uint64_t(logW)*8>srcLength)return false;
    uint32_t hx0=0u,hy0=0u,hx1=0u,hy1=0u;
    const bool hudOn=nt01HudRect(logW,logH,&hx0,&hy0,&hx1,&hy1);
    const uint8_t *srcBytes=static_cast<const uint8_t *>(src);
    volatile uint8_t *dstBytes=static_cast<volatile uint8_t *>(dst);
    alignas(8) uint32_t tile[16][16];
    for(uint32_t by=0;by<logH;by+=16u) {
        const uint32_t th=(logH-by<16u)?(logH-by):16u;
        for(uint32_t bx=0;bx<logW;bx+=16u) {
            const uint32_t tw=(logW-bx<16u)?(logW-bx):16u;
            const bool tileHitsHud=hudOn && bx<hx1 && (bx+tw)>hx0 && by<hy1 && (by+th)>hy0;
            if(rot==1u) {
                for(uint32_t sy=0;sy<th;++sy) {
                    const uint64_t *inRow=reinterpret_cast<const uint64_t *>(srcBytes+srcStride*(by+sy))+bx;
                    const uint32_t col=th-1u-sy;
                    for(uint32_t sx=0;sx<tw;++sx) {
                        const uint64_t p=inRow[sx];
                        const uint32_t r=uint32_t(p)&0xffff,g=uint32_t(p>>16)&0xffff,b=uint32_t(p>>32)&0xffff;
                        const uint32_t rv=(r&0x8000)?0:table[r],gv=(g&0x8000)?0:table[g],bv=(b&0x8000)?0:table[b];
                        tile[sx][col]=0xff000000u|(rv<<16)|(gv<<8)|bv;
                    }
                }
                const uint32_t px0=physW-by-th;
                for(uint32_t sx=0;sx<tw;++sx) {
                    volatile uint32_t *outRow=reinterpret_cast<volatile uint32_t *>(dstBytes+dstStride*(bx+sx))+px0;
                    if(!tileHitsHud && ((reinterpret_cast<uintptr_t>(outRow) & 7u)==0u) && ((th & 1u)==0u)) {
                        volatile uint64_t *out64=reinterpret_cast<volatile uint64_t *>(reinterpret_cast<volatile void *>(outRow));
                        const uint64_t *in64=reinterpret_cast<const uint64_t *>(static_cast<const void *>(tile[sx]));
                        for(uint32_t i=0u;i<th/2u;++i)out64[i]=in64[i];
                    } else if(!tileHitsHud) {
                        for(uint32_t i=0;i<th;++i)outRow[i]=tile[sx][i];
                    } else {
                        const uint32_t lx=bx+sx;
                        for(uint32_t i=0;i<th;++i) {
                            const uint32_t ly=by+(th-1u-i);
                            if(lx>=hx0 && lx<hx1 && ly>=hy0 && ly<hy1)continue;
                            outRow[i]=tile[sx][i];
                        }
                    }
                }
            } else {
                for(uint32_t sy=0;sy<th;++sy) {
                    const uint64_t *inRow=reinterpret_cast<const uint64_t *>(srcBytes+srcStride*(by+sy))+bx;
                    for(uint32_t sx=0;sx<tw;++sx) {
                        const uint64_t p=inRow[sx];
                        const uint32_t r=uint32_t(p)&0xffff,g=uint32_t(p>>16)&0xffff,b=uint32_t(p>>32)&0xffff;
                        const uint32_t rv=(r&0x8000)?0:table[r],gv=(g&0x8000)?0:table[g],bv=(b&0x8000)?0:table[b];
                        tile[sx][sy]=0xff000000u|(rv<<16)|(gv<<8)|bv;
                    }
                }
                for(uint32_t sx=0;sx<tw;++sx) {
                    volatile uint32_t *outRow=reinterpret_cast<volatile uint32_t *>(dstBytes+dstStride*(physH-1u-(bx+sx)))+by;
                    if(!tileHitsHud && ((reinterpret_cast<uintptr_t>(outRow) & 7u)==0u) && ((th & 1u)==0u)) {
                        volatile uint64_t *out64=reinterpret_cast<volatile uint64_t *>(reinterpret_cast<volatile void *>(outRow));
                        const uint64_t *in64=reinterpret_cast<const uint64_t *>(static_cast<const void *>(tile[sx]));
                        for(uint32_t i=0u;i<th/2u;++i)out64[i]=in64[i];
                    } else if(!tileHitsHud) {
                        for(uint32_t sy=0;sy<th;++sy)outRow[sy]=tile[sx][sy];
                    } else {
                        const uint32_t lx=bx+sx;
                        for(uint32_t sy=0;sy<th;++sy) {
                            const uint32_t ly=by+sy;
                            if(lx>=hx0 && lx<hx1 && ly>=hy0 && ly<hy1)continue;
                            outRow[sy]=tile[sx][sy];
                        }
                    }
                }
            }
        }
    }
    if(hudOn){nt01_diag_overlay_render(dst,dstLength,dstStride,physW,physH,rot);__atomic_fetch_add(&nt01_diag_overlay_swap_gen,1u,__ATOMIC_RELEASE);}
    return true;
}
static int nt01BlitScaledRotated(volatile void *dst,uint64_t dstLength,uint64_t dstStride,uint32_t physW,uint32_t physH,
                                 const void *src,uint64_t srcLength,uint64_t srcStride,
                                 const uint32_t srcRect[4],const uint32_t dstRect[4],
                                 int isHalf,const uint8_t *table,uint32_t bgColor,unsigned rot) {
    if((rot!=1u && rot!=3u) || !physW || !physH || dstStride<uint64_t(physW)*4 ||
       dstStride*(physH-1)+uint64_t(physW)*4>dstLength)return 0;
    const uint32_t logW=physH,logH=physW;
    if(dstRect[0]>logW || dstRect[2]>logW-dstRect[0] || dstRect[1]>logH || dstRect[3]>logH-dstRect[1])return 0;
    if(isHalf && !table)return 0;
    if(!native_legacy_fill_pixels(dst,dstLength,dstStride,physW,physH,bgColor))return 0;
    if(!dstRect[2] || !dstRect[3] || !srcRect[2] || !srcRect[3])return 1;
    const uint8_t *srcBytes=static_cast<const uint8_t *>(src);
    volatile uint8_t *dstBytes=static_cast<volatile uint8_t *>(dst);
    const uint64_t bpp=isHalf?8ull:4ull;
    for(uint32_t dy=0;dy<dstRect[3];++dy) {
        const uint32_t sy=srcRect[1]+uint32_t((uint64_t(dy)*srcRect[3])/dstRect[3]);
        const uint64_t rowOff=srcStride*sy;
        if(rowOff+uint64_t(srcRect[0]+srcRect[2])*bpp>srcLength)return 0;
        const uint32_t ly=dstRect[1]+dy;
        for(uint32_t dx=0;dx<dstRect[2];++dx) {
            const uint32_t sx=srcRect[0]+uint32_t((uint64_t(dx)*srcRect[2])/dstRect[2]);
            const uint32_t lx=dstRect[0]+dx;
            uint32_t pxVal=0;
            if(isHalf) {
                uint64_t p=0;memcpy(&p,srcBytes+rowOff+uint64_t(sx)*8ull,8);
                const uint32_t r=uint32_t(p)&0xffff,g=uint32_t(p>>16)&0xffff,b=uint32_t(p>>32)&0xffff;
                const uint32_t rv=(r&0x8000)?0:table[r],gv=(g&0x8000)?0:table[g],bv=(b&0x8000)?0:table[b];
                pxVal=0xff000000u|(rv<<16)|(gv<<8)|bv;
            } else {
                memcpy(&pxVal,srcBytes+rowOff+uint64_t(sx)*4ull,4);
            }
            const uint32_t px=(rot==1u)?(physW-1u-ly):ly;
            const uint32_t py=(rot==1u)?lx:(physH-1u-lx);
            *reinterpret_cast<volatile uint32_t *>(dstBytes+dstStride*py+uint64_t(px)*4ull)=pxVal;
        }
    }
    if(nt01_diag_overlay_enabled)nt01_diag_overlay_render(dst,dstLength,dstStride,physW,physH,rot);
    return 1;
}
#if defined(NATIVE_LEGACY_MACOS) && NATIVE_LEGACY_MACOS
// macOS: the family's swap-info sender (swap_info_notify_dispatch_gated, bound by the build) and this kernel's own async result'''

    replace_once(
        '#if defined(NATIVE_LEGACY_MACOS) && NATIVE_LEGACY_MACOS\n'
        '// macOS: the family\'s swap-info sender (swap_info_notify_dispatch_gated, bound by the build) and this kernel\'s own async result',
        rot_helpers,
        'inject rotation helpers',
    )

    replace_once(
        '        if(valid) {\n'
        '            installBootDimensions((uint32_t)video.v_width,(uint32_t)video.v_height);\n'
        '            uint32_t width=0,height=0;getDisplayDimensions(&width,&height);\n'
        '            valid=width==video.v_width && height==video.v_height;',
        '        if(valid) {\n'
        '            const unsigned rot=nt01FbRotate();\n'
        '            const bool rotSwapped=(rot==1u || rot==3u);\n'
        '            const uint32_t logW=uint32_t(rotSwapped?video.v_height:video.v_width);\n'
        '            const uint32_t logH=uint32_t(rotSwapped?video.v_width:video.v_height);\n'
        '            installBootDimensions(logW,logH);\n'
        '            uint32_t width=0,height=0;getDisplayDimensions(&width,&height);\n'
        '            valid=width==logW && height==logH;',
        'startHardware logical dims',
    )

    replace_once(
        '            if(PE_current_console(&blank) || blank.v_baseAddr!=bootMapping->getPhysicalAddress() ||\n'
        '               blank.v_width!=bw || blank.v_height!=bh || blank.v_depth!=32 || blank.v_rotate ||\n'
        '               !native_legacy_surface_bounds(bw,bh,blank.v_rowBytes,bootMapping->getLength(),bootMapping->getLength())) {\n'
        '                native_legacy_transfer_observed(kIOReturnNotReady,request,0);return;\n'
        '            }\n'
        '            if(snapshotPin.deferFallbackKickIfActive())return;\n'
        '            if(!native_legacy_prepare_scanout()) {native_legacy_transfer_observed(kIOReturnNotReady,request,0);return;}\n'
        '            directToBoot();\n'
        '            noteScanTaken(request,&scanBlank);\n'
        '            if(!native_legacy_fill_pixels(reinterpret_cast<volatile void *>(bootMapping->getVirtualAddress()),\n'
        '                bootMapping->getLength(),blank.v_rowBytes,bw,bh,0xff000000U)) {',
        '            const unsigned brot=nt01FbRotate();\n'
        '            const bool brotSwapped=(brot==1u || brot==3u);\n'
        '            if(PE_current_console(&blank) || blank.v_baseAddr!=bootMapping->getPhysicalAddress() ||\n'
        '               (brotSwapped?blank.v_height:blank.v_width)!=bw || (brotSwapped?blank.v_width:blank.v_height)!=bh ||\n'
        '               blank.v_depth!=32 || blank.v_rotate ||\n'
        '               !native_legacy_surface_bounds(uint32_t(blank.v_width),uint32_t(blank.v_height),blank.v_rowBytes,bootMapping->getLength(),bootMapping->getLength())) {\n'
        '                native_legacy_transfer_observed(kIOReturnNotReady,request,0);return;\n'
        '            }\n'
        '            if(snapshotPin.deferFallbackKickIfActive())return;\n'
        '            if(!native_legacy_prepare_scanout()) {native_legacy_transfer_observed(kIOReturnNotReady,request,0);return;}\n'
        '            directToBoot();\n'
        '            noteScanTaken(request,&scanBlank);\n'
        '            shadowValid=false;\n'
        '            if(!native_legacy_fill_pixels(reinterpret_cast<volatile void *>(bootMapping->getVirtualAddress()),\n'
        '                bootMapping->getLength(),blank.v_rowBytes,uint32_t(blank.v_width),uint32_t(blank.v_height),0xff000000U)) {',
        'kickOnce blank swap',
    )

    replace_once(
        '           PE_current_console(&video) || video.v_baseAddr!=bootMapping->getPhysicalAddress() ||\n'
        '           video.v_width!=width || video.v_height!=height || video.v_depth!=32 || video.v_rotate ||\n'
        '           !native_legacy_surface_bounds(width,height,video.v_rowBytes,bootMapping->getLength(),bootMapping->getLength())) {',
        '           PE_current_console(&video) || video.v_baseAddr!=bootMapping->getPhysicalAddress() ||\n'
        '           ((nt01FbRotate()==1u || nt01FbRotate()==3u)?video.v_height:video.v_width)!=width ||\n'
        '           ((nt01FbRotate()==1u || nt01FbRotate()==3u)?video.v_width:video.v_height)!=height ||\n'
        '           video.v_depth!=32 || video.v_rotate ||\n'
        '           !native_legacy_surface_bounds(uint32_t(video.v_width),uint32_t(video.v_height),video.v_rowBytes,bootMapping->getLength(),bootMapping->getLength())) {',
        'kickOnce normal dims',
    )

    replace_once(
        '        const bool nativeFull=native_legacy_is_full_rect(srcRect,width,height) &&\n'
        '            native_legacy_is_full_rect(dstRect,width,height) && surfW>=width && surfH>=height;',
        '        const unsigned rot=nt01FbRotate();\n'
        '        const bool rotSwapped=(rot==1u || rot==3u);\n'
        '        const bool nativeFull=native_legacy_is_full_rect(srcRect,width,height) &&\n'
        '            native_legacy_is_full_rect(dstRect,width,height) && surfW>=width && surfH>=height;',
        'kickOnce rot flags',
    )

    replace_once(
        '        if(nativeFull && directOn && !half && !gpuBypass && latchRequest)stat(5);',
        '        if(nativeFull && directOn && !rotSwapped && !half && !gpuBypass && latchRequest)stat(5);',
        'kickOnce directOn stat',
    )
    replace_once(
        '        if(nativeFull && directOn && !half && !gpuBypass && !latchRequest) {',
        '        if(nativeFull && directOn && !rotSwapped && !half && !gpuBypass && !latchRequest) {',
        'kickOnce directOn flip',
    )
    replace_once(
        '        if(mode<2 || !&native_ufs_dpu_map || !&native_ufs_dpu_state || !(native_ufs_dpu_state>>31) || !primary) {\n'
        '            publishOneLayer();removeProperty("IOMFBDisableFlip");return;\n'
        '        }',
        '        if(mode<2 || !&native_ufs_dpu_map || !&native_ufs_dpu_state || !(native_ufs_dpu_state>>31) || !primary) {\n'
        '            if(nt01FbRotate()!=0u && !fenceTimer) {\n'
        '                if(IOWorkLoop *rloop=getWorkLoop()) {\n'
        '                    fenceTimer=IOTimerEventSource::timerEventSource(this,&NativeLegacyDisplay::fenceFired);\n'
        '                    if(fenceTimer && rloop->addEventSource(fenceTimer)!=kIOReturnSuccess)OSSafeReleaseNULL(fenceTimer);\n'
        '                }\n'
        '            }\n'
        '            publishOneLayer();removeProperty("IOMFBDisableFlip");return;\n'
        '        }',
        'startDirect rotated fenceTimer',
    )

    replace_once(
        '        if(!nativeFull && directOn && fenceTimer && !latchRequest) {',
        '        if(((!nativeFull && directOn && !rotSwapped) || (rotSwapped && !gpuBypass && nt01RotFenceReady())) && fenceTimer && !latchRequest) {',
        'kickOnce directOn partial',
    )
    replace_once(
        '        if(nativeFull && !gpuBypass && native_legacy_gpu_offer(this,memory,sourceStride,width,height,half?halfOfferFormat():NGP_BGRX8888)) {',
        '        if(nativeFull && !rotSwapped && !gpuBypass && native_legacy_gpu_offer(this,memory,sourceStride,width,height,half?halfOfferFormat():NGP_BGRX8888)) {',
        'kickOnce gpu_offer gate',
    )

    replace_once(
        '            const int blitted=native_legacy_blit_scaled(\n'
        '                reinterpret_cast<volatile void *>(bootMapping->getVirtualAddress()),\n'
        '                bootMapping->getLength(),video.v_rowBytes,width,height,\n'
        '                reinterpret_cast<const void *>(source->getVirtualAddress()),source->getLength(),sourceStride,\n'
        '                srcRect,dstRect,half?1:0,half?halfTable():nullptr,0xff000000U);',
        '            const int blitted=rotSwapped\n'
        '                ? nt01BlitScaledRotated(\n'
        '                    reinterpret_cast<volatile void *>(bootMapping->getVirtualAddress()),\n'
        '                    bootMapping->getLength(),video.v_rowBytes,uint32_t(video.v_width),uint32_t(video.v_height),\n'
        '                    reinterpret_cast<const void *>(source->getVirtualAddress()),source->getLength(),sourceStride,\n'
        '                    srcRect,dstRect,half?1:0,half?halfTable():nullptr,0xff000000U,rot)\n'
        '                : native_legacy_blit_scaled(\n'
        '                    reinterpret_cast<volatile void *>(bootMapping->getVirtualAddress()),\n'
        '                    bootMapping->getLength(),video.v_rowBytes,width,height,\n'
        '                    reinterpret_cast<const void *>(source->getVirtualAddress()),source->getLength(),sourceStride,\n'
        '                    srcRect,dstRect,half?1:0,half?halfTable():nullptr,0xff000000U);',
        'kickOnce scaled blit',
    )

    replace_once(
        '            if(!convertHalfRows(reinterpret_cast<volatile void *>(bootMapping->getVirtualAddress()),bootMapping->getLength(),video.v_rowBytes,\n'
        '                reinterpret_cast<const void *>(source->getVirtualAddress()),source->getLength(),sourceStride,width,height)) {',
        '            const bool halfOk=rotSwapped\n'
        '                ? nt01CopyRotatedHalf(reinterpret_cast<volatile void *>(bootMapping->getVirtualAddress()),bootMapping->getLength(),video.v_rowBytes,\n'
        '                    uint32_t(video.v_width),uint32_t(video.v_height),\n'
        '                    reinterpret_cast<const void *>(source->getVirtualAddress()),source->getLength(),sourceStride,width,height,rot)\n'
        '                : convertHalfRows(reinterpret_cast<volatile void *>(bootMapping->getVirtualAddress()),bootMapping->getLength(),video.v_rowBytes,\n'
        '                    reinterpret_cast<const void *>(source->getVirtualAddress()),source->getLength(),sourceStride,width,height);\n'
        '            if(!halfOk) {',
        'kickOnce half copy',
    )

    replace_once(
        '        if(!native_legacy_copy_layout(reinterpret_cast<volatile void *>(bootMapping->getVirtualAddress()),\n'
        '            bootMapping->getLength(),video.v_rowBytes,reinterpret_cast<const void *>(source->getVirtualAddress()),\n'
        '            source->getLength(),sourceStride,width,height)) {\n'
        '            OSSafeReleaseNULL(source);native_legacy_transfer_observed(kIOReturnBadArgument,request,0);return;\n'
        '        }\n'
        '        if(!native_legacy_prepare_scanout()) {\n'
        '            OSSafeReleaseNULL(source);native_legacy_transfer_observed(kIOReturnNotReady,request,0);return;\n'
        '        }\n'
        '        uint64_t copyStart;__asm__ volatile("isb\\n\\tmrs %0, cntpct_el0":"=r"(copyStart));\n'
        '        uint64_t stored=UINT64_MAX;',
        '        if(rotSwapped) {\n'
        '            if(!native_legacy_prepare_scanout()) {\n'
        '                OSSafeReleaseNULL(source);native_legacy_transfer_observed(kIOReturnNotReady,request,0);return;\n'
        '            }\n'
        '            static int rotDiffOff=-1;\n'
        '            if(rotDiffOff<0){unsigned v=1u;PE_parse_boot_argn("fb-rot-diff",&v,sizeof(v));rotDiffOff=(v==0u)?1:0;}\n'
        '            const uint64_t need=uint64_t(width)*height*4ull;\n'
        '            if(!rotDiffOff && !shadow && need<=(64ull<<20)) {\n'
        '                shadow=IOMallocAligned(static_cast<vm_size_t>(need),16384);\n'
        '                if(shadow){shadowBytes=need;shadowValid=false;}\n'
        '            }\n'
        '            void *useShadow=(!rotDiffOff && shadow && shadowBytes>=need)?shadow:nullptr;\n'
        '            uint64_t rotStored=length;\n'
        '            uint64_t copyStart;__asm__ volatile("isb\\n\\tmrs %0, cntpct_el0":"=r"(copyStart));\n'
        '            if(!nt01CopyRotatedBgra(reinterpret_cast<volatile void *>(bootMapping->getVirtualAddress()),\n'
        '                bootMapping->getLength(),video.v_rowBytes,uint32_t(video.v_width),uint32_t(video.v_height),\n'
        '                reinterpret_cast<const void *>(source->getVirtualAddress()),source->getLength(),sourceStride,width,height,rot,\n'
        '                useShadow,shadowValid,&rotStored)) {\n'
        '                OSSafeReleaseNULL(source);native_legacy_transfer_observed(kIOReturnBadArgument,request,0);return;\n'
        '            }\n'
        '            __asm__ volatile("dsb sy" ::: "memory");\n'
        '            nt01_backlight_on_frame_presented();\n'
        '            {uint64_t copyEnd;__asm__ volatile("isb\\n\\tmrs %0, cntpct_el0":"=r"(copyEnd));native_legacy_copy_timing_observed(copyEnd-copyStart,rotStored);}\n'
        '            __atomic_store_n(&nt01_copy_kb_last,static_cast<uint32_t>(rotStored>>10),__ATOMIC_RELEASE);\n'
        '            __atomic_store_n(&nt01_copy_fmt_last,8u,__ATOMIC_RELEASE);\n'
        '            if(rotStored>0ull)nt01_interaction_hint(mach_absolute_time());\n'
        '            shadowValid=(useShadow!=nullptr);OSSafeReleaseNULL(source);transferred=true;countFormat(8);obsPath(4);\n'
        '            native_legacy_transfer_observed(kIOReturnSuccess,request,length);\n'
        '            finishTransfer(request,false,mach_absolute_time());\n'
        '            return;\n'
        '        }\n'
        '        if(!native_legacy_copy_layout(reinterpret_cast<volatile void *>(bootMapping->getVirtualAddress()),\n'
        '            bootMapping->getLength(),video.v_rowBytes,reinterpret_cast<const void *>(source->getVirtualAddress()),\n'
        '            source->getLength(),sourceStride,width,height)) {\n'
        '            OSSafeReleaseNULL(source);native_legacy_transfer_observed(kIOReturnBadArgument,request,0);return;\n'
        '        }\n'
        '        if(!native_legacy_prepare_scanout()) {\n'
        '            OSSafeReleaseNULL(source);native_legacy_transfer_observed(kIOReturnNotReady,request,0);return;\n'
        '        }\n'
        '        uint64_t copyStart;__asm__ volatile("isb\\n\\tmrs %0, cntpct_el0":"=r"(copyStart));\n'
        '        uint64_t stored=UINT64_MAX;',
        'kickOnce full bgra rotated',
    )

    replace_once(
        '            __asm__ volatile("dsb sy" ::: "memory");\n'
        '            {uint64_t copyEnd;__asm__ volatile("isb\\n\\tmrs %0, cntpct_el0":"=r"(copyEnd));native_legacy_copy_timing_observed(copyEnd-copyStart,length);}\n'
        '            shadowValid=false;OSSafeReleaseNULL(source);transferred=true;countFormat(half?9:8);obsPath(half?5:4);',
        '            __asm__ volatile("dsb sy" ::: "memory");\n'
        '            if(rotSwapped)nt01_backlight_on_frame_presented();\n'
        '            {uint64_t copyEnd;__asm__ volatile("isb\\n\\tmrs %0, cntpct_el0":"=r"(copyEnd));native_legacy_copy_timing_observed(copyEnd-copyStart,length);}\n'
        '            __atomic_store_n(&nt01_copy_kb_last,static_cast<uint32_t>(length>>10),__ATOMIC_RELEASE);\n'
        '            __atomic_store_n(&nt01_copy_fmt_last,half?9u:10u,__ATOMIC_RELEASE);\n'
        '            shadowValid=false;OSSafeReleaseNULL(source);transferred=true;countFormat(half?9:8);obsPath(half?5:4);',
        'kickOnce scaled backlight wake',
    )

    replace_once(
        '            __asm__ volatile("dsb sy" ::: "memory");\n'
        '            {uint64_t copyEnd;__asm__ volatile("isb\\n\\tmrs %0, cntpct_el0":"=r"(copyEnd));native_legacy_copy_timing_observed(copyEnd-copyStart,length);}\n'
        '            shadowValid=false;OSSafeReleaseNULL(source);transferred=true;countFormat(9);',
        '            __asm__ volatile("dsb sy" ::: "memory");\n'
        '            if(rotSwapped)nt01_backlight_on_frame_presented();\n'
        '            {uint64_t copyEnd;__asm__ volatile("isb\\n\\tmrs %0, cntpct_el0":"=r"(copyEnd));native_legacy_copy_timing_observed(copyEnd-copyStart,length);}\n'
        '            __atomic_store_n(&nt01_copy_kb_last,static_cast<uint32_t>(length>>10),__ATOMIC_RELEASE);\n'
        '            __atomic_store_n(&nt01_copy_fmt_last,9u,__ATOMIC_RELEASE);\n'
        '            shadowValid=false;OSSafeReleaseNULL(source);transferred=true;countFormat(9);',
        'kickOnce half backlight wake',
    )

    replace_once(
        '        IOMemoryMap *mapping=provider->mapDeviceMemoryWithIndex(0,kIOMapInhibitCache);',
        '        unsigned fbWc=1u;PE_parse_boot_argn("fb-wc",&fbWc,sizeof(fbWc));\n'
        '        IOMemoryMap *mapping=provider->mapDeviceMemoryWithIndex(0,fbWc?kIOMapWriteCombineCache:kIOMapInhibitCache);\n'
        '        if(!mapping && fbWc)mapping=provider->mapDeviceMemoryWithIndex(0,kIOMapInhibitCache);\n'
        '        if(mapping && mapping->getVirtualAddress())__atomic_store_n(&nt01_gop_par_attr,nt01ProbeParAttr(static_cast<uintptr_t>(mapping->getVirtualAddress())),__ATOMIC_RELEASE);',
        'startHardware GOP write-combine',
    )

    replace_once(
        '        flush_dcache64((addr64_t)source->getVirtualAddress(),(unsigned)source->getLength(),false);',
        '        static int skipFlush=-1;\n'
        '        if(skipFlush<0){unsigned v=0u;PE_parse_boot_argn("fb-skip-flush",&v,sizeof(v));skipFlush=(v==1u)?1:0;}\n'
        '        if(!skipFlush) {\n'
        '            uint64_t flStart,flEnd;\n'
        '            __asm__ volatile("isb\\n\\tmrs %0, cntpct_el0":"=r"(flStart));\n'
        '            flush_dcache64((addr64_t)source->getVirtualAddress(),(unsigned)source->getLength(),false);\n'
        '            __asm__ volatile("isb\\n\\tmrs %0, cntpct_el0":"=r"(flEnd));\n'
        '            __atomic_store_n(&nt01_flush_last_ticks,flEnd-flStart,__ATOMIC_RELEASE);\n'
        '        } else {\n'
        '            __atomic_store_n(&nt01_flush_last_ticks,0ull,__ATOMIC_RELEASE);\n'
        '        }',
        'kickOnce flush_dcache64 timing',
    )

    replace_once(
        '        IOMemoryMap *source=memory->map(kIOMapAnywhere|kIOMapReadOnly|kIOMapCopybackCache);',
        '        IOMemoryMap *source=nt01MapSourceCopyback(memory,allocation);',
        'kickOnce cached copyback surface map',
    )

    replace_once(
        '        if(!surface->metaCast("IOSurface"))return;',
        '        if(!surface->metaCast("IOSurface"))return;\n'
        '        if(__atomic_load_n(&gNt01UserSleep,__ATOMIC_ACQUIRE)!=0u) {\n'
        '            native_legacy_transfer_observed(kIOReturnSuccess,request,0);\n'
        '            transferred=true;finishTransfer(request,false,mach_absolute_time());return;\n'
        '        }',
        'kickOnce drop swap during user sleep',
    )

    sleep_reason_old = (
        '            else if(reason==0){const bool wasBlanked=gPanelBlanked;gPanelBlanked=false;'
        '__atomic_store_n(&native_legacy_panel_off,0u,__ATOMIC_RELEASE);'
        'if(wasBlanked && &sheng_display_standby_notify)sheng_display_standby_notify(false);}'
    )
    sleep_reason_new = (
        '            else if(reason==0 && !__atomic_load_n(&gNt01UserSleep,__ATOMIC_ACQUIRE)){'
        'const bool wasBlanked=gPanelBlanked;gPanelBlanked=false;'
        '__atomic_store_n(&native_legacy_panel_off,0u,__ATOMIC_RELEASE);'
        'if(wasBlanked && &sheng_display_standby_notify)sheng_display_standby_notify(false);}'
    )
    require(text.count(sleep_reason_old) == 2,
            f'stage_legacy_display_source anchor mismatch (validateSwap user-sleep guard): count={text.count(sleep_reason_old)}')
    text = text.replace(sleep_reason_old, sleep_reason_new)

    replace_once(
        '    void announcePoweredByFirmware() {\n'
        '        OriginalLegacyStateRequest request={1,0,0,1,1,{}};\n'
        '        applyStateRequest(&request,false);\n'
        '    }',
        '    void announcePoweredByFirmware() {\n'
        '        OriginalLegacyStateRequest request={1,0,0,1,1,{}};\n'
        '        applyStateRequest(&request,false);\n'
        '    }\n'
        '    static IOReturn nt01SetDisplaySleepAction(OSObject *owner,void *arg0,void *,void *,void *) {\n'
        '        auto *self=static_cast<NativeLegacyDisplay *>(owner);\n'
        '        if(!self)return kIOReturnBadArgument;\n'
        '        const bool sleep=(arg0!=nullptr);\n'
        '        if(sleep) {\n'
        '            __atomic_store_n(&gNt01UserSleep,1u,__ATOMIC_RELEASE);\n'
        '            gPanelBlanked=true;\n'
        '            __atomic_store_n(&native_legacy_panel_off,1u,__ATOMIC_RELEASE);\n'
        '            if(&sheng_display_standby_notify)sheng_display_standby_notify(true);\n'
        '            PE_Video blank={};\n'
        '            if(self->bootMapping && !PE_current_console(&blank) &&\n'
        '               blank.v_baseAddr==self->bootMapping->getPhysicalAddress() &&\n'
        '               blank.v_width && blank.v_height && blank.v_depth==32 &&\n'
        '               native_legacy_surface_bounds(uint32_t(blank.v_width),uint32_t(blank.v_height),\n'
        '                   blank.v_rowBytes,self->bootMapping->getLength(),self->bootMapping->getLength())) {\n'
        '                (void)native_legacy_fill_pixels(\n'
        '                    reinterpret_cast<volatile void *>(self->bootMapping->getVirtualAddress()),\n'
        '                    self->bootMapping->getLength(),blank.v_rowBytes,\n'
        '                    uint32_t(blank.v_width),uint32_t(blank.v_height),0xff000000U);\n'
        '                __asm__ volatile("dsb sy" ::: "memory");\n'
        '            }\n'
        '            self->shadowValid=false;\n'
        '            nt01MapCacheClear();\n'
        '            OriginalLegacyStateRequest st={0,0,0,0,1,{}};\n'
        '            return self->applyStateRequest(&st,false);\n'
        '        }\n'
        '        __atomic_store_n(&gNt01UserSleep,0u,__ATOMIC_RELEASE);\n'
        '        gPanelBlanked=false;\n'
        '        self->shadowValid=false;\n'
        '        __atomic_store_n(&native_legacy_panel_off,0u,__ATOMIC_RELEASE);\n'
        '        OriginalLegacyStateRequest st={0,1,0,1,1,{}};\n'
        '        const IOReturn rc=self->applyStateRequest(&st,false);\n'
        '        if(&sheng_display_standby_notify)sheng_display_standby_notify(false);\n'
        '        return rc;\n'
        '    }\n'
        '    IOReturn nt01SetDisplaySleep(bool sleep) {\n'
        '        if(!logicalPM || !bootMapping)return kIOReturnNotReady;\n'
        '        IOWorkLoop *loop=getWorkLoop();\n'
        '        if(!loop)return kIOReturnNotReady;\n'
        '        return loop->runAction(&NativeLegacyDisplay::nt01SetDisplaySleepAction,this,\n'
        '                               reinterpret_cast<void *>(sleep?1ul:0ul));\n'
        '    }',
        'NativeLegacyDisplay nt01SetDisplaySleep',
    )

    replace_once(
        'extern "C" void native_legacy_gpu_complete(void *display,int status) {if(display)static_cast<NativeLegacyDisplay *>(display)->gpuComplete(status);}',
        'extern "C" void native_legacy_gpu_complete(void *display,int status) {if(display)static_cast<NativeLegacyDisplay *>(display)->gpuComplete(status);}\n'
        'extern "C" IOReturn nt01_legacy_display_set_sleep(IOService *display,bool sleep) {return display?static_cast<NativeLegacyDisplay *>(display)->nt01SetDisplaySleep(sleep):kIOReturnBadArgument;}',
        'export nt01_legacy_display_set_sleep',
    )

    dst.parent.mkdir(parents=True, exist_ok=True)
    dst.write_text(text, encoding='utf-8')


def main() -> int:
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument('--pagesize', default=os.environ.get('UNIXNU_PAGE_SIZE') or '16384')
    cli_args, _ = parser.parse_known_args()
    page_size = int(cli_args.pagesize)
    require(page_size in (4096, 16384), f'Unsupported --pagesize {page_size}')

    build = os.environ.get('UNIXNU_IPSW_BUILD') or '26C5035r'
    macos = os.environ.get('UNIXNU_XNU_TARGET') == 'macosx'
    require(ARCH == 'arm64e' and IOS_VERSION.split('.')[0] == '27' and macos and build == '26C5035r',
            'NT01 driver builder targets arm64e macOS 27.3 (26C5035r) only.')

    OUT.mkdir(parents=True, exist_ok=True)
    abi_path = FIXTURES / f'legacy-display-{build}.json'
    abi = json.loads(abi_path.read_text(encoding='utf-8'))
    hid_abi_path = FIXTURES / f'hid-device-{build}.json'
    xhci_abi_path = FIXTURES / f'usb-xhci-{build}.json'
    hid_abi = json.loads(hid_abi_path.read_text(encoding='utf-8'))
    xhci_abi = json.loads(xhci_abi_path.read_text(encoding='utf-8'))
    require(hid_abi['kernelcache_sha256'] == abi['kernelcache_sha256'], 'HID fixture kernelcache mismatch')
    require(xhci_abi['kernelcache_sha256'] == abi['kernelcache_sha256'], 'XHCI fixture kernelcache mismatch')
    require(len(hid_abi['slots']) == 334 and int(hid_abi['instance_size'], 16) == 0xd0, 'IOHIDDevice fixture mismatch')
    require(len(xhci_abi['slots']) == 427 and int(xhci_abi['instance_size'], 16) == 0xf88, 'AppleUSBXHCI fixture mismatch')
    base_slots = abi.get('base_slots', 168)
    slide = int(abi['collection_slide'], 16)
    slots = [(int(t, 16), int(d, 16)) for t, d in abi['slots']]
    d_off, r_off, n_off = abi['display'], abi['request'], abi.get('notify', {})
    prototypes = abi['prototypes']
    by_slot = {slot: name for name, slot in abi['methods'].items()}
    pure_target = int(abi['pure_target'], 16)
    pure = {i for i, (t, _) in enumerate(slots) if t == pure_target}

    renames = []
    for base, (name, suffix) in abi['names'].items():
        mangled = f'_ZN25IOMobileFramebufferLegacy{len(name)}{name}{suffix}'
        slot = abi['methods'].get(base) or int(base[len('opaque'):])
        require(discriminator(mangled) == slots[slot][1], f'Name {name} discriminator mismatch on slot {slot}')
        renames.append(f'#define {base} {name}\n')
    leaves = ' '.join(f'LEAF({i})' for i in abi['leaves'])
    prot_def = '#define NATIVE_LEGACY_PROTECTION_BITS 1\n' if 'protectionBits' in abi['methods'] else ''
    macos_consts = (
        '#define NATIVE_LEGACY_MACOS 1\n'
        f"static constexpr unsigned kLegacyCurrentSwap={d_off['current']};\n"
        f"static constexpr unsigned kRequestDropReasons={r_off.get('drop_reasons', 0)},"
        f"kRequestSwapInfoA={r_off.get('swap_info_a', 0)},kRequestSwapInfoB={r_off.get('swap_info_b', 0)};\n"
        f"static constexpr unsigned kLegacySwapInfoTime={d_off.get('swap_info_time', 0)},"
        f"kLegacySwapInfoHeld={d_off.get('swap_info_held', 0)};\n"
        f"static constexpr unsigned kNotifyAsyncReference={n_off.get('async_reference', 0)},"
        f"kNotifyMask={n_off.get('mask', 0)},kNotifyLastTime={n_off.get('last_time', 0)};\n"
    )
    header = f'''// SPDX-License-Identifier: BSD-2-Clause-Patent
// Generated by build-nt01-drivers-27.py from {abi_path.name}.
#pragma once
#include <IOKit/IOService.h>
#include <libkern/libkern.h>
extern "C" OSObject *native_legacy_default_surface_create(OSObject *,uint32_t,uint32_t);
struct OriginalLegacySwapRequest;
struct OriginalLegacyStateRequest {{uint32_t skipRequested,requested,skipPowered,powered;uint8_t changed;uint8_t pad[11];}};
static constexpr unsigned kLegacyVsyncClients={d_off['vsync_clients']};
static constexpr unsigned kRequestRect0={r_off['rect0']},kRequestRect1={r_off['rect1']},kRequestMasks={r_off['masks']},kRequestOptions={r_off['options']},kRequestDims={r_off['dims']},kRequestSurfaces={r_off['surfaces']},kRequestNext={r_off['next']};
#define NATIVE_LEGACY_LEAVES(LEAF) {leaves}
#define NATIVE_LEGACY_DEFAULT_SURFACE 1
#define NATIVE_LEGACY_CANCEL_SWAPS 1
{prot_def}{macos_consts}static constexpr unsigned kLegacyDefaultSurface={d_off['default_surface']};
{''.join(renames)}class IOMobileFramebufferLegacy : public IOService {{
 OSDeclareAbstractStructors(IOMobileFramebufferLegacy)
 unsigned char originalPrivate[{abi['instance_size']}-sizeof(IOService)];
public:
 bool installDefaultSurface(uint32_t width,uint32_t height) {{
  auto self=reinterpret_cast<unsigned char *>(this);
  OSObject *root=nullptr,*surface=nullptr;
  memcpy(&surface,self+kLegacyDefaultSurface,sizeof(surface));
  if(surface)return true;
  memcpy(&root,self+{d_off['surface_root']},sizeof(root));
  if(!root)return false;
  surface=native_legacy_default_surface_create(root,width,height);
  if(!surface)return false;
  memcpy(self+kLegacyDefaultSurface,&surface,sizeof(surface));
  return true;
 }}
 void installBootDimensions(uint32_t width,uint32_t height) {{
  memcpy(reinterpret_cast<unsigned char *>(this)+{d_off['width']},&width,4);
  memcpy(reinterpret_cast<unsigned char *>(this)+{d_off['height']},&height,4);
 }}
 const OriginalLegacySwapRequest *pendingSwapRequest() const {{
  const OriginalLegacySwapRequest *request=nullptr;
  memcpy(&request,reinterpret_cast<const unsigned char *>(this)+{d_off['head']},sizeof(request));
  return request;
 }}
 const OriginalLegacySwapRequest *queuedAfter(const OriginalLegacySwapRequest *request) const {{
  if(!request)return nullptr;
  const OriginalLegacySwapRequest *next=nullptr;
  memcpy(&next,reinterpret_cast<const unsigned char *>(request)+kRequestNext,sizeof(next));
  return next;
 }}
 bool activateOnlyPendingSwap(const OriginalLegacySwapRequest *request) {{
  auto self=reinterpret_cast<unsigned char *>(this);
  auto bytes=reinterpret_cast<const unsigned char *>(request);
  const void *current=nullptr,*head=nullptr,*tail=nullptr,*next=nullptr,*previous=nullptr;
  memcpy(&current,self+{d_off['current']},8);
  memcpy(&head,self+{d_off['head']},8);
  memcpy(&tail,self+{d_off['tail']},8);
  if(!request || current || head!=request)return false;
  memcpy(&next,bytes+{r_off['next']},8);
  memcpy(&previous,bytes+{r_off['prev']},8);
  if(previous!=self+{d_off['head']})return false;
  if(next) {{
   const void *link=self+{d_off['head']};
   memcpy(const_cast<unsigned char *>(reinterpret_cast<const unsigned char *>(next))+{r_off['prev']},&link,8);
  }} else if(tail!=bytes+{r_off['next']})return false;
  memcpy(self+{d_off['current']},&request,8);
  if(next) memcpy(self+{d_off['head']},&next,8);
  else {{const void *empty=nullptr,*emptyTail=self+{d_off['head']};memcpy(self+{d_off['head']},&empty,8);memcpy(self+{d_off['tail']},&emptyTail,8);}}
  return true;
 }}
 void free() override;
 bool init(OSDictionary *properties=nullptr) override;
 IOReturn setProperties(OSObject *) override;
 void systemWillShutdown(IOOptionBits) override;
 IOService *probe(IOService *,SInt32 *) override;
 bool start(IOService *) override;
 void stop(IOService *) override;
 IOWorkLoop *getWorkLoop() const override;
 IOReturn newUserClient(task_t,void *,UInt32,IOUserClient **) override;
 IOReturn setPowerState(unsigned long,IOService *) override;
'''
    for i in range(base_slots, len(slots)):
        if i in by_slot:
            header += f' virtual {prototypes[by_slot[i]]};\n'
        elif i in pure:
            header += f' virtual __attribute__((noreturn)) void opaque{i}()=0;\n'
        else:
            header += f' virtual __attribute__((deprecated("Unclassified ABI"))) void opaque{i}();\n'
    header += f'}};\nstatic_assert(sizeof(IOMobileFramebufferLegacy)=={abi["instance_size"]},"Original instance extent");\n'
    (OUT / 'OriginalLegacyFramebufferABI.h').write_text(header, encoding='utf-8')

    cpp_rec = json.loads((ROOT / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/iokit/DEVELOPMENT/IOPlatformExpert.cpo.json').read_text().strip().rstrip(','))
    c_rec = json.loads((ROOT / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/osfmk/DEVELOPMENT/startup.o.json').read_text().strip().rstrip(','))

    def build_compile_cmd(rec: dict, src: Path, dst: Path, extra: tuple[str, ...] = ()) -> list:
        cmd, args, idx = [], rec['arguments'], 0
        while idx < len(args):
            val = args[idx]
            if val == rec['file']:
                cmd.append(str(src))
            elif val == '-o':
                cmd += ['-o', str(dst)]
                idx += 1
            elif val in ('-MF', '-MT', '-MJ'):
                idx += 1
            elif val == '-Xclang' and args[idx + 1].startswith('-W'):
                idx += 1
            elif not val.startswith('-W'):
                cmd.append(val)
            idx += 1
        cmd += ['-Os', '-Wall', '-Wextra', '-Werror', '-Wno-unused-parameter',
                '-I', str(ROOT / '.cache/xnu-work/osfmk'), '-I', str(PACKAGE), *extra]
        return [str(x) for x in cmd]

    def compile_unit(rec: dict, src: Path, dst: Path, extra: tuple[str, ...] = ()) -> None:
        cmd = build_compile_cmd(rec, src, dst, extra)
        run(cmd, cwd=rec['directory'])

    cpp_extra = ('-Wno-unknown-warning-option', '-Wno-unnecessary-virtual-specifier', '-Wno-c99-designator',
                 '-Wno-reorder-init-list', '-Wno-deprecated-enum-enum-conversion')

    def board_cpp_extra(name: str) -> tuple[str, ...]:
        extra = cpp_extra
        if name in ('Nt01WifiRuntime.cpp', 'WifiNet.cpp'):
            extra = cpp_extra + ('-I', str(DEVICE / 'drivers/Ath12kWifi/include'))
        if name == 'Nt01GpuProbe.cpp':
            extra = cpp_extra + (
                '-I', str(ROOT / 'build/nt01-adreno750-inc'),
                '-I', str(ROOT / 'build/nt01-gmu'),
                '-I', str(ROOT / 'kits/Sm8550Platform'),
                '-I', str(ROOT / 'kits/AdrenoFirmware'),
                '-I', str(ROOT / 'kits/AdrenoPM4'),
                '-I', str(ROOT / 'kits/ArmSmmu4K'),
                '-I', str(ROOT / 'drivers/Adreno740'),
                '-I', str(ROOT / 'build/adreno740/include'),
            )
        return extra

    # Parallel preflight across every NT01 board source: collect ALL compiler errors in one
    # pass (instead of failing on the first typo after Ath12kWifi) before continuing to the
    # normal build loops. Produces temporary objects only; normal build outputs unchanged.
    pre_dir = OUT / 'board-preflight'
    pre_dir.mkdir(exist_ok=True)
    pre_jobs = []
    for name in NT01_C_SOURCES:
        pre_jobs.append(('c', name, ('-mgeneral-regs-only',)))
    for name in NT01_CPP_SOURCES:
        pre_jobs.append(('cpp', name, board_cpp_extra(name)))
    for name in NT01_LATE_CPP_SOURCES:
        pre_jobs.append(('late', name, cpp_extra))

    def run_preflight_job(job):
        kind, name, extra = job
        rec = c_rec if kind == 'c' else cpp_rec
        suffix = {'c': '.o', 'cpp': '.cpp.o', 'late': '.late.o'}[kind]
        dst = pre_dir / (Path(name).stem + suffix)
        cmd = build_compile_cmd(rec, PACKAGE / name, dst, extra)
        proc = subprocess.run(cmd, cwd=rec['directory'], capture_output=True, text=True, timeout=300)
        return name, proc.returncode, (proc.stdout or '') + (proc.stderr or '')

    with concurrent.futures.ThreadPoolExecutor(max_workers=8) as pool:
        pre_results = list(pool.map(run_preflight_job, pre_jobs))
    pre_failures = [(n, rc, out) for (n, rc, out) in pre_results if rc != 0]
    if pre_failures:
        for n, rc, out in pre_failures:
            print(f'=== NT01 PREFLIGHT FAIL: {n} (rc={rc}) ===\n{out}', flush=True)
        raise RuntimeError(f'NT01 board preflight failed for {len(pre_failures)} source(s): '
                           + ', '.join(n for n, _, _ in pre_failures))
    print(f'NT01 board preflight: all {len(pre_jobs)} C/C++ units compiled cleanly (-Werror)', flush=True)

    staged_display = OUT / 'staged-legacy-display' / 'NativeLegacyDisplay.cpp'
    stage_legacy_display_source(ROOT / 'drivers/GopFramebuffer/NativeLegacyDisplay.cpp', staged_display)
    obj = OUT / 'NativeLegacyDisplay.o'
    compile_unit(cpp_rec, staged_display, obj,
                 cpp_extra + ('-I', str(OUT), '-I', str(ROOT / 'drivers/GopFramebuffer')))
    check_object(obj.read_bytes(), 'NativeLegacyDisplay')
    print(f'NativeLegacyDisplay (staged landscape): -Werror build and {TRIPLE} object audit passed')
    raw = obj.read_bytes()
    symbols = object_symbols(raw)
    compiled = object_vtable(raw, symbols, '__ZTV19NativeLegacyDisplay', len(slots))
    require(all(compiled), f'Incomplete NativeLegacyDisplay vtable ({len(slots)} slots)')
    legacy_family = range(*(int(x, 16) for x in abi['family_text']))
    bindings = {name: int(va, 16) + slide for name, va in abi['bindings'].items()}
    owned, native = [], []
    for i, (name, word) in enumerate(compiled):
        require((word >> 63) and (word >> 48 & 1) and (word >> 49 & 3 == 0) and ((word >> 32) & 0xffff == slots[i][1]),
                f'NativeLegacyDisplay slot {i} ({name}) bad PAC diversity')
        if name.startswith(('__ZN19NativeLegacyDisplay', '__ZNK19NativeLegacyDisplay')):
            owned.append(i)
        elif '25IOMobileFramebufferLegacy' in name:
            require(i not in pure, f'Unresolved abstract slot {i}')
            require(bindings.setdefault(name, slots[i][0] + slide) == slots[i][0] + slide, f'Address conflict for {name}')
        else:
            require(i < base_slots and slots[i][0] not in legacy_family, f'Unexpected inherited slot {i} ({name})')
            native.append(i)
    require(pure <= set(owned), 'Every abstract slot must be implemented')
    undef = {n for n, _, k in symbols if k == 1 and 'IOMobileFramebufferLegacy' in n}
    require(undef <= set(bindings), 'Unbound IOMobileFramebufferLegacy symbols: ' + ', '.join(sorted(undef - set(bindings))))

    sdk = run(['xcrun', '--sdk', 'iphoneos', '--show-sdk-path'], text=True).strip()
    llvm = Path(run(['brew', '--prefix', 'llvm'], text=True).strip()) / 'bin'
    late = OUT / 'NativeLegacyDisplay.late.o'
    run([llvm / 'llvm-objcopy', '--remove-section=__DATA,__mod_init_func',
         '--globalize-symbol=__GLOBAL__sub_I_NativeLegacyDisplay.cpp', obj, late])

    # Display support helpers (IOSurface default surface + optional planar fallbacks).
    support = OUT / 'Nt01DisplaySupport27.cpp'
    planar_stubs = (
        'extern "C" uint64_t native_legacy_surface_plane_offset(OSObject *,uint32_t) {return 0;}\n'
        'extern "C" uint64_t native_legacy_surface_plane_stride(OSObject *,uint32_t) {return 0;}\n'
        'extern "C" uint64_t native_legacy_surface_plane_width(OSObject *,uint32_t) {return 0;}\n'
        'extern "C" uint64_t native_legacy_surface_plane_height(OSObject *,uint32_t) {return 0;}\n'
        'extern "C" uint64_t native_legacy_surface_plane_element(OSObject *,uint32_t) {return 0;}\n'
        'extern "C" uint64_t native_legacy_surface_plane_size(OSObject *,uint32_t) {return 0;}\n'
        'extern "C" OSObject *native_legacy_surface_copy_value(OSObject *,const char *,uint32_t *) {return nullptr;}\n'
        if '_native_legacy_surface_plane_offset' not in abi['bindings'] else ''
    )
    support.write_text('''// SPDX-License-Identifier: BSD-2-Clause-Patent
// Generated by build-nt01-drivers-27.py.
#include <IOKit/IOMemoryDescriptor.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
extern "C" IOMemoryDescriptor *native_legacy_surface_descriptor(OSObject *);
extern "C" OSObject *native_legacy_surface_create(OSObject *,void *,OSDictionary *);
extern "C" IOReturn native_legacy_surface_allocate(OSObject *);
extern "C" uint64_t native_legacy_surface_width(OSObject *),native_legacy_surface_height(OSObject *);
extern "C" uint64_t native_legacy_surface_stride(OSObject *);
extern "C" uint32_t native_legacy_surface_format(OSObject *),native_legacy_surface_planes(OSObject *);
extern "C" OSObject *native_legacy_default_surface_create(OSObject *root,uint32_t width,uint32_t height) {
    if(!root || !width || !height || width>16384 || height>16384)return nullptr;
    const uint64_t stride=(uint64_t(width)*4+127)&~uint64_t(127);
    const uint64_t bytes=(stride*height+16383)&~uint64_t(16383);
    OSDictionary *properties=OSDictionary::withCapacity(6);
    if(!properties)return nullptr;
    const char *keys[]={"IOSurfaceWidth","IOSurfaceHeight","IOSurfaceBytesPerRow",
                        "IOSurfaceBytesPerElement","IOSurfacePixelFormat","IOSurfaceAllocSize"};
    const uint64_t values[]={width,height,stride,4,0x42475241,bytes};
    bool valid=true;
    for(unsigned i=0;i<6 && valid;++i) {
        OSNumber *number=OSNumber::withNumber(values[i],64);
        valid=number && properties->setObject(keys[i],number);
        if(number)number->release();
    }
    OSObject *surface=valid?native_legacy_surface_create(root,nullptr,properties):nullptr;
    properties->release();
    if(!surface)return nullptr;
    IOReturn status=native_legacy_surface_allocate(surface);
    IOMemoryDescriptor *memory=native_legacy_surface_descriptor(surface);
    valid=status==kIOReturnSuccess && memory && memory->getLength()>=bytes &&
          native_legacy_surface_width(surface)==width && native_legacy_surface_height(surface)==height &&
          native_legacy_surface_stride(surface)==stride && native_legacy_surface_format(surface)==0x42475241 &&
          native_legacy_surface_planes(surface)==0;
    if(!valid){surface->release();return nullptr;}
    return surface;
}
extern "C" uint64_t native_legacy_surface_allocation(OSObject *surface) {
    IOMemoryDescriptor *memory=native_legacy_surface_descriptor(surface);
    return memory?memory->getLength():0;
}
''' + planar_stubs, encoding='utf-8')
    compile_unit(cpp_rec, support, OUT / 'Nt01DisplaySupport27.o', cpp_extra)

    # Core GOP presenter & AppleKeyStoreState.
    print(run(['python3', ROOT / 'scripts/build-arm-driver.py', 'NativeGOPPresenter'], text=True), end='')
    gop_late = OUT / 'NativeGOPPresenter.late.o'
    run([llvm / 'llvm-objcopy', '--remove-section=__DATA,__mod_init_func',
         '--globalize-symbol=__GLOBAL__sub_I_NativeGOPPresenter.cpp',
         ROOT / 'build/native-gop-presenter/NativeGOPPresenter.o', gop_late])

    print(run(['python3', ROOT / 'scripts/build-arm-driver.py', 'NativeKeyStoreEvents'], text=True), end='')
    ks_late = OUT / 'NativeKeyStoreEvents.late.o'
    run([llvm / 'llvm-objcopy', '--remove-section=__DATA,__mod_init_func',
         '--globalize-symbol=__GLOBAL__sub_I_NativeKeyStoreEvents.cpp',
         ROOT / 'build/apple-key-store-state/NativeKeyStoreEvents.o', ks_late])

    # SoftwareAES (IOAESAccelerator) PAC-verified against software-aes-26C5035r.json.
    aes_dir = OUT / 'software-aes'
    aes_dir.mkdir(exist_ok=True)
    aes_abi_path = FIXTURES / f'software-aes-{build}.json'
    aes_abi = json.loads(aes_abi_path.read_text(encoding='utf-8'))
    require(aes_abi['kernelcache_sha256'] == abi['kernelcache_sha256'], 'AES fixture kernelcache mismatch')
    require(int(aes_abi['instance_size'], 16) == 0x120, 'IOAESAccelerator instance size mismatch')
    compile_unit(cpp_rec, ROOT / 'drivers/SoftwareAES/NativeAES.cpp', aes_dir / 'NativeAES.o',
                 cpp_extra + ('-DNATIVE_AES_DARWIN26=1',))
    aes_raw = (aes_dir / 'NativeAES.o').read_bytes()
    aes_found = object_symbols(aes_raw)
    aes_slots = [(int(t, 16), int(d, 16)) for t, d in aes_abi['slots']]
    aes_pure = int(aes_abi['pure_target'], 16)
    aes_bindings = {n: int(v, 16) + slide for n, v in aes_abi['bindings'].items()}
    aes_family = ('19IOCryptoAccelerator', '16IOAESAccelerator')
    aes_own = ('__ZN9NativeAES', '__ZNK9NativeAES')
    aes_entries = object_vtable(aes_raw, aes_found, '__ZTV9NativeAES', len(aes_slots) + 1)
    require(all(aes_entries[:len(aes_slots)]) and not aes_entries[len(aes_slots)], 'Exact NativeAES vtable')
    for i, (name, word) in enumerate(aes_entries[:len(aes_slots)]):
        require((word >> 63) and (word >> 48 & 1) and (word >> 49 & 3 == 0) and ((word >> 32) & 0xffff == aes_slots[i][1]),
                f'NativeAES slot {i} ({name}) bad PAC diversity')
        if name.startswith(aes_own):
            continue
        if any(c in name for c in aes_family):
            require(aes_slots[i][0] != aes_pure, f'NativeAES slot {i} abstract')
            require(aes_bindings.setdefault(name, aes_slots[i][0] + slide) == aes_slots[i][0] + slide, f'AES conflict {name}')
        else:
            require(i < base_slots, f'NativeAES slot {i} unexpected')
    aes_used = {n for n, _, k in aes_found if k == 1 and any(c in n for c in aes_family)}
    require(not (aes_used - set(aes_bindings)), f'Unbound AES symbols: {sorted(aes_used - set(aes_bindings))}')
    aes_used |= {e[0] for e in aes_entries[:len(aes_slots)] if not e[0].startswith(aes_own) and any(c in e[0] for c in aes_family)}
    aes_text, aes_addrs = '.text\n.p2align 2\n', ''
    for name in sorted(aes_used):
        va = aes_bindings[name]
        if name.endswith('10gMetaClassE') or name.startswith('__ZTV'):
            aes_addrs += f'.globl {name}\n.set {name}, {va:#x}\n'
        else:
            aes_addrs += f'.globl {name}.original\n.set {name}.original, {va:#x}\n'
            aes_text += f'.globl {name}\n{name}:\n bti c\n b {name}.original\n'
    (aes_dir / 'aes-bindings.S').write_text(aes_text, encoding='utf-8')
    (aes_dir / 'aes-addresses.S').write_text(aes_addrs, encoding='utf-8')
    for stem in ('aes-bindings', 'aes-addresses'):
        run(['xcrun', 'clang', '-target', TRIPLE, '-isysroot', sdk, '-c',
             aes_dir / (stem + '.S'), '-o', aes_dir / (stem + '.o')])
    aes_late = aes_dir / 'NativeAES.late.o'
    run([llvm / 'llvm-objcopy', '--remove-section=__DATA,__mod_init_func',
         '--globalize-symbol=__GLOBAL__sub_I_NativeAES.cpp',
         aes_dir / 'NativeAES.o', aes_late])

    # NT01 Ethernet controller en0 (Nt01Ethernet.cpp) PAC-verified against net-ether-26C5035r.json.
    eth_dir = OUT / 'ethernet'
    eth_dir.mkdir(exist_ok=True)
    eth_abi_path = FIXTURES / f'net-ether-{build}.json'
    eth_abi = json.loads(eth_abi_path.read_text(encoding='utf-8'))
    require(eth_abi['kernelcache_sha256'] == abi['kernelcache_sha256'], 'Ethernet fixture kernelcache mismatch')
    macsdk = run(['xcrun', '--sdk', 'macosx', '--show-sdk-path'], text=True).strip()
    ionet = ROOT / '.cache/IONetworkingFamily-188'
    if not (ionet / 'IONetworkController.h').is_file():
        subprocess.run(['git', 'clone', '-q', '--depth', '1', '--branch', 'IONetworkingFamily-188',
                        'https://github.com/apple-oss-distributions/IONetworkingFamily.git', str(ionet)], check=True)
    ionet_include = eth_dir / 'include/IOKit'
    ionet_include.mkdir(parents=True, exist_ok=True)
    if not (ionet_include / 'network').exists():
        (ionet_include / 'network').symlink_to(ionet)
    compile_unit(cpp_rec, PACKAGE / 'Nt01Ethernet.cpp', eth_dir / 'Nt01Ethernet.o',
                 cpp_extra + ('-I', str(eth_dir / 'include'),
                              '-idirafter', f'{macsdk}/System/Library/Frameworks/Kernel.framework/Headers',
                              f'-DNT01_ETHERNET_CONTROLLER_SIZE={eth_abi["instance_size"]}',
                              f'-DNT01_ETHERNET_INTERFACE_SIZE={eth_abi["interface_instance_size"]}'))
    eth_raw = (eth_dir / 'Nt01Ethernet.o').read_bytes()
    eth_found = object_symbols(eth_raw)
    eth_pure = int(eth_abi['pure_target'], 16)
    eth_base_slots = int(eth_abi['base_slots'])
    eth_slots = [(int(t, 16), int(d, 16)) for t, d in eth_abi['slots']]
    eth_bindings = {n: int(v, 16) + slide for n, v in eth_abi['bindings'].items()}
    eth_family = tuple(f'{len(c)}{c}' for c in (
        'IONetworkController', 'IOEthernetController', 'IONetworkMedium',
        'IONetworkInterface', 'IOEthernetInterface', 'IOOutputQueue'))
    eth_own = ('__ZN12Nt01Ethernet', '__ZNK12Nt01Ethernet')
    eth_used = {n for n, _, k in eth_found if k == 1 and any(c in n for c in eth_family)}
    eth_entries = object_vtable(eth_raw, eth_found, '__ZTV12Nt01Ethernet', len(eth_slots) + 1)
    require(all(eth_entries[:len(eth_slots)]) and not eth_entries[len(eth_slots)],
            '__ZTV12Nt01Ethernet: exact IOEthernetController slot count required')
    eth_override_slot = {}
    for i, (name, word) in enumerate(eth_entries[:len(eth_slots)]):
        require((word >> 63) and (word >> 48 & 1) and (word >> 49 & 3 == 0) and
                ((word >> 32) & 0xffff == eth_slots[i][1]),
                f'__ZTV12Nt01Ethernet slot {i} ({name}) bad PAC diversity {eth_slots[i][1]:#x}')
        if name.startswith(eth_own):
            tail = name[len(eth_own[0]) if name.startswith(eth_own[0]) else len(eth_own[1]):]
            eth_override_slot[tail] = i
        elif any(c in name for c in eth_family):
            require(eth_slots[i][0] != eth_pure, f'__ZTV12Nt01Ethernet slot {i} abstract')
            require(eth_bindings.setdefault(name, eth_slots[i][0] + slide) == eth_slots[i][0] + slide,
                    f'Ethernet conflict {name}')
        else:
            require(i < eth_base_slots, f'__ZTV12Nt01Ethernet slot {i} unexpected')
    for name in sorted(eth_used - set(eth_bindings)):
        tail = next((name[len(q):] for q in ('__ZN20IOEthernetController', '__ZNK20IOEthernetController')
                     if name.startswith(q)), None)
        if tail in eth_override_slot:
            eth_bindings[name] = eth_slots[eth_override_slot[tail]][0] + slide
    eth_used |= {e[0] for e in eth_entries[:len(eth_slots)]
                 if not e[0].startswith(eth_own) and any(c in e[0] for c in eth_family)}
    require(not (eth_used - set(eth_bindings)),
            f'Unbound Ethernet symbols: {sorted(eth_used - set(eth_bindings))}')
    eth_text, eth_addrs = '.text\n.p2align 2\n', ''
    for name in sorted(eth_used):
        va = eth_bindings[name]
        if name.endswith('10gMetaClassE') or name.startswith('__ZTV'):
            eth_addrs += f'.globl {name}\n.set {name}, {va:#x}\n'
        else:
            eth_addrs += f'.globl {name}.original\n.set {name}.original, {va:#x}\n'
            eth_text += f'.globl {name}\n{name}:\n bti c\n b {name}.original\n'
    (eth_dir / 'eth-bindings.S').write_text(eth_text, encoding='utf-8')
    (eth_dir / 'eth-addresses.S').write_text(eth_addrs, encoding='utf-8')
    for stem in ('eth-bindings', 'eth-addresses'):
        run(['xcrun', 'clang', '-target', TRIPLE, '-isysroot', sdk, '-c',
             eth_dir / (stem + '.S'), '-o', eth_dir / (stem + '.o')])
    eth_late = eth_dir / 'Nt01Ethernet.late.o'
    run([llvm / 'llvm-objcopy', '--remove-section=__DATA,__mod_init_func',
         '--globalize-symbol=__GLOBAL__sub_I_Nt01Ethernet.cpp',
         eth_dir / 'Nt01Ethernet.o', eth_late])
    print(f'NT01 Ethernet: {len(eth_used)} original bindings, __ZTV12Nt01Ethernet matches {len(eth_slots)} diversities')

    # NT01 display probe & board drivers.
    board_dir = OUT / 'nt01'
    board_dir.mkdir(exist_ok=True)
    archive_objs = [late, OUT / 'Nt01DisplaySupport27.o', gop_late, ks_late,
                    aes_late, aes_dir / 'aes-bindings.o', aes_dir / 'aes-addresses.o',
                    eth_late, eth_dir / 'eth-bindings.o', eth_dir / 'eth-addresses.o']

    # Ath12kWifi is a pinned submodule.  Its build script fetches and prepares
    # the pinned Linux ath12k/mac80211/cfg80211 sources, prefixes private
    # globals, and returns freestanding arm64 kernel objects for this archive.
    ath_dir = OUT / 'ath12k'
    ath_dir.mkdir(exist_ok=True)
    # ROOT is the pinned UniXNU core checkout during CI; the Ath12k submodule
    # and this device builder live under DEVICE (the checked-out NT01 tree).
    ath_result = run(['python3', DEVICE / 'scripts/build-nt01-ath12k-wifi.py',
                      DEVICE / 'drivers/Ath12kWifi', ath_dir], text=True)
    ath_objects = []
    for line in ath_result.splitlines():
        if line.startswith('OBJ '):
            obj_path = Path(line[4:].strip())
            require(obj_path.is_file(), f'Ath12k object missing: {obj_path}')
            ath_objects.append(obj_path)
    require(ath_objects, 'Ath12kWifi build emitted no objects')
    archive_objs.extend(ath_objects)
    print(f'NT01 Ath12kWifi: {len(ath_objects)} kernel objects')

    display_probe = PACKAGE / 'Nt01DisplayProbe.cpp'
    compile_unit(cpp_rec, display_probe, board_dir / 'Nt01DisplayProbe.o', cpp_extra)
    archive_objs.append(board_dir / 'Nt01DisplayProbe.o')

    for name in NT01_C_SOURCES:
        dst = board_dir / (Path(name).stem + '.o')
        compile_unit(c_rec, PACKAGE / name, dst, ('-mgeneral-regs-only',))
        archive_objs.append(dst)

    # Optional embedded Novatek NT36532 host-download firmware (never committed to Git).
    fw_env = os.environ.get('NT01_TOUCH_FW_PATH', '').strip()
    fw_src = board_dir / 'Nt01NovatekFw.c'
    if fw_env and Path(fw_env).is_file():
        fw_bytes = Path(fw_env).read_bytes()
        fw_sha = hashlib.sha256(fw_bytes).hexdigest()
        require(len(fw_bytes) == NT01_TOUCH_FW_SIZE and fw_sha == NT01_TOUCH_FW_SHA256,
                f'NT01_TOUCH_FW_PATH mismatch: size={len(fw_bytes)} sha256={fw_sha}')
        rows = [','.join(str(b) for b in fw_bytes[i:i + 24]) for i in range(0, len(fw_bytes), 24)]
        fw_src.write_text(
            '#include <stddef.h>\n#include <stdint.h>\n'
            '__attribute__((section("__DATA,__firmware"))) const uint8_t nt01_novatek_fw[] = {\n'
            + ',\n'.join(rows) + '\n};\n'
            f'const size_t nt01_novatek_fw_size = {len(fw_bytes)}u;\n',
            encoding='utf-8',
        )
        print(f'NT01 Touch firmware embedded: {len(fw_bytes)} bytes ({fw_sha[:12]}...)')
    else:
        fw_src.write_text(
            '#include <stddef.h>\n#include <stdint.h>\n'
            'const uint8_t nt01_novatek_fw[1] = {0};\n'
            'const size_t nt01_novatek_fw_size = 0u;\n',
            encoding='utf-8',
        )
        print('NT01 Touch firmware absent; embedded 0-byte placeholder')
    fw_obj = board_dir / 'Nt01NovatekFw.o'
    compile_unit(c_rec, fw_src, fw_obj, ('-mgeneral-regs-only',))
    archive_objs.append(fw_obj)

    for name in NT01_CPP_SOURCES:
        dst = board_dir / (Path(name).stem + '.o')
        compile_unit(cpp_rec, PACKAGE / name, dst, board_cpp_extra(name))
        archive_objs.append(dst)

    for name in NT01_LATE_CPP_SOURCES:
        stem = Path(name).stem
        raw_obj = board_dir / (stem + '.o')
        late_obj = board_dir / (stem + '.late.o')
        compile_unit(cpp_rec, PACKAGE / name, raw_obj, cpp_extra)
        run([llvm / 'llvm-objcopy', '--remove-section=__DATA,__mod_init_func',
             f'--globalize-symbol=__GLOBAL__sub_I_{name}', raw_obj, late_obj])
        archive_objs.append(late_obj)

    # Emit IOMobileFramebufferLegacy branch stubs & data addresses.
    data_syms = {'__ZN25IOMobileFramebufferLegacy10gMetaClassE', '__ZTV25IOMobileFramebufferLegacy'}
    text, addresses = '.text\n.p2align 2\n', ''
    for name, va in sorted(bindings.items()):
        if name in data_syms:
            addresses += f'.globl {name}\n.set {name}, {va:#x}\n'
        else:
            addresses += f'.globl {name}.original\n.set {name}.original, {va:#x}\n'
            text += f'.globl {name}\n{name}:\n bti c\n b {name}.original\n'
    (OUT / 'original-bindings.S').write_text(text, encoding='utf-8')
    (OUT / 'original-addresses.S').write_text(addresses, encoding='utf-8')
    run(['xcrun', 'clang', '-target', TRIPLE, '-isysroot', sdk, '-c',
         OUT / 'original-bindings.S', '-o', OUT / 'original-bindings.o'])
    run(['xcrun', 'clang', '-target', TRIPLE, '-isysroot', sdk, '-c',
         OUT / 'original-addresses.S', '-o', OUT / 'original-addresses.o'])
    archive_objs += [OUT / 'original-bindings.o', OUT / 'original-addresses.o']

    archive = OUT / 'libNativeLegacyDisplay.late.a'
    archive.unlink(missing_ok=True)
    run(['xcrun', 'ar', 'rcs', archive, *archive_objs])

    tracked = [
        ROOT / 'drivers/GopFramebuffer/NativeLegacyDisplay.cpp',
        ROOT / 'drivers/GopFramebuffer/NativeGOPPresenter.cpp',
        ROOT / 'drivers/AppleKeyStoreState/NativeKeyStoreEvents.cpp',
        ROOT / 'drivers/SoftwareAES/NativeAES.cpp',
        abi_path,
        aes_abi_path,
        eth_abi_path,
        PACKAGE / 'Nt01Ethernet.cpp',
        display_probe,
        PACKAGE / 'Nt01Hardware.h',
        PACKAGE / 'Nt01GeniI2c.h',
        PACKAGE / 'Nt01Aw882xx.h',
        PACKAGE / 'Nt01AudioAbi.h',
        PACKAGE / 'Nt01AudioReach.h',
        PACKAGE / 'Nt01MicProbe.h',
        PACKAGE / 'Nt01SwrPassive.h',
        PACKAGE / 'Nt01SwrCold.h',
        PACKAGE / 'Nt01SwrCmd.h',
        PACKAGE / 'Nt01Capture.h',
        PACKAGE / 'Nt01LpassPrm.h',
        PACKAGE / 'Nt01GpuPowerBoard.h',
        PACKAGE / 'Nt01GmuVotes.c',
        PACKAGE / 'Nt01BootResetCore.h',
        PACKAGE / 'Nt01Rpmh.h',
        PACKAGE / 'Nt01Thermal.h',
        PACKAGE / 'Nt01PowerPolicy.h',
        PACKAGE / 'Nt01HidSlots.h',
        PACKAGE / 'Nt01UsbOtgAbi.h',
        PACKAGE / 'Nt01Usb3Phy.h',
        PACKAGE / 'Nt01GeniSpi.h',
        PACKAGE / 'Nt01Novatek.h',
        PACKAGE / 'Nt01Hid.h',
        PACKAGE / 'Nt01DiagOverlay.h',
        PACKAGE / 'FatVolume.h',
        PACKAGE / 'QcomMdt.h',
        PACKAGE / 'QcomSmem.h',
        PACKAGE / 'QcomSmp2p.h',
        PACKAGE / 'QcomQmp.h',
        PACKAGE / 'QcomGlink.h',
        PACKAGE / 'QcomScm.h',
        PACKAGE / 'Nt01Adsp.h',
        PACKAGE / 'Nt01Battmgr.h',
        PACKAGE / 'Nt01WifiPcieProfile.h',
        PACKAGE / 'WifiFirmware.h',
        PACKAGE / 'WifiLink.h',
        PACKAGE / 'WifiScan.h',
        PACKAGE / 'WifiScanPolicy.h',
        PACKAGE / 'WifiScanResult.h',
        PACKAGE / 'WifiLogExport.h',
        PACKAGE / 'WifiAwdlIoucRing.h',
        PACKAGE / 'Nt01WifiPowerPolicy.h',
        hid_abi_path,
        xhci_abi_path,
        *[PACKAGE / n for n in (NT01_C_SOURCES + NT01_CPP_SOURCES + NT01_LATE_CPP_SOURCES)],
    ]

    def source_name(p: Path) -> str:
        try:
            return str(p.relative_to(ROOT))
        except ValueError:
            return str(p)

    (OUT / 'build-report.json').write_text(json.dumps({
        'page_size': page_size,
        'source_sha256': {source_name(p): sha(p) for p in tracked if p.is_file()},
        'generated_abi_sha256': sha(OUT / 'OriginalLegacyFramebufferABI.h'),
        'kernelcache_sha256': abi['kernelcache_sha256'],
        'compiled_object_sha256': sha(obj),
        'archive_sha256': sha(archive),
        'bindings': {n: hex(v) for n, v in bindings.items()},
        'virtual_entries': len(slots),
        'owned_entries': owned,
        'inherited_native_entries': native,
        'original_bindings': 'fixed-collection-addresses',
        'original_instructions_modified': False,
    }, indent=2) + '\n', encoding='utf-8')
    print(f'NT01 macOS 27.3 drivers built: {len(archive_objs)} objects, {len(owned)} owned / {len(native)} native display slots')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
