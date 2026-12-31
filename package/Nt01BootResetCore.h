// SPDX-License-Identifier: MIT
// Pure-register SPMI v7 SDAM reboot-reason helper and PSCI power dispatch for NT01 (SM8650).
// Matches PMK8550 SDAM peripheral 0x071 byte 0x48 bits 7:1 (bootloader = 2).
#ifndef NT01_BOOT_RESET_CORE_H
#define NT01_BOOT_RESET_CORE_H

#include <stdint.h>
#include "Nt01Hardware.h"

enum {
    NT01_BR_VERSION_V7_MIN = 0x70000000u,
    NT01_BR_VERSION_V8_MIN = 0x80000000u,
    NT01_BR_FEATURES = 0x04u,
    NT01_BR_FEATURES_APIDS_MASK = 0x7ffu,
    NT01_BR_APID_MAP = 0x2000u,
    NT01_BR_CNFG_OWNER = 0x00u,
    NT01_BR_OBS_EE_STRIDE = 0x8000u,
    NT01_BR_OBS_APID_STRIDE = 0x20u,
    NT01_BR_CHNL_APID_STRIDE = 0x1000u,
    NT01_BR_CMD = 0x00u,
    NT01_BR_STATUS = 0x08u,
    NT01_BR_WDATA0 = 0x10u,
    NT01_BR_RDATA0 = 0x18u,
    NT01_BR_OP_EXT_WRITEL = 0u,
    NT01_BR_OP_EXT_READL = 1u,
    NT01_BR_STATUS_DONE = 1u << 0,
    NT01_BR_STATUS_ERRORS = 0xeu,
    NT01_BR_REBOOT_MASK = 0xfeu,
    NT01_BR_REBOOT_SHIFT = 1u,
    NT01_BR_POLLS = 100000u,
    NT01_PSCI_VERSION = 0x84000000u,
    NT01_PSCI_SYSTEM_OFF = 0x84000008u,
    NT01_PSCI_SYSTEM_RESET = 0x84000009u,
    NT01_PSCI_FEATURES = 0x8400000au,
    NT01_PSCI_SYSTEM_RESET2_32 = 0x84000012u,
    NT01_PSCI_SYSTEM_RESET2_64 = 0xc4000012u,
    NT01_WDT_CONTROL = 0x86000005u,
    NT01_WDT_STATUS = 0x86000006u,
    NT01_WDT_PING = 0x86000007u,
    NT01_WDT_SET_TIME = 0x86000008u,
    NT01_WDT_ENABLE = 3u,
    NT01_WDT_DISABLE = 2u,
    NT01_WDT_TIMEOUT_MS = 30000u,
};

struct nt01_br_arbiter {
    volatile uint32_t *core;
    volatile uint32_t *cnfg;
    uint8_t ee;
};

struct nt01_br_found {
    uint32_t version;
    uint32_t apids;
    int apid;
    int owner;
};

static inline uint32_t nt01_br_cmd(uint8_t op, uint8_t byte_addr, uint8_t bc) {
    return ((uint32_t)op << 27) | ((uint32_t)byte_addr << 4) | (bc & 7u);
}

static inline int nt01_br_find(const struct nt01_br_arbiter *a, struct nt01_br_found *f) {
    f->version = a->core[0];
    f->apids = a->core[NT01_BR_FEATURES / 4u] & NT01_BR_FEATURES_APIDS_MASK;
    f->apid = -1;
    f->owner = -1;
    if (f->version < NT01_BR_VERSION_V7_MIN || f->version >= NT01_BR_VERSION_V8_MIN) return 1;
    if (!f->apids || f->apids > 1024u) return 2;
    for (uint32_t i = 0; i < f->apids; ++i) {
        uint32_t map = a->core[(NT01_BR_APID_MAP + 4u * i) / 4u];
        if (!map || ((map >> 8) & 0xfffu) != NT01_PMIC_SDAM_PPID) continue;
        int owner = (int)(a->cnfg[(NT01_BR_CNFG_OWNER + 4u * i) / 4u] & 7u);
        if (f->apid < 0 || owner == a->ee) {
            f->apid = (int)i;
            f->owner = owner;
        }
    }
    return f->apid < 0 ? 3 : 0;
}

static inline int nt01_br_wait(volatile uint32_t *base) {
    for (unsigned n = 0; n < NT01_BR_POLLS; ++n) {
        uint32_t s = base[NT01_BR_STATUS / 4u];
        if (s & NT01_BR_STATUS_DONE) return (s & NT01_BR_STATUS_ERRORS) ? 2 : 0;
    }
    return 1;
}

static inline int nt01_br_read8(volatile uint32_t *obs, const struct nt01_br_arbiter *a,
                                int apid, uint8_t byte_addr, uint8_t *value) {
    volatile uint32_t *ch = obs + (NT01_BR_OBS_EE_STRIDE * a->ee + NT01_BR_OBS_APID_STRIDE * (uint32_t)apid) / 4u;
    ch[NT01_BR_CMD / 4u] = nt01_br_cmd(NT01_BR_OP_EXT_READL, byte_addr, 0);
    int rc = nt01_br_wait(ch);
    if (rc) return rc;
    *value = (uint8_t)ch[NT01_BR_RDATA0 / 4u];
    return 0;
}

static inline int nt01_br_write8(volatile uint32_t *chn, int apid, uint8_t byte_addr, uint8_t value) {
    volatile uint32_t *ch = chn + (NT01_BR_CHNL_APID_STRIDE * (uint32_t)apid) / 4u;
    ch[NT01_BR_WDATA0 / 4u] = value;
    ch[NT01_BR_CMD / 4u] = nt01_br_cmd(NT01_BR_OP_EXT_WRITEL, byte_addr, 0);
    return nt01_br_wait(ch);
}

static inline int nt01_br_set_bootloader(volatile uint32_t *obs, volatile uint32_t *chn,
                                         const struct nt01_br_arbiter *a, int apid,
                                         uint8_t *before, uint8_t *after) {
    int rc = nt01_br_read8(obs, a, apid, NT01_PMIC_REBOOT_CELL, before);
    if (rc) return 10 + rc;
    uint8_t next = (uint8_t)((*before & ~NT01_BR_REBOOT_MASK) |
                             (NT01_PMIC_REBOOT_BOOTLOADER << NT01_BR_REBOOT_SHIFT));
    rc = nt01_br_write8(chn, apid, NT01_PMIC_REBOOT_CELL, next);
    if (rc) return 20 + rc;
    rc = nt01_br_read8(obs, a, apid, NT01_PMIC_REBOOT_CELL, after);
    if (rc) return 30 + rc;
    return *after == next ? 0 : 40;
}

/* Generic SDAM reboot-reason write into bits 7:1 preserving bit 0, with observer readback verify. */
static inline int nt01_br_set_reason(volatile uint32_t *obs, volatile uint32_t *chn,
                                     const struct nt01_br_arbiter *a, int apid, uint8_t reason,
                                     uint8_t *before, uint8_t *after) {
    if (!before || !after || reason > 0x7fu) return 50;
    int rc = nt01_br_read8(obs, a, apid, NT01_PMIC_REBOOT_CELL, before);
    if (rc) return 10 + rc;
    uint8_t next = (uint8_t)((*before & ~NT01_BR_REBOOT_MASK) |
                             ((reason & 0x7fu) << NT01_BR_REBOOT_SHIFT));
    rc = nt01_br_write8(chn, apid, NT01_PMIC_REBOOT_CELL, next);
    if (rc) return 20 + rc;
    rc = nt01_br_read8(obs, a, apid, NT01_PMIC_REBOOT_CELL, after);
    if (rc) return 30 + rc;
    return *after == next ? 0 : 40;
}

#endif  // NT01_BOOT_RESET_CORE_H
