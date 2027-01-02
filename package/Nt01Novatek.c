/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Novatek NT36532 Cascade SPI protocol & firmware loader for NT01. */
#include "Nt01Novatek.h"

#include <string.h>

static int nvt_xfer(struct nt01_nvt_chip *chip, const uint8_t *tx, uint8_t *rx, size_t len) {
    if (!chip || !chip->bus || !chip->bus->xfer || len == 0u) return NT01_NVT_ERR_PARAM;
    return chip->bus->xfer(chip->bus->ctx, tx, rx, len) == 0 ? NT01_NVT_OK : NT01_NVT_ERR_BUS;
}

static int nvt_set_page(struct nt01_nvt_chip *chip, uint32_t addr) {
    chip->scratch[0] = 0xFFu;
    chip->scratch[1] = (uint8_t)((addr >> 15) & 0xFFu);
    chip->scratch[2] = (uint8_t)((addr >> 7) & 0xFFu);
    return nvt_xfer(chip, chip->scratch, NULL, 3u);
}

int nt01_nvt_write(struct nt01_nvt_chip *chip, uint32_t address, const uint8_t *data, size_t len) {
    if (!chip || !chip->scratch || !data || len == 0u || chip->scratch_bytes < 4u)
        return NT01_NVT_ERR_PARAM;
    size_t cap = chip->scratch_bytes - 1u;
    if (cap > NT01_NVT_WRITE_CHUNK) cap = NT01_NVT_WRITE_CHUNK;
    size_t done = 0u;
    while (done < len) {
        size_t chunk = len - done;
        if (chunk > cap) chunk = cap;
        int rc = nvt_set_page(chip, address + (uint32_t)done);
        if (rc != NT01_NVT_OK) return rc;
        chip->scratch[0] = (uint8_t)(((address + done) & 0x7Fu) | 0x80u);
        memcpy(&chip->scratch[1], data + done, chunk);
        rc = nvt_xfer(chip, chip->scratch, NULL, chunk + 1u);
        if (rc != NT01_NVT_OK) return rc;
        done += chunk;
    }
    return NT01_NVT_OK;
}

int nt01_nvt_write_byte(struct nt01_nvt_chip *chip, uint32_t address, uint8_t value) {
    return nt01_nvt_write(chip, address, &value, 1u);
}

int nt01_nvt_read(struct nt01_nvt_chip *chip, uint32_t address, uint8_t *data, size_t len) {
    if (!chip || !chip->rx || !chip->scratch || !data || len == 0u ||
        chip->rx_bytes < 3u || chip->scratch_bytes < 3u)
        return NT01_NVT_ERR_PARAM;
    size_t cap = chip->rx_bytes - 2u;
    if (cap > chip->scratch_bytes - 2u) cap = chip->scratch_bytes - 2u;
    if (cap > NT01_NVT_READ_MAX) cap = NT01_NVT_READ_MAX;
    size_t done = 0u;
    while (done < len) {
        size_t chunk = len - done;
        if (chunk > cap) chunk = cap;
        int rc = nvt_set_page(chip, address + (uint32_t)done);
        if (rc != NT01_NVT_OK) return rc;
        chip->scratch[0] = (uint8_t)((address + done) & 0x7Fu);
        memset(chip->scratch + 1, 0, chunk + 1u);
        rc = nvt_xfer(chip, chip->scratch, chip->rx, chunk + 2u);
        if (rc != NT01_NVT_OK) return rc;
        memcpy(data + done, &chip->rx[2], chunk);
        done += chunk;
    }
    return NT01_NVT_OK;
}

int nt01_nvt_chip_init(struct nt01_nvt_chip *chip, const struct nt01_nvt_bus *bus,
                       uint8_t *scratch, size_t scratch_bytes,
                       uint8_t *rx, size_t rx_bytes) {
    if (!chip || !bus || !bus->xfer || !scratch || !rx || scratch_bytes < 3u || rx_bytes < 3u)
        return NT01_NVT_ERR_PARAM;
    memset(chip, 0, sizeof(*chip));
    chip->bus = bus;
    chip->scratch = scratch;
    chip->scratch_bytes = scratch_bytes;
    chip->rx = rx;
    chip->rx_bytes = rx_bytes;
    chip->event_buf = NT01_NVT_EVENT_BUF;
    chip->cascade = 1;
    return NT01_NVT_OK;
}

int nt01_nvt_bootloader_reset(struct nt01_nvt_chip *chip) {
    const uint8_t magic = 0x69u;
    int rc = nt01_nvt_write(chip, NT01_NVT_SWRST_SIF, &magic, 1u);
    if (rc == NT01_NVT_OK && chip->bus->delay_ms) chip->bus->delay_ms(chip->bus->ctx, 5u);
    return rc;
}

static int nvt_engine_reset(struct nt01_nvt_chip *chip) {
    const uint8_t magic = 0x5Au;
    int rc = nt01_nvt_write(chip, NT01_NVT_ENG_RST_ADDR, &magic, 1u);
    if (rc == NT01_NVT_OK && chip->bus->delay_ms) chip->bus->delay_ms(chip->bus->ctx, 11u);
    return rc;
}

static int nvt_id_is_nt36532(const uint8_t *id) {
    return id[3] == 0x32u && id[4] == 0x65u && id[5] == 0x03u;
}

static int nvt_read_chip_id(struct nt01_nvt_chip *chip, int bootloader_style) {
    if (bootloader_style) {
        int rc = nvt_set_page(chip, NT01_NVT_CHIP_VER_TRIM);
        if (rc != NT01_NVT_OK) return rc;
        memset(chip->scratch, 0, 7u);
        chip->scratch[0] = (uint8_t)((NT01_NVT_CHIP_VER_TRIM & 0x7Fu) | 0x80u);
        rc = nvt_xfer(chip, chip->scratch, NULL, 7u);
        if (rc != NT01_NVT_OK) return rc;
    }
    return nt01_nvt_read(chip, NT01_NVT_CHIP_VER_TRIM, chip->id, sizeof(chip->id));
}

int nt01_nvt_identify(struct nt01_nvt_chip *chip, int reset_first) {
    if (!chip || !chip->bus) return NT01_NVT_ERR_PARAM;
    chip->identified = 0;
    if (reset_first && nvt_engine_reset(chip) != NT01_NVT_OK) return NT01_NVT_ERR_BUS;

    const unsigned attempts = reset_first ? 5u : 1u;
    unsigned attempt;
    for (attempt = 0u; attempt < attempts; ++attempt) {
        if (reset_first) {
            int rc = nt01_nvt_bootloader_reset(chip);
            if (rc != NT01_NVT_OK) return rc;
        }
        memset(chip->id, 0, sizeof(chip->id));
        int rc = nvt_read_chip_id(chip, reset_first);
        if (rc != NT01_NVT_OK) return rc;
        if (nvt_id_is_nt36532(chip->id)) break;
        if (!reset_first) return NT01_NVT_ERR_CHIP;
        if (chip->bus->delay_ms) chip->bus->delay_ms(chip->bus->ctx, 10u);
    }
    if (attempt >= attempts) return NT01_NVT_ERR_CHIP;

    /* SM8650 NT36532 Cascade uses event buffer 0x125800 for both topologies;
     * keep 0x11C400 only as a probe / retry fallback. */
    int cascade = (chip->id[0] == 0x20u || chip->id[0] == 0x0Eu);
    if (!reset_first) {
        uint8_t casc = 0u;
        if (nt01_nvt_read(chip, NT01_NVT_ENB_CASC, &casc, 1u) == NT01_NVT_OK) {
            cascade = (casc & 0x01u) == 0u;
        }
    }
    chip->cascade = cascade;
    chip->event_buf = NT01_NVT_EVENT_BUF;
    chip->identified = 1;
    return NT01_NVT_OK;
}

static uint32_t le32(const uint8_t *buf, size_t off) {
    return (uint32_t)buf[off] | ((uint32_t)buf[off + 1u] << 8) |
           ((uint32_t)buf[off + 2u] << 16) | ((uint32_t)buf[off + 3u] << 24);
}

static uint32_t nvt_crc32_words(const uint8_t *data, size_t len, size_t avail) {
    uint32_t crc = 0xFFFFFFFFu;
    const size_t words = (len + 4u) / 4u;
    for (size_t i = 0u; i < words; ++i) {
        uint32_t w = 0u;
        for (unsigned b = 0u; b < 4u; ++b) {
            const size_t at = i * 4u + b;
            if (at < avail) w |= (uint32_t)data[at] << (8u * b);
        }
        crc ^= w;
        for (unsigned b = 0u; b < 32u; ++b) {
            crc = (crc & 0x80000000u) ? ((crc << 1u) ^ 0x04C11DB7u) : (crc << 1u);
        }
    }
    return crc;
}

static int nvt_write_sram_bulk(struct nt01_nvt_chip *chip, uint32_t sram_addr,
                               const uint8_t *data, size_t len) {
    size_t cap = chip->scratch_bytes > 1u ? chip->scratch_bytes - 1u : 0u;
    if (cap > NT01_NVT_BULK_WRITE_CHUNK) cap = NT01_NVT_BULK_WRITE_CHUNK;
    if (cap == 0u) return NT01_NVT_ERR_PARAM;
    size_t done = 0u;
    while (done < len) {
        size_t chunk = len - done;
        if (chunk > cap) chunk = cap;
        int rc = nvt_set_page(chip, sram_addr + (uint32_t)done);
        if (rc != NT01_NVT_OK) return rc;
        chip->scratch[0] = (uint8_t)(((sram_addr + done) & 0x7Fu) | 0x80u);
        memcpy(&chip->scratch[1], data + done, chunk);
        rc = nvt_xfer(chip, chip->scratch, NULL, chunk + 1u);
        if (rc != NT01_NVT_OK) return rc;
        done += chunk;
    }
    return NT01_NVT_OK;
}

static int write_le3(struct nt01_nvt_chip *chip, uint32_t addr, uint32_t v) {
    uint8_t b[3] = {(uint8_t)v, (uint8_t)(v >> 8), (uint8_t)(v >> 16)};
    return nt01_nvt_write(chip, addr, b, sizeof(b));
}

static int write_le4(struct nt01_nvt_chip *chip, uint32_t addr, uint32_t v) {
    uint8_t b[4] = {(uint8_t)v, (uint8_t)(v >> 8), (uint8_t)(v >> 16), (uint8_t)(v >> 24)};
    return nt01_nvt_write(chip, addr, b, sizeof(b));
}

static int nvt_fw_version_valid(const uint8_t *b) {
    return (uint8_t)(b[0] + b[1]) == 0xFFu && b[0] != 0u && b[0] != 0xFFu;
}

static int nvt_reset_complete(struct nt01_nvt_chip *chip, uint32_t buf, uint8_t state) {
    /* A stale RESET_COMPLETE is not proof that this event buffer is live. */
    uint8_t version[2];
    return state >= NT01_NVT_RESET_STATE_INIT && state <= NT01_NVT_RESET_STATE_MAX &&
           nt01_nvt_read(chip, buf + NT01_NVT_EVENT_FWINFO, version, sizeof(version)) == NT01_NVT_OK &&
           nvt_fw_version_valid(version);
}

int nt01_nvt_read_fw_info(struct nt01_nvt_chip *chip, uint32_t event_buf,
                          struct nt01_nvt_fw_info *info) {
    if (!chip || !info) return NT01_NVT_ERR_PARAM;
    memset(info, 0, sizeof(*info));
    uint8_t b[38];
    for (int attempt = 0; attempt < 4; ++attempt) {
        int rc = nt01_nvt_read(chip, event_buf + NT01_NVT_EVENT_FWINFO, b, sizeof(b));
        if (rc != NT01_NVT_OK) return rc;
        if (nvt_fw_version_valid(b)) {
            info->fw_ver = b[0];
            info->fw_ver_bar = b[1];
            info->x_num = b[2];
            info->y_num = b[3];
            info->abs_x_max = (uint16_t)(((uint16_t)b[4] << 8) | b[5]);
            info->abs_y_max = (uint16_t)(((uint16_t)b[6] << 8) | b[7]);
            info->proto = b[12];
            info->fw_type = b[13];
            info->pid = (uint16_t)(((uint16_t)b[35] << 8) | b[34]);
            info->valid = 1;
            return NT01_NVT_OK;
        }
        if (chip->bus && chip->bus->delay_ms) chip->bus->delay_ms(chip->bus->ctx, 5u);
    }
    return NT01_NVT_ERR_FW;
}

struct nvt_part {
    uint32_t bin_addr;
    uint32_t sram_addr;
    uint32_t size;
    uint32_t crc;
};

static int parse_partitions(const uint8_t *d, size_t size,
                            struct nvt_part *parts, unsigned *out_count, int *out_casc2) {
    if (!d || size < 0x40u) return NT01_NVT_ERR_FW;
    const uint32_t end = le32(d, 0u);
    if (end < 0x30u || end > size) return NT01_NVT_ERR_FW;
    const int casc2 = (d[0x20] & 0x02u) >> 1;
    unsigned info_num = 0u;
    uint32_t pos = 0x30u;
    if (casc2) {
        while (pos < end / 2u) { info_num++; pos += 0x10u; }
        info_num += 1u;
    } else {
        while (pos < end) { info_num++; pos += 0x10u; }
    }
    const unsigned ovly_info = (d[0x28] & 0x10u) >> 4;
    const unsigned ovly_num = ovly_info ? (d[0x28] & 0x0Fu) : 0u;
    const unsigned count = 2u + ovly_num + info_num;
    if (count > NT01_NVT_MAX_PARTITIONS) return NT01_NVT_ERR_FW;

    int found_hdr = 0;
    for (unsigned i = 0u; i < count; ++i) {
        struct nvt_part *p = &parts[i];
        memset(p, 0, sizeof(*p));
        if (i < 2u) {
            p->bin_addr = le32(d, i * 12u);
            p->sram_addr = le32(d, i * 12u + 4u);
            p->size = le32(d, i * 12u + 8u);
            if (p->size == 0u || (uint64_t)p->bin_addr + p->size > size) return NT01_NVT_ERR_FW;
            p->crc = le32(d, 0x18u + i * 4u);
            if (p->crc == 0u) p->crc = nvt_crc32_words(d + p->bin_addr, p->size, size - p->bin_addr);
        } else if (i < 2u + info_num) {
            const uint32_t off = (found_hdr && casc2) ? (end - 0x10u) : (0x30u + 0x10u * (i - 2u));
            if ((uint64_t)off + 16u > size) return NT01_NVT_ERR_FW;
            p->sram_addr = le32(d, off);
            p->size = le32(d, off + 4u);
            p->bin_addr = le32(d, off + 8u);
            p->crc = le32(d, off + 12u);
            if (p->bin_addr < end && p->size != 0u) found_hdr = 1;
        } else {
            const uint32_t off = parts[1].bin_addr + 0x10u * (i - 2u - info_num);
            if ((uint64_t)off + 16u > size) return NT01_NVT_ERR_FW;
            p->sram_addr = le32(d, off);
            p->size = le32(d, off + 4u);
            p->bin_addr = le32(d, off + 8u);
            p->crc = le32(d, off + 12u);
        }
        if (p->size != 0u && (uint64_t)p->bin_addr + p->size > size) return NT01_NVT_ERR_FW;
    }
    *out_count = count;
    *out_casc2 = casc2;
    return NT01_NVT_OK;
}

static void read_crc_diag(struct nt01_nvt_chip *chip, struct nt01_nvt_dl_diag *diag) {
    uint8_t b[4] = {0};
    if (nt01_nvt_read(chip, NT01_NVT_BLD_ILM_DLM_CRC, b, 1u) == NT01_NVT_OK) diag->crc_flags = b[0];
    if (nt01_nvt_read(chip, NT01_NVT_G_ILM_CHECKSUM, b, 4u) == NT01_NVT_OK) diag->g_ilm_crc = le32(b, 0u);
    if (nt01_nvt_read(chip, NT01_NVT_R_ILM_CHECKSUM, b, 4u) == NT01_NVT_OK) diag->r_ilm_crc = le32(b, 0u);
    if (nt01_nvt_read(chip, NT01_NVT_G_DLM_CHECKSUM, b, 4u) == NT01_NVT_OK) diag->g_dlm_crc = le32(b, 0u);
    if (nt01_nvt_read(chip, NT01_NVT_R_DLM_CHECKSUM, b, 4u) == NT01_NVT_OK) diag->r_dlm_crc = le32(b, 0u);
}

int nt01_nvt_download_firmware(struct nt01_nvt_chip *chip, const uint8_t *image,
                               size_t bytes, struct nt01_nvt_dl_diag *diag) {
    struct nvt_part parts[NT01_NVT_MAX_PARTITIONS];
    struct nt01_nvt_dl_diag local_diag;
    if (!chip || !chip->bus || !image) return NT01_NVT_ERR_PARAM;
    if (!diag) diag = &local_diag;
    memset(diag, 0, sizeof(*diag));

    const uint32_t primary_buf = NT01_NVT_EVENT_BUF;
    const uint32_t alt_buf = NT01_NVT_EVENT_BUF_CASCADE;
    chip->event_buf = primary_buf;
    diag->event_buf = primary_buf;

    unsigned count = 0u;
    int casc2 = 0;
    int rc = parse_partitions(image, bytes, parts, &count, &casc2);
    if (rc != NT01_NVT_OK) { diag->rc = rc; return rc; }
    diag->partitions = count;
    diag->cascade_2nd_header = casc2;

    for (unsigned attempt = 0u; attempt < 3u; ++attempt) {
        const uint32_t target_buf = (attempt == 1u) ? alt_buf : primary_buf;
        const uint32_t other_buf = (target_buf == primary_buf) ? alt_buf : primary_buf;
        uint8_t zeros[7] = {0};
        diag->attempt = attempt + 1u;
        diag->event_buf = target_buf;

        diag->stage = 1u;
        rc = attempt ? nvt_engine_reset(chip) : NT01_NVT_OK;
        if (rc == NT01_NVT_OK) rc = nt01_nvt_bootloader_reset(chip);
        if (rc != NT01_NVT_OK) { diag->rc = rc; continue; }

        diag->stage = 2u;
        rc = write_le3(chip, NT01_NVT_ILM_DES, parts[0].sram_addr);
        if (rc == NT01_NVT_OK) rc = write_le3(chip, NT01_NVT_ILM_LENGTH, parts[0].size);
        if (rc == NT01_NVT_OK) rc = write_le4(chip, NT01_NVT_G_ILM_CHECKSUM, parts[0].crc);
        if (rc == NT01_NVT_OK) rc = write_le3(chip, NT01_NVT_DLM_DES, parts[1].sram_addr);
        if (rc == NT01_NVT_OK) rc = write_le3(chip, NT01_NVT_DLM_LENGTH, parts[1].size);
        if (rc == NT01_NVT_OK) rc = write_le4(chip, NT01_NVT_G_DLM_CHECKSUM, parts[1].crc);
        if (rc != NT01_NVT_OK) { diag->rc = rc; continue; }

        if (casc2) {
            diag->stage = 3u;
            rc = nt01_nvt_write_byte(chip, NT01_NVT_TX_AUTO_COPY_EN, 0x56u);
            if (rc != NT01_NVT_OK) { diag->rc = rc; continue; }
        }

        diag->stage = 4u;
        for (unsigned i = 0u; i < count; ++i) {
            if (parts[i].size == 0u) continue;
            uint32_t wlen = parts[i].size + 1u;
            if ((uint64_t)parts[i].bin_addr + wlen > bytes) wlen = parts[i].size;
            rc = nvt_write_sram_bulk(chip, parts[i].sram_addr, image + parts[i].bin_addr, wlen);
            if (rc != NT01_NVT_OK) break;
        }
        if (rc != NT01_NVT_OK) { diag->rc = rc; continue; }

        if (casc2) {
            diag->stage = 5u;
            rc = NT01_NVT_ERR_TIMEOUT;
            for (unsigned poll = 0u; poll < 200u; ++poll) {
                uint8_t v = 0xFFu;
                int rr = nt01_nvt_read(chip, NT01_NVT_TX_AUTO_COPY_EN, &v, 1u);
                if (rr != NT01_NVT_OK) { rc = rr; break; }
                diag->wait_value = v;
                if (v == 0u) { rc = NT01_NVT_OK; break; }
                if (chip->bus->delay_ms) chip->bus->delay_ms(chip->bus->ctx, 1u);
            }
            if (rc != NT01_NVT_OK) { diag->rc = rc; continue; }
        }

        /* Clear all 7 RESET_COMPLETE bytes on target_buf (matching upstream fw_crc_enable). */
        diag->stage = 6u;
        rc = nt01_nvt_write(chip, target_buf + NT01_NVT_EVENT_RESET_COMP, zeros, sizeof(zeros));
        if (rc == NT01_NVT_OK)
            rc = nt01_nvt_write_byte(chip, target_buf + NT01_NVT_EVENT_HOST_CMD, NT01_NVT_HOST_CMD_FW_CRC);
        if (rc != NT01_NVT_OK) { diag->rc = rc; continue; }

        diag->stage = 7u;
        rc = nt01_nvt_write_byte(chip, NT01_NVT_BOOT_RDY, 1u);
        if (rc != NT01_NVT_OK) { diag->rc = rc; continue; }
        if (chip->bus->delay_ms) chip->bus->delay_ms(chip->bus->ctx, 5u);

        diag->stage = 8u;
        rc = NT01_NVT_ERR_TIMEOUT;
        for (unsigned i = 0u; i < 40u; ++i) {
            uint8_t b1[5] = {0}, b2[5] = {0};
            int r1 = nt01_nvt_read(chip, target_buf + NT01_NVT_EVENT_RESET_COMP, b1, sizeof(b1));
            if (r1 != NT01_NVT_OK) { rc = r1; break; }
            memcpy(diag->reset_state, b1, sizeof(b1));
            if (nvt_reset_complete(chip, target_buf, b1[0])) {
                chip->event_buf = target_buf;
                diag->event_buf = target_buf;
                rc = NT01_NVT_OK;
                break;
            }
            if (nt01_nvt_read(chip, other_buf + NT01_NVT_EVENT_RESET_COMP, b2, sizeof(b2)) == NT01_NVT_OK &&
                nvt_reset_complete(chip, other_buf, b2[0])) {
                memcpy(diag->reset_state, b2, sizeof(b2));
                chip->event_buf = other_buf;
                diag->event_buf = other_buf;
                rc = NT01_NVT_OK;
                break;
            }
            if (chip->bus->delay_ms) chip->bus->delay_ms(chip->bus->ctx, 10u);
        }
        if (rc == NT01_NVT_OK) {
            diag->stage = 0u;
            diag->rc = NT01_NVT_OK;
            read_crc_diag(chip, diag);
            return NT01_NVT_OK;
        }
        diag->rc = rc;
    }
    read_crc_diag(chip, diag);
    return diag->rc ? diag->rc : NT01_NVT_ERR_TIMEOUT;
}

int nt01_nvt_read_reset_state(struct nt01_nvt_chip *chip, uint8_t *out_state) {
    if (!chip || !out_state) return NT01_NVT_ERR_PARAM;
    *out_state = 0u;
    return nt01_nvt_read(chip, chip->event_buf + NT01_NVT_EVENT_RESET_COMP, out_state, 1u);
}

int nt01_nvt_set_pen_support(struct nt01_nvt_chip *chip, int enable) {
    if (!chip || !chip->bus) return NT01_NVT_ERR_PARAM;
    uint8_t cmd[2] = {NT01_NVT_HOST_CMD_PEN, enable ? 0x01u : 0x00u};
    int rc = nt01_nvt_write(chip, chip->event_buf + NT01_NVT_EVENT_HOST_CMD, cmd, sizeof(cmd));
    if (rc != NT01_NVT_OK) return rc;
    for (int retry = 0; retry < 5; ++retry) {
        if (chip->bus->delay_ms) chip->bus->delay_ms(chip->bus->ctx, 20u);
        uint8_t ack = 0xFFu;
        rc = nt01_nvt_read(chip, chip->event_buf + NT01_NVT_EVENT_HOST_CMD, &ack, 1u);
        if (rc != NT01_NVT_OK) return rc;
        if (ack == 0x00u) return NT01_NVT_OK;
    }
    return NT01_NVT_ERR_TIMEOUT;
}

int nt01_nvt_decode_points_ex(const uint8_t *report, size_t bytes,
                              unsigned abs_x_max, unsigned abs_y_max, uint8_t proto,
                              struct nt01_nvt_point *points, size_t capacity) {
    const size_t stride = 6u;
    if (!report || !points || !abs_x_max || !abs_y_max || bytes < stride * NT01_NVT_MAX_CONTACTS)
        return NT01_NVT_ERR_PARAM;
    unsigned recovery = 0u, watchdog = 0u;
    for (size_t i = 0u; i < stride; ++i) {
        recovery += (report[i] == 0x77u);
        watchdog += (report[i] == 0xFDu || report[i] == 0xFEu);
    }
    if (watchdog == stride) return NT01_NVT_ERR_FRAME;
    if (recovery == stride) return NT01_NVT_ERR_IDLE;

    const size_t idle_check = bytes < 65u ? bytes : 65u;
    unsigned all_ff = 1u;
    for (size_t i = 0u; i < idle_check; ++i) {
        if (report[i] != 0xFFu) { all_ff = 0u; break; }
    }
    if (all_ff) return NT01_NVT_ERR_IDLE;

    const int high_res = (proto == 0xF1u || abs_x_max > 4095u || abs_y_max > 4095u);
    unsigned seen = 0u;
    size_t count = 0u;
    for (size_t i = 0u; i < NT01_NVT_MAX_CONTACTS && count < capacity; ++i) {
        const uint8_t *slot = report + i * stride;
        const unsigned id = slot[0] >> 3;
        const unsigned state = slot[0] & 7u;
        if (id == 0u || id > NT01_NVT_MAX_CONTACTS || (state != 1u && state != 2u) ||
            (seen & (1u << id))) {
            continue;
        }
        unsigned x = 0u, y = 0u;
        if (high_res) {
            x = ((unsigned)slot[1] << 8) | slot[2];
            y = ((unsigned)slot[3] << 8) | slot[4];
        } else {
            x = ((unsigned)slot[1] << 4) | (slot[3] >> 4);
            y = ((unsigned)slot[2] << 4) | (slot[3] & 0x0Fu);
        }
        if (x > abs_x_max || y > abs_y_max) continue;
        seen |= (1u << id);
        points[count].id = (uint8_t)id;
        points[count].area = slot[5];
        points[count].x = (uint16_t)x;
        points[count].y = (uint16_t)y;
        count++;
    }
    return (int)count;
}

int nt01_nvt_decode_points(const uint8_t *report, size_t bytes,
                           unsigned width, unsigned height,
                           struct nt01_nvt_point *points, size_t capacity) {
    if (!width || !height) return NT01_NVT_ERR_PARAM;
    const unsigned abs_x = width <= 4095u ? width * 10u : width;
    const unsigned abs_y = height <= 4095u ? height * 10u : height;
    int count = nt01_nvt_decode_points_ex(report, bytes, abs_x, abs_y, 0xF1u, points, capacity);
    if (count > 0 && width <= 4095u && height <= 4095u) {
        for (int i = 0; i < count; ++i) {
            points[i].x = (uint16_t)(points[i].x / 10u);
            points[i].y = (uint16_t)(points[i].y / 10u);
            if (points[i].x >= width) points[i].x = (uint16_t)(width - 1u);
            if (points[i].y >= height) points[i].y = (uint16_t)(height - 1u);
        }
    }
    return count;
}

int nt01_nvt_decode_pen(const uint8_t *report, size_t bytes, struct nt01_nvt_pen *out) {
    if (!report || !out || bytes < NT01_NVT_PEN_OFFSET + NT01_NVT_PEN_LEN)
        return NT01_NVT_ERR_PARAM;
    const uint8_t *p = report + NT01_NVT_PEN_OFFSET;
    memset(out, 0, sizeof(*out));
    out->format_id = p[0];
    if (p[0] != 0x01u) return 0;

    uint16_t x = (uint16_t)(((uint16_t)p[1] << 8) | p[2]);
    uint16_t y = (uint16_t)(((uint16_t)p[3] << 8) | p[4]);
    uint16_t pressure = (uint16_t)(((uint16_t)p[5] << 8) | p[6]);
    int8_t tx = (int8_t)p[7];
    int8_t ty = (int8_t)p[8];

    if (x > NT01_NVT_PEN_MAX_X) x = NT01_NVT_PEN_MAX_X;
    if (y > NT01_NVT_PEN_MAX_Y) y = NT01_NVT_PEN_MAX_Y;
    if (pressure > NT01_NVT_PEN_MAX_PRESSURE) pressure = NT01_NVT_PEN_MAX_PRESSURE;
    if (tx > NT01_NVT_PEN_MAX_TILT) tx = NT01_NVT_PEN_MAX_TILT;
    if (tx < -NT01_NVT_PEN_MAX_TILT) tx = -NT01_NVT_PEN_MAX_TILT;
    if (ty > NT01_NVT_PEN_MAX_TILT) ty = NT01_NVT_PEN_MAX_TILT;
    if (ty < -NT01_NVT_PEN_MAX_TILT) ty = -NT01_NVT_PEN_MAX_TILT;

    out->x = x;
    out->y = y;
    out->pressure = pressure;
    out->tilt_x = tx;
    out->tilt_y = ty;
    out->distance = (uint16_t)(((uint16_t)p[9] << 8) | p[10]);
    out->btn1 = p[11] & 0x01u;
    out->btn2 = (p[11] >> 1) & 0x01u;
    out->battery = p[12];
    return 1;
}
