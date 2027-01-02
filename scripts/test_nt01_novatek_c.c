/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#include "Nt01Novatek.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

struct mock_bus {
    uint32_t page, live_buf, target[4];
    unsigned now_ms, boot_ms, engine_ms, boots, engines, ready_at, succeed_at;
};

static void mock_delay(void *ctx, unsigned ms) {
    ((struct mock_bus *)ctx)->now_ms += ms;
}

static int mock_xfer(void *ctx, const uint8_t *tx, uint8_t *rx, size_t len) {
    struct mock_bus *m = ctx;
    if (tx[0] == 0xffu) {
        assert(!rx && len == 3u);
        m->page = ((uint32_t)tx[1] << 15) | ((uint32_t)tx[2] << 7);
        return 0;
    }
    const uint32_t addr = m->page | (tx[0] & 0x7fu);
    const int ready = m->succeed_at && m->boots >= m->succeed_at;
    if (rx) {
        memset(rx, 0, len);
        if (addr == NT01_NVT_EVENT_BUF_CASCADE + NT01_NVT_EVENT_RESET_COMP ||
            (ready && addr == m->live_buf + NT01_NVT_EVENT_RESET_COMP)) {
            assert(m->ready_at && m->now_ms >= m->ready_at + 5u);
            rx[2] = NT01_NVT_RESET_STATE_INIT;
        }
        if (ready && addr == m->live_buf + NT01_NVT_EVENT_FWINFO) {
            rx[2] = 0x11u;
            rx[3] = 0xeeu;
        }
        return 0;
    }
    if (addr == NT01_NVT_ENG_RST_ADDR) {
        assert(len == 2u && tx[1] == 0x5au);
        m->engines++;
        m->engine_ms = m->now_ms;
    } else if (addr == NT01_NVT_SWRST_SIF) {
        assert(len == 2u && tx[1] == 0x69u);
        if (m->engines) assert(m->now_ms >= m->engine_ms + 11u);
        m->boots++;
        m->boot_ms = m->now_ms;
    } else if (addr == NT01_NVT_ILM_DES) {
        assert(m->boots && m->now_ms >= m->boot_ms + 5u);
    } else if (addr == NT01_NVT_EVENT_BUF + NT01_NVT_EVENT_RESET_COMP ||
               addr == NT01_NVT_EVENT_BUF_CASCADE + NT01_NVT_EVENT_RESET_COMP) {
        assert(m->boots <= sizeof(m->target) / sizeof(*m->target));
        assert(len == 8u && m->boots);
        m->target[m->boots - 1u] = addr - NT01_NVT_EVENT_RESET_COMP;
    } else if (addr == NT01_NVT_BOOT_RDY) {
        assert(tx[1] == 1u);
        m->ready_at = m->now_ms;
    }
    return 0;
}

static int download(struct mock_bus *mock, struct nt01_nvt_chip *chip,
                    struct nt01_nvt_dl_diag *diag) {
    const uint8_t image[0x40] = {
        [0x00] = 0x30, [0x05] = 0x01, [0x08] = 1,
        [0x0c] = 0x32, [0x11] = 0x02, [0x14] = 1,
    };
    uint8_t scratch[64], rx[64];
    const struct nt01_nvt_bus bus = {mock_xfer, mock_delay, mock};
    const uint32_t previous_buf = chip->event_buf;
    assert(nt01_nvt_chip_init(chip, &bus, scratch, sizeof(scratch), rx, sizeof(rx)) == NT01_NVT_OK);
    if (previous_buf) chip->event_buf = previous_buf;
    return nt01_nvt_download_firmware(chip, image, sizeof(image), diag);
}

int main(void) {
    struct nt01_nvt_chip chip = {0};
    struct nt01_nvt_dl_diag diag;
    struct mock_bus m = {.succeed_at = 2, .live_buf = NT01_NVT_EVENT_BUF};
    assert(download(&m, &chip, &diag) == NT01_NVT_OK);
    assert(m.boots == 2 && m.engines == 1 && diag.attempt == 2 && diag.stage == 0);
    assert(m.target[0] == NT01_NVT_EVENT_BUF && m.target[1] == NT01_NVT_EVENT_BUF_CASCADE);
    assert(chip.event_buf == NT01_NVT_EVENT_BUF);

    m = (struct mock_bus){0};
    chip.event_buf = NT01_NVT_EVENT_BUF_CASCADE;
    assert(download(&m, &chip, &diag) == NT01_NVT_ERR_TIMEOUT);
    assert(m.boots == 3 && m.engines == 2 && diag.attempt == 3 && diag.stage == 8);
    assert(m.target[0] == NT01_NVT_EVENT_BUF && m.target[2] == NT01_NVT_EVENT_BUF);
    assert(chip.event_buf == NT01_NVT_EVENT_BUF);
    m.succeed_at = 4;
    m.live_buf = NT01_NVT_EVENT_BUF;
    assert(download(&m, &chip, &diag) == NT01_NVT_OK);
    assert(m.target[3] == NT01_NVT_EVENT_BUF && diag.attempt == 1);

    m = (struct mock_bus){.succeed_at = 1, .live_buf = NT01_NVT_EVENT_BUF_CASCADE};
    assert(download(&m, &chip, &diag) == NT01_NVT_OK);
    assert(m.boots == 1 && m.engines == 0 && chip.event_buf == NT01_NVT_EVENT_BUF_CASCADE);
    puts("PASS Novatek: 3 cases (cold retry, exhausted retry then recovery, valid alternate buffer)");
    return 0;
}
