/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Off-by-default 3-line live diagnostic HUD rendered directly onto the NT01 GOP framebuffer. */
#include "Nt01DiagOverlay.h"

#include <stddef.h>

volatile uint32_t nt01_diag_overlay_enabled = 0u;
volatile uint32_t nt01_diag_overlay_swap_gen = 0u;
static volatile uint32_t g_hud_busy = 0u;

static const uint8_t kFont5x7[64][5] = {
    {0x00u, 0x00u, 0x00u, 0x00u, 0x00u}, /* ' ' */
    {0x00u, 0x00u, 0x5Fu, 0x00u, 0x00u}, /* '!' */
    {0x00u, 0x07u, 0x00u, 0x07u, 0x00u}, /* '"' */
    {0x14u, 0x7Fu, 0x14u, 0x7Fu, 0x14u}, /* '#' */
    {0x24u, 0x2Au, 0x7Fu, 0x2Au, 0x12u}, /* '$' */
    {0x23u, 0x13u, 0x08u, 0x64u, 0x62u}, /* '%' */
    {0x36u, 0x49u, 0x55u, 0x22u, 0x50u}, /* '&' */
    {0x00u, 0x05u, 0x03u, 0x00u, 0x00u}, /* '\'' */
    {0x00u, 0x1Cu, 0x22u, 0x41u, 0x00u}, /* '(' */
    {0x00u, 0x41u, 0x22u, 0x1Cu, 0x00u}, /* ')' */
    {0x14u, 0x08u, 0x3Eu, 0x08u, 0x14u}, /* '*' */
    {0x08u, 0x08u, 0x3Eu, 0x08u, 0x08u}, /* '+' */
    {0x00u, 0x50u, 0x30u, 0x00u, 0x00u}, /* ',' */
    {0x08u, 0x08u, 0x08u, 0x08u, 0x08u}, /* '-' */
    {0x00u, 0x60u, 0x60u, 0x00u, 0x00u}, /* '.' */
    {0x20u, 0x10u, 0x08u, 0x04u, 0x02u}, /* '/' */
    {0x3Eu, 0x51u, 0x49u, 0x45u, 0x3Eu}, /* '0' */
    {0x00u, 0x42u, 0x7Fu, 0x40u, 0x00u}, /* '1' */
    {0x42u, 0x61u, 0x51u, 0x49u, 0x46u}, /* '2' */
    {0x21u, 0x41u, 0x45u, 0x4Bu, 0x31u}, /* '3' */
    {0x18u, 0x14u, 0x12u, 0x7Fu, 0x10u}, /* '4' */
    {0x27u, 0x45u, 0x45u, 0x45u, 0x39u}, /* '5' */
    {0x3Cu, 0x4Au, 0x49u, 0x49u, 0x30u}, /* '6' */
    {0x01u, 0x71u, 0x09u, 0x05u, 0x03u}, /* '7' */
    {0x36u, 0x49u, 0x49u, 0x49u, 0x36u}, /* '8' */
    {0x06u, 0x49u, 0x49u, 0x29u, 0x1Eu}, /* '9' */
    {0x00u, 0x36u, 0x36u, 0x00u, 0x00u}, /* ':' */
    {0x00u, 0x56u, 0x36u, 0x00u, 0x00u}, /* ';' */
    {0x08u, 0x14u, 0x22u, 0x41u, 0x00u}, /* '<' */
    {0x14u, 0x14u, 0x14u, 0x14u, 0x14u}, /* '=' */
    {0x00u, 0x41u, 0x22u, 0x14u, 0x08u}, /* '>' */
    {0x02u, 0x01u, 0x51u, 0x09u, 0x06u}, /* '?' */
    {0x32u, 0x49u, 0x79u, 0x41u, 0x3Eu}, /* '@' */
    {0x7Eu, 0x11u, 0x11u, 0x11u, 0x7Eu}, /* 'A' */
    {0x7Fu, 0x49u, 0x49u, 0x49u, 0x36u}, /* 'B' */
    {0x3Eu, 0x41u, 0x41u, 0x41u, 0x22u}, /* 'C' */
    {0x7Fu, 0x41u, 0x41u, 0x22u, 0x1Cu}, /* 'D' */
    {0x7Fu, 0x49u, 0x49u, 0x49u, 0x41u}, /* 'E' */
    {0x7Fu, 0x09u, 0x09u, 0x09u, 0x01u}, /* 'F' */
    {0x3Eu, 0x41u, 0x49u, 0x49u, 0x7Au}, /* 'G' */
    {0x7Fu, 0x08u, 0x08u, 0x08u, 0x7Fu}, /* 'H' */
    {0x00u, 0x41u, 0x7Fu, 0x41u, 0x00u}, /* 'I' */
    {0x20u, 0x40u, 0x41u, 0x3Fu, 0x01u}, /* 'J' */
    {0x7Fu, 0x08u, 0x14u, 0x22u, 0x41u}, /* 'K' */
    {0x7Fu, 0x40u, 0x40u, 0x40u, 0x40u}, /* 'L' */
    {0x7Fu, 0x02u, 0x0Cu, 0x02u, 0x7Fu}, /* 'M' */
    {0x7Fu, 0x04u, 0x08u, 0x10u, 0x7Fu}, /* 'N' */
    {0x3Eu, 0x41u, 0x41u, 0x41u, 0x3Eu}, /* 'O' */
    {0x7Fu, 0x09u, 0x09u, 0x09u, 0x06u}, /* 'P' */
    {0x3Eu, 0x41u, 0x51u, 0x21u, 0x5Eu}, /* 'Q' */
    {0x7Fu, 0x09u, 0x19u, 0x29u, 0x46u}, /* 'R' */
    {0x46u, 0x49u, 0x49u, 0x49u, 0x31u}, /* 'S' */
    {0x01u, 0x01u, 0x7Fu, 0x01u, 0x01u}, /* 'T' */
    {0x3Fu, 0x40u, 0x40u, 0x40u, 0x3Fu}, /* 'U' */
    {0x1Fu, 0x20u, 0x40u, 0x20u, 0x1Fu}, /* 'V' */
    {0x3Fu, 0x40u, 0x38u, 0x40u, 0x3Fu}, /* 'W' */
    {0x63u, 0x14u, 0x08u, 0x14u, 0x63u}, /* 'X' */
    {0x07u, 0x08u, 0x70u, 0x08u, 0x07u}, /* 'Y' */
    {0x61u, 0x51u, 0x49u, 0x45u, 0x43u}, /* 'Z' */
    {0x00u, 0x7Fu, 0x41u, 0x41u, 0x00u}, /* '[' */
    {0x02u, 0x04u, 0x08u, 0x10u, 0x20u}, /* '\\' */
    {0x00u, 0x41u, 0x41u, 0x7Fu, 0x00u}, /* ']' */
    {0x04u, 0x02u, 0x01u, 0x02u, 0x04u}, /* '^' */
    {0x40u, 0x40u, 0x40u, 0x40u, 0x40u}, /* '_' */
};

void nt01_diag_overlay_toggle(void) {
    (void)__atomic_xor_fetch(&nt01_diag_overlay_enabled, 1u, __ATOMIC_ACQ_REL);
}

static inline void put_logical_px(volatile uint8_t *dst, uint64_t stride,
                                  uint32_t phys_w, uint32_t phys_h, unsigned rot,
                                  uint32_t lx, uint32_t ly, uint32_t color) {
    uint32_t px, py;
    if (rot == 1u) {
        px = (phys_w - 1u) - ly;
        py = lx;
    } else if (rot == 3u) {
        px = ly;
        py = (phys_h - 1u) - lx;
    } else {
        px = lx;
        py = ly;
    }
    if (px >= phys_w || py >= phys_h) return;
    *(volatile uint32_t *)(dst + stride * (uint64_t)py + (uint64_t)px * 4u) = color;
}

static int line_pixel_hit(const char *text, size_t len, uint32_t rx, uint32_t ry) {
    if (!text || ry >= 14u) return 0;
    const uint32_t char_idx = rx / 12u;
    const uint32_t cx = rx % 12u;
    if (char_idx >= len || cx >= 10u) return 0;
    unsigned code = (unsigned)(uint8_t)text[char_idx];
    if (code >= (unsigned)'a' && code <= (unsigned)'z') code -= 32u;
    if (code < 0x20u || code > 0x5Fu) code = (unsigned)'?';
    const uint32_t col = cx >> 1;
    const uint32_t row = ry >> 1;
    return (kFont5x7[code - 0x20u][col] >> row) & 1u;
}

static size_t hud_str_len(const char *s, size_t cap) {
    if (!s) return 0u;
    size_t n = 0u;
    while (n < cap && s[n] != '\0') ++n;
    return n;
}

void nt01_diag_overlay_draw_lines(volatile void *fb, uint64_t fb_bytes, uint64_t fb_stride,
                                  uint32_t phys_w, uint32_t phys_h, unsigned rot,
                                  const char *l1, const char *l2, const char *l3, const char *l4) {
    if (!fb || phys_w == 0u || phys_h == 0u) return;
    if (fb_stride < (uint64_t)phys_w * 4u) return;
    if (fb_stride * (uint64_t)(phys_h - 1u) + (uint64_t)phys_w * 4u > fb_bytes) return;

    const int swapped = (rot == 1u || rot == 3u);
    const uint32_t log_w = swapped ? phys_h : phys_w;
    const uint32_t log_h = swapped ? phys_w : phys_h;
    if (log_w <= 64u || log_h <= 80u) return;

    const uint32_t x0 = NT01_DIAG_HUD_X0;
    const uint32_t y0 = NT01_DIAG_HUD_Y0;
    uint32_t box_w = NT01_DIAG_HUD_W;
    if (box_w > log_w - 64u) box_w = log_w - 64u;
    uint32_t box_h = NT01_DIAG_HUD_H;
    if (box_h > log_h - 80u) box_h = log_h - 80u;
    if (box_w < 24u || box_h < 96u) return;

    const uint32_t max_chars = (box_w - 18u) / 12u;
    const size_t n1 = hud_str_len(l1, max_chars);
    const size_t n2 = hud_str_len(l2, max_chars);
    const size_t n3 = hud_str_len(l3, max_chars);
    const size_t n4 = hud_str_len(l4, max_chars);

    volatile uint8_t *dst = (volatile uint8_t *)fb;
    const uint32_t bg = 0xFF0A1018u;
    const uint32_t border = 0xFF00D8FFu;
    for (uint32_t dy = 0u; dy < box_h; ++dy) {
        const int is_border_y = (dy < 2u || dy + 2u >= box_h);
        const char *row_text = NULL;
        size_t row_len = 0u;
        uint32_t row_y = 0u;
        uint32_t row_fg = 0xFFFFFFFFu;
        if (dy >= 12u && dy < 26u) {
            row_text = l1;
            row_len = n1;
            row_y = dy - 12u;
            row_fg = 0xFFFFFFFFu;
        } else if (dy >= 34u && dy < 48u) {
            row_text = l2;
            row_len = n2;
            row_y = dy - 34u;
            row_fg = 0xFFFFFFFFu;
        } else if (dy >= 56u && dy < 70u) {
            row_text = l3;
            row_len = n3;
            row_y = dy - 56u;
            row_fg = 0xFFFFFF90u;
        } else if (dy >= 78u && dy < 92u) {
            row_text = l4;
            row_len = n4;
            row_y = dy - 78u;
            row_fg = 0xFF90FFB0u;
        }
        for (uint32_t dx = 0u; dx < box_w; ++dx) {
            uint32_t color = bg;
            if (is_border_y || dx < 2u || dx + 2u >= box_w) {
                color = border;
            } else if (row_text && dx >= 10u &&
                       line_pixel_hit(row_text, row_len, dx - 10u, row_y)) {
                color = row_fg;
            }
            put_logical_px(dst, fb_stride, phys_w, phys_h, rot, x0 + dx, y0 + dy, color);
        }
    }
}

void nt01_diag_overlay_render(volatile void *fb, uint64_t fb_bytes, uint64_t fb_stride,
                              uint32_t phys_w, uint32_t phys_h, unsigned rot) {
    if (__atomic_exchange_n(&g_hud_busy, 1u, __ATOMIC_ACQ_REL) != 0u) return;
    char l1[128];
    char l2[128];
    char l3[128];
    char l4[128];
    l1[0] = '\0';
    l2[0] = '\0';
    l3[0] = '\0';
    l4[0] = '\0';
    nt01_diag_fill_lines(l1, l2, l3, l4);
    nt01_diag_overlay_draw_lines(fb, fb_bytes, fb_stride, phys_w, phys_h, rot, l1, l2, l3, l4);
    __atomic_store_n(&g_hud_busy, 0u, __ATOMIC_RELEASE);
}
