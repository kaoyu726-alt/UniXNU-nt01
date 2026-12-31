/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Off-by-default live 3-line diagnostic HUD for NT01 (toggled via VolUp+VolDown ~0.9s). */
#ifndef NT01_DIAG_OVERLAY_H
#define NT01_DIAG_OVERLAY_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define NT01_DIAG_HUD_X0 48u
#define NT01_DIAG_HUD_Y0 64u
#define NT01_DIAG_HUD_W  1400u
#define NT01_DIAG_HUD_H  110u

extern volatile uint32_t nt01_diag_overlay_enabled;
extern volatile uint32_t nt01_diag_overlay_swap_gen;

void nt01_diag_overlay_toggle(void);
void nt01_diag_fill_lines(char l1[128], char l2[128], char l3[128], char l4[128]);
void nt01_diag_overlay_draw_lines(volatile void *fb, uint64_t fb_bytes, uint64_t fb_stride,
                                  uint32_t phys_w, uint32_t phys_h, unsigned rot,
                                  const char *l1, const char *l2, const char *l3, const char *l4);
void nt01_diag_overlay_render(volatile void *fb, uint64_t fb_bytes, uint64_t fb_stride,
                              uint32_t phys_w, uint32_t phys_h, unsigned rot);

#ifdef __cplusplus
}
#endif

#endif /* NT01_DIAG_OVERLAY_H */
