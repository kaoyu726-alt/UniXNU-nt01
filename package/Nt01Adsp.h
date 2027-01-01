/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* SM8650 ADSP GLINK channel registration and send interface for NT01. */
#ifndef NT01_ADSP_H
#define NT01_ADSP_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define NT01_ADSP_MAX_MESSAGE 480u

typedef struct Nt01AdspChannel Nt01AdspChannel;

typedef struct {
    void (*state)(void *context, int up);
    void (*receive)(void *context, const uint8_t *data, uint32_t length);
} Nt01AdspClient;

/* Call once before client probes (e.g. battery) so channels can register before ADSP boots. */
void nt01_adsp_prepare(void);

/* Launch ADSP bring-up worker when boot-arg adsp=1 (survey) or adsp=2 (boot + GLINK). */
void nt01_adsp_probe(void);

/* Register a named GLINK channel (up to 6 channels). Returns NULL on failure. */
Nt01AdspChannel *nt01_adsp_channel(const char *name, uint32_t intent_size, uint32_t intent_count,
                                   int initiator, const Nt01AdspClient *client, void *context);

/* Queue one message onto an open channel (non-blocking). Returns 0 on success. */
int nt01_adsp_send(Nt01AdspChannel *channel, const void *data, uint32_t length);

/* An odd epoch is up. Timed messages are sent only in the supplied up epoch
 * and before the absolute mach deadline. Zero return means enqueued, not sent. */
uint64_t nt01_adsp_channel_epoch(const Nt01AdspChannel *channel);
int nt01_adsp_send_until(Nt01AdspChannel *channel, const void *data, uint32_t length,
                         uint64_t epoch, uint64_t deadline);

extern volatile int32_t nt01_adsp_stats[16];
extern char nt01_adsp_text[96];

#ifdef __cplusplus
}
#endif

#endif  /* NT01_ADSP_H */
