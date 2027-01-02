/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* AudioReach / APM GPR packet builders for NT01 audio. Capture runs only in an opt-in transport test.
 * Topology: GLINK "adsp_apps" (24-byte GPR header, APPS=3 -> ADSP=2, src_port=0x2001):
 *   SG_SPEAKER (0x4005): TDM_SINK (0x0700100E, iid 0x6051) on LPAIF_MAIN(0) TDM_PRIMARY(0),
 *     4 slots x 32-bit @ 48 kHz, slot_mask=0x0f, internal sync, MSB-aligned samples.
 *   SG_PLAY (0x4001): WR_SHMEM (0x6001) -> PCM_DEC (0x6002) -> PCM_CNV (0x6003) -> TDM_SINK (0x6051).
 * Derived from the UniXNU SM8650 AudioReach packet format (PadAudioReach.c).
 */
#ifndef NT01_AUDIOREACH_H
#define NT01_AUDIOREACH_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define NT01_GPR_HEADER_BYTES     24u
#define NT01_GPR_DOMAIN_ADSP      2u
#define NT01_GPR_DOMAIN_APPS      3u
#define NT01_AR_PORT              0x2001u  /* our GPR src_port */

#define NT01_AR_CAPTURE_PORT      0x2003u  /* independent from playback and PRM */
#define NT01_AR_APM_IID           1u
#define NT01_AR_PRM_IID           2u
#define NT01_AR_OP_GRAPH_OPEN     0x01001000u
#define NT01_AR_OP_GRAPH_PREPARE  0x01001001u
#define NT01_AR_OP_GRAPH_START    0x01001002u
#define NT01_AR_OP_GRAPH_STOP     0x01001003u
#define NT01_AR_OP_GRAPH_CLOSE    0x01001004u
#define NT01_AR_OP_SET_CFG        0x01001006u
#define NT01_AR_OP_MEM_MAP        0x0100100Cu
#define NT01_AR_OP_MEM_UNMAP      0x0100100Du
#define NT01_AR_OP_MEM_MAP_DONE   0x02001001u
#define NT01_AR_OP_WRITE          0x0400100Au
#define NT01_AR_OP_WRITE_DONE     0x05001004u
#define NT01_AR_OP_READ           0x0400100Bu
#define NT01_AR_OP_READ_DONE      0x05001005u
#define NT01_GPR_OP_BASIC_RESULT  0x02001005u
#define NT01_GPR_OP_APM_GET_SPF_STATE 0x01001021u
#define NT01_GPR_OP_APM_SPF_STATE 0x02001007u

#define NT01_AR_MOD_WR_SHMEM      0x07001000u
#define NT01_AR_MOD_RD_SHMEM      0x07001001u
#define NT01_AR_MOD_PCM_CNV       0x07001003u
#define NT01_AR_MOD_PCM_ENC       0x07001004u
#define NT01_AR_MOD_PCM_DEC       0x07001005u
#define NT01_AR_MOD_TDM_SINK      0x0700100Eu
#define NT01_AR_MOD_CODEC_SOURCE  0x07001024u

#define NT01_AR_SG_PLAY           0x4001u
#define NT01_AR_SG_SPEAKER        0x4005u
#define NT01_AR_IID_PLAY_SHMEM    0x6001u
#define NT01_AR_IID_PLAY_DEC      0x6002u
#define NT01_AR_IID_PLAY_CNV      0x6003u
#define NT01_AR_IID_SPEAKER_TDM   0x6051u

#define NT01_AR_SG_MIC            0x4007u
#define NT01_AR_SG_CAPTURE        0x4003u
#define NT01_AR_IID_MIC_DMA       0x6070u
#define NT01_AR_IID_CAP_CNV       0x6022u
#define NT01_AR_IID_CAP_ENC       0x6023u
#define NT01_AR_IID_CAP_SHMEM     0x6024u

#define NT01_AR_RATE              48000u
#define NT01_AR_TDM_SLOTS         4u
#define NT01_AR_TDM_BITS          32u
#define NT01_AR_TDM_SLOT_MASK     0x0fu
#define NT01_AR_TDM_DEFAULT_LANE_MASK  2u
#define NT01_AR_TDM_DEFAULT_SYNC_MODE  0u
#define NT01_AR_TDM_DEFAULT_DATA_DELAY 0u
#define NT01_AR_MAX_PACKET        512u

#define NT01_AR_CAPTURE_BITS         16u
#define NT01_AR_CAPTURE_CHANNELS     1u
#define NT01_AR_CAPTURE_PERIOD_BYTES ((NT01_AR_RATE / 100u) * NT01_AR_CAPTURE_CHANNELS * (NT01_AR_CAPTURE_BITS / 8u))

/* An explicit DMA request, recorded by the caller only for a buffer it owns.
 * The capture actor must use memory distinct from playback and a fresh
 * nonzero token for each in-flight read, including across stop/start. */
typedef struct {
    uint64_t address;
    uint32_t token, handle, bytes;
} Nt01ArCaptureRead;

typedef struct {
    uint64_t address, timestamp_us_bits;
    uint32_t token, handle, status;
    uint32_t bytes, offset, flags, metadata_bytes;
} Nt01ArCaptureDone;

typedef struct {
    uint32_t opcode, token, src_port, dst_port;
    uint32_t result_opcode, status;
    uint32_t handle;
    uint64_t address;
} Nt01ArAnswer;

enum {
    Nt01ArBad = -1,
    Nt01ArUnknown = 0,
    Nt01ArBasicResult = 1,
    Nt01ArMapped = 2,
    Nt01ArWriteDone = 3,
    Nt01ArFrameworkState = 4,
};

uint32_t nt01_ar_spf_query(uint8_t *out, uint32_t capacity, uint32_t token);
uint32_t nt01_ar_open_speaker_device(uint8_t *out, uint32_t capacity, uint32_t token);
/* Send these SET_CFG commands in order: interface, lane, then remaining device parameters. */
uint32_t nt01_ar_config_speaker_interface(uint8_t *out, uint32_t capacity, uint32_t token,
                                          uint16_t sync_mode, uint16_t data_delay);
uint32_t nt01_ar_config_speaker_lane(uint8_t *out, uint32_t capacity, uint32_t token,
                                     uint16_t lane_mask);
uint32_t nt01_ar_config_speaker_device(uint8_t *out, uint32_t capacity, uint32_t token);
uint32_t nt01_ar_open_playback_stream(uint8_t *out, uint32_t capacity, uint32_t token);
uint32_t nt01_ar_config_playback_stream(uint8_t *out, uint32_t capacity, uint32_t token);
uint32_t nt01_ar_config_playback_shmem(uint8_t *out, uint32_t capacity, uint32_t token);
uint32_t nt01_ar_graph_cmd(uint8_t *out, uint32_t capacity, uint32_t token, uint32_t opcode, uint32_t sg);
uint32_t nt01_ar_map(uint8_t *out, uint32_t capacity, uint32_t token, uint64_t address, uint32_t bytes);
uint32_t nt01_ar_unmap(uint8_t *out, uint32_t capacity, uint32_t token, uint32_t handle);
uint32_t nt01_ar_write(uint8_t *out, uint32_t capacity, uint32_t token, uint64_t address, uint32_t handle, uint32_t bytes);
int nt01_ar_parse(const uint8_t *in, uint32_t length, Nt01ArAnswer *a);

/* Capture wire builders only: no codec power, no graph activation or input ABI.
 * The caller supplies the one-based RXTX interface encoding and one active
 * channel bit. TX-3 encodes as 4 in the reference ABI; that needs NT01 runtime
 * qualification before enabling capture. */
uint32_t nt01_ar_open_mic_device(uint8_t *out, uint32_t capacity, uint32_t token);
uint32_t nt01_ar_config_mic_device(uint8_t *out, uint32_t capacity, uint32_t token,
                                   uint32_t intf_index, uint32_t channel_mask);
uint32_t nt01_ar_open_capture_stream(uint8_t *out, uint32_t capacity, uint32_t token);
uint32_t nt01_ar_config_capture_stream(uint8_t *out, uint32_t capacity, uint32_t token);
uint32_t nt01_ar_config_capture_shmem(uint8_t *out, uint32_t capacity, uint32_t token);
uint32_t nt01_ar_read_capture(uint8_t *out, uint32_t capacity, const Nt01ArCaptureRead *read);
/* Return 1 only for a complete READ_DONE V2 directed to this capture client. */
int nt01_ar_parse_capture_done(const uint8_t *in, uint32_t length, Nt01ArCaptureDone *done);
/* Invalidate the matched DMA buffer in the caller before CPU reads; dma starts
 * at the submitted address, and stereo is separate storage for interleaved
 * signed samples. Return frames copied; zero leaves the destination untouched. */
uint32_t nt01_ar_copy_capture_stereo(const Nt01ArCaptureRead *read, const Nt01ArCaptureDone *done,
                                     const uint8_t *dma, uint32_t dma_bytes, int16_t *stereo, uint32_t capacity_frames);

#ifdef __cplusplus
}
#endif

#endif  /* NT01_AUDIOREACH_H */
