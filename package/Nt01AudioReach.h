/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* AudioReach / APM GPR packet builders and reply parser for NT01 speaker playback.
 * Topology: GLINK "adsp_apps" (24-byte GPR header, APPS=3 -> ADSP=2, src_port=0x2001):
 *   SG_SPEAKER (0x4005): TDM_SINK (0x0700100E, iid 0x6051) on LPAIF_MAIN(0) TDM_PRIMARY(0),
 *     4 slots x 32-bit @ 48 kHz, slot_mask=0x0f, long sync, internal sync, MSB align.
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
#define NT01_GPR_OP_BASIC_RESULT  0x02001005u
#define NT01_GPR_OP_APM_GET_SPF_STATE 0x01001021u
#define NT01_GPR_OP_APM_SPF_STATE 0x02001007u

#define NT01_AR_MOD_WR_SHMEM      0x07001000u
#define NT01_AR_MOD_PCM_CNV       0x07001003u
#define NT01_AR_MOD_PCM_DEC       0x07001005u
#define NT01_AR_MOD_TDM_SINK      0x0700100Eu

#define NT01_AR_SG_PLAY           0x4001u
#define NT01_AR_SG_SPEAKER        0x4005u
#define NT01_AR_IID_PLAY_SHMEM    0x6001u
#define NT01_AR_IID_PLAY_DEC      0x6002u
#define NT01_AR_IID_PLAY_CNV      0x6003u
#define NT01_AR_IID_SPEAKER_TDM   0x6051u

#define NT01_AR_RATE              48000u
#define NT01_AR_TDM_SLOTS         4u
#define NT01_AR_TDM_BITS          32u
#define NT01_AR_TDM_SLOT_MASK     0x0fu
#define NT01_AR_TDM_DEFAULT_LANE_MASK  2u
#define NT01_AR_TDM_DEFAULT_SYNC_MODE  0u
#define NT01_AR_TDM_DEFAULT_DATA_DELAY 0u
#define NT01_AR_MAX_PACKET        512u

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

#ifdef __cplusplus
}
#endif

#endif  /* NT01_AUDIOREACH_H */
