/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#include "Nt01AudioReach.h"

#define NT01_PARAM_HEADER 16u
#define NT01_CMD_HEADER   16u
#define NT01_PARAM_SG_CONFIG        0x08001001u
#define NT01_PARAM_CONTAINER_CONFIG 0x08001000u
#define NT01_PARAM_MODULE_LIST      0x08001002u
#define NT01_PARAM_MODULE_PROP      0x08001003u
#define NT01_PARAM_MODULE_CONN      0x08001004u
#define NT01_PARAM_SG_LIST          0x08001005u
#define NT01_PARAM_PCM_OUTPUT       0x08001008u
#define NT01_PARAM_MEDIA_FORMAT     0x0800100Cu
#define NT01_PROP_SG_PERF           0x0800100Eu
#define NT01_PROP_SG_DIRECTION      0x0800100Fu
#define NT01_PROP_SG_SCENARIO       0x08001010u
#define NT01_PROP_CONT_CAPS         0x08001011u
#define NT01_PROP_CONT_POS          0x08001012u
#define NT01_PROP_CONT_STACK        0x08001013u
#define NT01_PROP_CONT_DOMAIN       0x08001014u
#define NT01_PROP_PORT_INFO         0x08001015u
#define NT01_PARAM_HW_EP_MF         0x08001017u
#define NT01_PARAM_FRAME_SIZE_FACTOR 0x08001018u
#define NT01_PARAM_TDM_INTF         0x0800101Bu
#define NT01_PARAM_TDM_LANE         0x0800106Au
#define NT01_PARAM_HW_INTF_CLK      0x0800113Cu
#define NT01_PARAM_HW_EP_POWER_MODE 0x08001176u
#define NT01_CONTAINER_GC           0x0B001001u
#define NT01_MEDIA_PCM              0x09001000u
#define NT01_PERF_LOW_LATENCY       2u
#define NT01_DIR_TX                 1u
#define NT01_DIR_RX                 2u
#define NT01_SCENARIO_PLAYBACK      1u
#define NT01_POS_STREAM             1u
#define NT01_DOMAIN_ADSP            2u
#define NT01_STACK_BYTES            8192u
#define NT01_OUT_PORT               1u
#define NT01_IN_PORT                2u
#define NT01_LPAIF_MAIN             0u
#define NT01_TDM_SECONDARY          1u
#define NT01_TDM_SYNC_SRC_INTERNAL  1u
#define NT01_TDM_LONG_SYNC_MODE     1u
#define NT01_TDM_LANE_MASK          2u
#define NT01_TDM_CLK_FREQ           6144000u
#define NT01_INTERLEAVED            1u
#define NT01_DEINTERLEAVED_UNPACKED 3u

typedef struct {
    uint8_t *p;
    uint32_t n;
    uint32_t cap;
    int bad;
} Nt01W;

static void put8(Nt01W *w, uint32_t v) {
    if (w->n + 1u > w->cap) { w->bad = 1; return; }
    w->p[w->n++] = (uint8_t)v;
}
static void put16(Nt01W *w, uint32_t v) { put8(w, v); put8(w, v >> 8u); }
static void put32(Nt01W *w, uint32_t v) { put16(w, v); put16(w, v >> 16u); }
static void pad_to(Nt01W *w, uint32_t end) { while (!w->bad && w->n < end) put8(w, 0); }
static uint32_t align8(uint32_t v) { return (v + 7u) & ~7u; }
static uint32_t le32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8u) | ((uint32_t)p[2] << 16u) | ((uint32_t)p[3] << 24u);
}
static void set32(Nt01W *w, uint32_t at, uint32_t v) {
    if (at + 4u <= w->n) {
        w->p[at] = (uint8_t)v;
        w->p[at + 1u] = (uint8_t)(v >> 8u);
        w->p[at + 2u] = (uint8_t)(v >> 16u);
        w->p[at + 3u] = (uint8_t)(v >> 24u);
    }
}

static void begin(Nt01W *w, uint8_t *out, uint32_t capacity, uint32_t dst, uint32_t token, uint32_t opcode) {
    w->p = out;
    w->n = 0;
    w->cap = capacity < NT01_AR_MAX_PACKET ? capacity : NT01_AR_MAX_PACKET;
    w->bad = (!out || !capacity) ? 1 : 0;
    if (w->bad) return;
    put32(w, 0);
    put32(w, NT01_GPR_DOMAIN_ADSP | (NT01_GPR_DOMAIN_APPS << 8u));
    put32(w, NT01_AR_PORT);
    put32(w, dst);
    put32(w, token);
    put32(w, opcode);
}

static uint32_t finish(Nt01W *w) {
    if (w->bad || w->n > NT01_AR_MAX_PACKET) return 0;
    set32(w, 0, (0u & 0xfu) | ((NT01_GPR_HEADER_BYTES / 4u) << 4u) | (w->n << 8u));
    return w->n;
}

static uint32_t cmd_payload_start(Nt01W *w) {
    uint32_t at = w->n;
    put32(w, 0); put32(w, 0); put32(w, 0); put32(w, 0);
    return at;
}
static void cmd_payload_end(Nt01W *w, uint32_t at) {
    set32(w, at + 12u, (w->n >= at + NT01_CMD_HEADER) ? (w->n - at - NT01_CMD_HEADER) : 0u);
}
static uint32_t param_begin(Nt01W *w, uint32_t iid, uint32_t id) {
    uint32_t at = w->n;
    put32(w, iid); put32(w, id); put32(w, 0); put32(w, 0);
    return at;
}
static void param_end(Nt01W *w, uint32_t at) {
    pad_to(w, at + align8(w->n - at));
    set32(w, at + 8u, (w->n >= at + NT01_PARAM_HEADER) ? (w->n - at - NT01_PARAM_HEADER) : 0u);
}

typedef struct { uint32_t id, perf, direction, scenario; } Nt01ArSg;
typedef struct { uint32_t id, position; } Nt01ArContainer;
typedef struct { uint32_t module, iid, inputs, outputs; } Nt01ArModule;
typedef struct { uint32_t from, to; } Nt01ArLink;

static uint32_t graph_open(uint8_t *out, uint32_t capacity, uint32_t token,
                           const Nt01ArSg *sg, const Nt01ArContainer *c,
                           const Nt01ArModule *m, unsigned modules,
                           const Nt01ArLink *l, unsigned links) {
    Nt01W w;
    begin(&w, out, capacity, NT01_AR_APM_IID, token, NT01_AR_OP_GRAPH_OPEN);
    const uint32_t cmd = cmd_payload_start(&w);

    uint32_t at = param_begin(&w, NT01_AR_APM_IID, NT01_PARAM_SG_CONFIG);
    put32(&w, 1);
    put32(&w, sg->id); put32(&w, 3);
    put32(&w, NT01_PROP_SG_PERF); put32(&w, 4); put32(&w, sg->perf);
    put32(&w, NT01_PROP_SG_DIRECTION); put32(&w, 4); put32(&w, sg->direction);
    put32(&w, NT01_PROP_SG_SCENARIO); put32(&w, 4); put32(&w, sg->scenario);
    param_end(&w, at);

    at = param_begin(&w, NT01_AR_APM_IID, NT01_PARAM_CONTAINER_CONFIG);
    put32(&w, 1);
    put32(&w, c->id); put32(&w, 4);
    put32(&w, NT01_PROP_CONT_CAPS); put32(&w, 8); put32(&w, 1); put32(&w, NT01_CONTAINER_GC);
    put32(&w, NT01_PROP_CONT_POS); put32(&w, 4); put32(&w, c->position);
    put32(&w, NT01_PROP_CONT_STACK); put32(&w, 4); put32(&w, NT01_STACK_BYTES);
    put32(&w, NT01_PROP_CONT_DOMAIN); put32(&w, 4); put32(&w, NT01_DOMAIN_ADSP);
    param_end(&w, at);

    at = param_begin(&w, NT01_AR_APM_IID, NT01_PARAM_MODULE_LIST);
    put32(&w, 1);
    put32(&w, sg->id); put32(&w, c->id); put32(&w, modules);
    for (unsigned i = 0; i < modules; ++i) { put32(&w, m[i].module); put32(&w, m[i].iid); }
    param_end(&w, at);

    at = param_begin(&w, NT01_AR_APM_IID, NT01_PARAM_MODULE_PROP);
    put32(&w, modules);
    for (unsigned i = 0; i < modules; ++i) {
        put32(&w, m[i].iid); put32(&w, 1); put32(&w, NT01_PROP_PORT_INFO); put32(&w, 8);
        put32(&w, m[i].inputs); put32(&w, m[i].outputs);
    }
    param_end(&w, at);

    at = param_begin(&w, NT01_AR_APM_IID, NT01_PARAM_MODULE_CONN);
    put32(&w, links);
    for (unsigned i = 0; i < links; ++i) {
        put32(&w, l[i].from); put32(&w, NT01_OUT_PORT); put32(&w, l[i].to); put32(&w, NT01_IN_PORT);
    }
    param_end(&w, at);

    cmd_payload_end(&w, cmd);
    return finish(&w);
}

uint32_t nt01_ar_spf_query(uint8_t *out, uint32_t capacity, uint32_t token) {
    Nt01W w;
    begin(&w, out, capacity, NT01_AR_APM_IID, token, NT01_GPR_OP_APM_GET_SPF_STATE);
    return finish(&w);
}

uint32_t nt01_ar_open_speaker_device(uint8_t *out, uint32_t capacity, uint32_t token) {
    static const Nt01ArSg sg = {NT01_AR_SG_SPEAKER, NT01_PERF_LOW_LATENCY, NT01_DIR_TX, NT01_SCENARIO_PLAYBACK};
    static const Nt01ArContainer c = {NT01_AR_SG_SPEAKER, NT01_POS_STREAM};
    static const Nt01ArModule m[] = {{NT01_AR_MOD_TDM_SINK, NT01_AR_IID_SPEAKER_TDM, 1u, 0u}};
    return graph_open(out, capacity, token, &sg, &c, m, 1u, 0, 0u);
}

uint32_t nt01_ar_open_playback_stream(uint8_t *out, uint32_t capacity, uint32_t token) {
    static const Nt01ArSg sg = {NT01_AR_SG_PLAY, NT01_PERF_LOW_LATENCY, NT01_DIR_RX, NT01_SCENARIO_PLAYBACK};
    static const Nt01ArContainer c = {NT01_AR_SG_PLAY, NT01_POS_STREAM};
    static const Nt01ArModule m[] = {
        {NT01_AR_MOD_WR_SHMEM, NT01_AR_IID_PLAY_SHMEM, 0u, 1u},
        {NT01_AR_MOD_PCM_DEC,  NT01_AR_IID_PLAY_DEC,   1u, 1u},
        {NT01_AR_MOD_PCM_CNV,  NT01_AR_IID_PLAY_CNV,   1u, 1u},
    };
    static const Nt01ArLink l[] = {
        {NT01_AR_IID_PLAY_SHMEM, NT01_AR_IID_PLAY_DEC},
        {NT01_AR_IID_PLAY_DEC,   NT01_AR_IID_PLAY_CNV},
        {NT01_AR_IID_PLAY_CNV,   NT01_AR_IID_SPEAKER_TDM},
    };
    return graph_open(out, capacity, token, &sg, &c, m, 3u, l, 3u);
}

uint32_t nt01_ar_config_speaker_interface(uint8_t *out, uint32_t capacity, uint32_t token) {
    Nt01W w;
    begin(&w, out, capacity, NT01_AR_APM_IID, token, NT01_AR_OP_SET_CFG);
    const uint32_t cmd = cmd_payload_start(&w);

    /* PARAM_ID_TDM_INTF_CFG (0x0800101B) - official param_id_tdm_intf_cfg_t layout:
     *   +0 u32 lpaif_type, +4 u32 intf_idx, +8 u16 sync_src, +10 u16 ctrl_data_out_enable,
     *   +12 u32 slot_mask, +16 u16 nslots_per_frame, +18 u16 slot_width,
     *   +20 u16 sync_mode, +22 u16 invert_sync, +24 u16 ctrl_sync_data_delay, +26 u16 reserved.
     * Values match the proven SM8650 4x32 LPAIF secondary TDM reference (Piano):
     * sync_mode = TDM_LONG_SYNC_MODE (1), data delay = 1 BCLK, internal sync,
     * ctrl_data_out_enable = 1. Lane configuration is sent separately. */
    uint32_t at = param_begin(&w, NT01_AR_IID_SPEAKER_TDM, NT01_PARAM_TDM_INTF);
    put32(&w, NT01_LPAIF_MAIN);         /* lpaif_type = LPAIF (0) */
    put32(&w, NT01_TDM_SECONDARY);      /* intf_idx = TDM_SECONDARY (1) */
    put16(&w, NT01_TDM_SYNC_SRC_INTERNAL); /* sync_src = internal (1, master BCLK/WS) */
    put16(&w, 1u);                      /* ctrl_data_out_enable = enable (1) */
    put32(&w, NT01_AR_TDM_SLOT_MASK);   /* slot_mask = 0x0f */
    put16(&w, NT01_AR_TDM_SLOTS);       /* nslots_per_frame = 4 */
    put16(&w, NT01_AR_TDM_BITS);        /* slot_width = 32 */
    put16(&w, NT01_TDM_LONG_SYNC_MODE); /* sync_mode = 1 */
    put16(&w, 0u);                      /* ctrl_invert_sync_pulse = 0 */
    put16(&w, 1u);                      /* ctrl_sync_data_delay = 1 BCLK */
    put16(&w, 0u);                      /* reserved = 0 */
    param_end(&w, at);
    cmd_payload_end(&w, cmd);
    return finish(&w);
}

uint32_t nt01_ar_config_speaker_lane(uint8_t *out, uint32_t capacity, uint32_t token) {
    Nt01W w;
    begin(&w, out, capacity, NT01_AR_APM_IID, token, NT01_AR_OP_SET_CFG);
    const uint32_t cmd = cmd_payload_start(&w);
    /* Isolate the lane parameter so the SET_CFG reply refers only to this parameter.
     * Keep mask=2 for comparison with 352d60a1. DT pinmux i2s1_data1 on GPIO124
     * does not prove the DSP's lane routing; both mask 1 and mask 2 were silent. */
    const uint32_t at = param_begin(&w, NT01_AR_IID_SPEAKER_TDM, NT01_PARAM_TDM_LANE);
    put16(&w, NT01_TDM_LANE_MASK);
    put16(&w, 0u);
    param_end(&w, at);
    cmd_payload_end(&w, cmd);
    return finish(&w);
}

uint32_t nt01_ar_config_speaker_device(uint8_t *out, uint32_t capacity, uint32_t token) {
    Nt01W w;
    begin(&w, out, capacity, NT01_AR_APM_IID, token, NT01_AR_OP_SET_CFG);
    const uint32_t cmd = cmd_payload_start(&w);

    /* PARAM_ID_HW_INTF_CLK_CFG (0x0800113C) - param_id_hw_intf_clk_cfg_t
     * { clock_id=HW_INTF_CLK_ID_DEFAULT(0), clock_freq=48000*4*32=6144000 Hz,
     *   clock_attri=0, clock_root=0 }: request the TDM bit clock explicitly. */
    uint32_t at = param_begin(&w, NT01_AR_IID_SPEAKER_TDM, NT01_PARAM_HW_INTF_CLK);
    put32(&w, 0u);
    put32(&w, NT01_TDM_CLK_FREQ);
    put32(&w, 0u);
    put32(&w, 0u);
    param_end(&w, at);

    at = param_begin(&w, NT01_AR_IID_SPEAKER_TDM, NT01_PARAM_HW_EP_MF);
    put32(&w, NT01_AR_RATE);
    put16(&w, NT01_AR_TDM_BITS);
    put16(&w, NT01_AR_TDM_SLOTS);
    put32(&w, 1);
    param_end(&w, at);

    at = param_begin(&w, NT01_AR_IID_SPEAKER_TDM, NT01_PARAM_FRAME_SIZE_FACTOR);
    put32(&w, 1);
    param_end(&w, at);

    /* PARAM_ID_HW_EP_POWER_MODE_CFG (0x08001176): power_mode = 0 (active, no LPI). */
    at = param_begin(&w, NT01_AR_IID_SPEAKER_TDM, NT01_PARAM_HW_EP_POWER_MODE);
    put32(&w, 0u);
    param_end(&w, at);

    cmd_payload_end(&w, cmd);
    return finish(&w);
}

static void pcm_output(Nt01W *w, uint32_t iid, uint32_t interleaving) {
    const uint32_t at = param_begin(w, iid, NT01_PARAM_PCM_OUTPUT);
    put32(w, 1);
    put32(w, NT01_MEDIA_PCM);
    put32(w, (16u + NT01_AR_TDM_SLOTS + 3u) & ~3u);
    put16(w, NT01_AR_TDM_BITS);
    put16(w, 1);
    put16(w, NT01_AR_TDM_BITS);
    put16(w, NT01_AR_TDM_BITS - 1u);
    put16(w, 1);
    put16(w, interleaving);
    put16(w, 0);
    put16(w, NT01_AR_TDM_SLOTS);
    for (unsigned i = 0; i < NT01_AR_TDM_SLOTS; ++i) put8(w, i + 1u);
    param_end(w, at);
}

uint32_t nt01_ar_config_playback_stream(uint8_t *out, uint32_t capacity, uint32_t token) {
    Nt01W w;
    begin(&w, out, capacity, NT01_AR_APM_IID, token, NT01_AR_OP_SET_CFG);
    const uint32_t cmd = cmd_payload_start(&w);
    pcm_output(&w, NT01_AR_IID_PLAY_DEC, NT01_INTERLEAVED);
    pcm_output(&w, NT01_AR_IID_PLAY_CNV, NT01_DEINTERLEAVED_UNPACKED);
    cmd_payload_end(&w, cmd);
    return finish(&w);
}

uint32_t nt01_ar_config_playback_shmem(uint8_t *out, uint32_t capacity, uint32_t token) {
    Nt01W w;
    begin(&w, out, capacity, NT01_AR_IID_PLAY_SHMEM, token, NT01_AR_OP_SET_CFG);
    const uint32_t cmd = cmd_payload_start(&w);
    const uint32_t at = param_begin(&w, NT01_AR_IID_PLAY_SHMEM, NT01_PARAM_MEDIA_FORMAT);
    const uint32_t body = align8(12u + 16u + NT01_AR_TDM_SLOTS);
    put32(&w, 1);
    put32(&w, NT01_MEDIA_PCM);
    put32(&w, body + NT01_PARAM_HEADER - 12u);
    put32(&w, NT01_AR_RATE);
    put16(&w, NT01_AR_TDM_BITS);
    put16(&w, 1);
    put16(&w, NT01_AR_TDM_BITS);
    put16(&w, NT01_AR_TDM_BITS - 1u);
    put16(&w, 1);
    put16(&w, NT01_AR_TDM_SLOTS);
    for (unsigned i = 0; i < NT01_AR_TDM_SLOTS; ++i) put8(&w, i + 1u);
    param_end(&w, at);
    cmd_payload_end(&w, cmd);
    return finish(&w);
}

uint32_t nt01_ar_graph_cmd(uint8_t *out, uint32_t capacity, uint32_t token, uint32_t opcode, uint32_t sg) {
    Nt01W w;
    begin(&w, out, capacity, NT01_AR_APM_IID, token, opcode);
    const uint32_t cmd = cmd_payload_start(&w);
    const uint32_t at = param_begin(&w, NT01_AR_APM_IID, NT01_PARAM_SG_LIST);
    put32(&w, 1);
    put32(&w, sg);
    param_end(&w, at);
    cmd_payload_end(&w, cmd);
    return finish(&w);
}

uint32_t nt01_ar_map(uint8_t *out, uint32_t capacity, uint32_t token, uint64_t address, uint32_t bytes) {
    Nt01W w;
    begin(&w, out, capacity, NT01_AR_APM_IID, token, NT01_AR_OP_MEM_MAP);
    put16(&w, 3);
    put16(&w, 1);
    put32(&w, 0);
    put32(&w, (uint32_t)address);
    put32(&w, (uint32_t)(address >> 32u));
    put32(&w, (bytes + 4095u) & ~4095u);
    pad_to(&w, w.n + NT01_CMD_HEADER);
    return finish(&w);
}

uint32_t nt01_ar_unmap(uint8_t *out, uint32_t capacity, uint32_t token, uint32_t handle) {
    Nt01W w;
    begin(&w, out, capacity, NT01_AR_APM_IID, token, NT01_AR_OP_MEM_UNMAP);
    put32(&w, handle);
    pad_to(&w, w.n + NT01_CMD_HEADER);
    return finish(&w);
}

uint32_t nt01_ar_write(uint8_t *out, uint32_t capacity, uint32_t token, uint64_t address, uint32_t handle, uint32_t bytes) {
    Nt01W w;
    begin(&w, out, capacity, NT01_AR_IID_PLAY_SHMEM, token, NT01_AR_OP_WRITE);
    put32(&w, (uint32_t)address);
    put32(&w, (uint32_t)(address >> 32u));
    put32(&w, handle);
    put32(&w, bytes);
    put32(&w, 0); put32(&w, 0); put32(&w, 0);
    put32(&w, 0); put32(&w, 0); put32(&w, 0); put32(&w, 0);
    return finish(&w);
}

int nt01_ar_parse(const uint8_t *in, uint32_t length, Nt01ArAnswer *a) {
    if (!a) return Nt01ArBad;
    for (unsigned i = 0; i < sizeof(*a); ++i) ((uint8_t *)a)[i] = 0;
    if (!in || length < NT01_GPR_HEADER_BYTES || length > NT01_AR_MAX_PACKET) return Nt01ArBad;
    const uint32_t w0 = le32(in);
    const uint32_t version = w0 & 0xfu;
    const uint32_t header_bytes = ((w0 >> 4u) & 0xfu) * 4u;
    const uint32_t size = w0 >> 8u;
    if (version != 0u || header_bytes < NT01_GPR_HEADER_BYTES) return Nt01ArBad;
    if (size < header_bytes || size > length || size > NT01_AR_MAX_PACKET) return Nt01ArBad;

    const uint32_t w1 = le32(in + 4u);
    a->dst_port = le32(in + 12u);
    a->token = le32(in + 16u);
    a->opcode = le32(in + 20u);
    if ((w1 & 0xffu) != NT01_GPR_DOMAIN_APPS || ((w1 >> 8u) & 0xffu) != NT01_GPR_DOMAIN_ADSP) return Nt01ArUnknown;

    const uint8_t *d = in + header_bytes;
    const uint32_t payload_bytes = size - header_bytes;
    switch (a->opcode) {
    case NT01_GPR_OP_BASIC_RESULT:
        if (payload_bytes < 8u) return Nt01ArBad;
        a->result_opcode = le32(d);
        a->status = le32(d + 4u);
        return Nt01ArBasicResult;
    case NT01_GPR_OP_APM_SPF_STATE:
        if (payload_bytes < 4u) return Nt01ArBad;
        a->status = le32(d);
        return Nt01ArFrameworkState;
    case NT01_AR_OP_MEM_MAP_DONE:
        if (payload_bytes < 4u) return Nt01ArBad;
        a->handle = le32(d);
        return Nt01ArMapped;
    case NT01_AR_OP_WRITE_DONE:
        if (payload_bytes < 16u) return Nt01ArBad;
        a->address = (uint64_t)le32(d) | ((uint64_t)le32(d + 4u) << 32u);
        a->handle = le32(d + 8u);
        a->status = le32(d + 12u);
        return Nt01ArWriteDone;
    default:
        return Nt01ArUnknown;
    }
}
