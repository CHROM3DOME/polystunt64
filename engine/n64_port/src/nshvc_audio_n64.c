/*
 * nshvc_audio_n64.c: Clean-room 32,040 Hz 16-bit S-DSP + pre-decoded BRR
 * block synthesizer and non-blocking audio_push bridge for libdragon (N64).
 */
#include <libdragon.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "nshvc/nshvc.h"
#include "audio/music.h"
#include "n64_config.h"

/* ---- music command ring buffer (game thread -> audio pump) ------------------- */

#define MSG_RING_SIZE 4096

static uint8_t  g_msg_ring[MSG_RING_SIZE];
static uint32_t g_msg_head = 0;
static uint32_t g_msg_tail = 0;
static uint32_t g_msg_count = 0;

void nshvc_music_send(const void *message, uint32_t size)
{
    if (!message || size == 0 || size > 1024)
        return;
    disable_interrupts();
    uint32_t need = 2 + size;
    if (g_msg_count + need > MSG_RING_SIZE) {
        enable_interrupts();
        return;
    }

    uint16_t len16 = (uint16_t)size;
    const uint8_t *hdr = (const uint8_t *)&len16;
    const uint8_t *src = (const uint8_t *)message;
    for (uint32_t i = 0; i < 2; i++) {
        g_msg_ring[g_msg_tail] = hdr[i];
        g_msg_tail = (g_msg_tail + 1) & (MSG_RING_SIZE - 1);
    }
    for (uint32_t i = 0; i < size; i++) {
        g_msg_ring[g_msg_tail] = src[i];
        g_msg_tail = (g_msg_tail + 1) & (MSG_RING_SIZE - 1);
    }
    g_msg_count += need;
    enable_interrupts();
}

uint32_t nshvc_music_receive(void *buffer, uint32_t max)
{
    if (!buffer)
        return 0;
    disable_interrupts();
    if (g_msg_count < 2) {
        enable_interrupts();
        return 0;
    }

    uint8_t hdr[2];
    for (uint32_t i = 0; i < 2; i++) {
        hdr[i] = g_msg_ring[g_msg_head];
        g_msg_head = (g_msg_head + 1) & (MSG_RING_SIZE - 1);
    }
    uint16_t len16;
    memcpy(&len16, hdr, 2);
    uint32_t size = len16;
    g_msg_count -= 2;

    if (size > g_msg_count) {
        g_msg_head = g_msg_tail = g_msg_count = 0;
        enable_interrupts();
        return 0;
    }

    uint8_t *dst = (uint8_t *)buffer;
    uint32_t copy_n = (size <= max) ? size : max;
    for (uint32_t i = 0; i < size; i++) {
        uint8_t b = g_msg_ring[g_msg_head];
        g_msg_head = (g_msg_head + 1) & (MSG_RING_SIZE - 1);
        if (i < copy_n)
            dst[i] = b;
    }
    g_msg_count -= size;
    enable_interrupts();
    return copy_n;
}

/* ---- pre-decoded PCM sample pool --------------------------------------------- */

#define MAX_SAMPLES     256
#define PCM_POOL_MAX    (512 * 1024)

typedef struct {
    int16_t *pcm;         /* length = num_samples + 1 (wrap/zero guard at end) */
    uint32_t num_samples;
    uint32_t loop_sample;
    uint8_t  has_loop;
} N64Sample;

static N64Sample g_samples[MAX_SAMPLES];
static uint32_t  g_num_samples = 0;
uint32_t g_sample_bytes = 0;

static inline int32_t clamp16(int32_t x)
{
    if (x > 32767) return 32767;
    if (x < -32768) return -32768;
    return x;
}

static inline int32_t clamp15(int32_t x)
{
    if (x > 16383) return 16383;
    if (x < -16384) return -16384;
    return x;
}

nshvc_sample nshvc_sample_load(const void *data, uint32_t size, nshvc_sample_format f, uint32_t loop_start)
{
    nshvc_sample out = { 0 };
    if (!data || size == 0 || g_num_samples >= MAX_SAMPLES)
        return out;

    if (f == NSHVC_SAMPLE_PCM16) {
        uint32_t nsmp = size / 2;
        if (nsmp == 0) return out;
        uint32_t alloc_bytes = (nsmp + 1) * 2;
        if (g_sample_bytes + alloc_bytes > PCM_POOL_MAX)
            return out;
        int16_t *pcm = malloc(alloc_bytes);
        if (!pcm) return out;
        memcpy(pcm, data, nsmp * 2);
        int has_loop = (loop_start != 0xFFFFFFFFu && loop_start < nsmp);
        pcm[nsmp] = has_loop ? pcm[loop_start] : 0;
        disable_interrupts();
        uint32_t idx = g_num_samples;
        if (idx < MAX_SAMPLES) {
            g_sample_bytes += alloc_bytes;
            g_samples[idx].pcm = pcm;
            g_samples[idx].num_samples = nsmp;
            g_samples[idx].loop_sample = has_loop ? loop_start : 0;
            g_samples[idx].has_loop = (uint8_t)has_loop;
            g_num_samples = idx + 1;
            out.id = idx + 1;
        }
        enable_interrupts();
        if (out.id == 0) free(pcm);
        return out;
    }

    /* Decode 16-bit 9-byte BRR blocks into signed 16-bit PCM once on load */
    uint32_t nblocks = size / 9;
    if (nblocks == 0) return out;
    uint32_t nsmp = nblocks * 16;
    uint32_t alloc_bytes = (nsmp + 1) * 2;
    if (g_sample_bytes + alloc_bytes > PCM_POOL_MAX)
        return out;

    int16_t *pcm = malloc(alloc_bytes);
    if (!pcm) return out;
    g_sample_bytes += alloc_bytes;

    const uint8_t *src = (const uint8_t *)data;
    int32_t p1 = 0, p2 = 0;
    uint8_t last_hdr = 0;
    for (uint32_t b = 0; b < nblocks; b++) {
        const uint8_t *blk = src + b * 9;
        last_hdr = blk[0];
        int shift = last_hdr >> 4;
        int filter = (last_hdr >> 2) & 3;
        for (int i = 0; i < 16; i++) {
            uint8_t byte = blk[1 + (i >> 1)];
            int32_t nib = (i & 1) ? (byte & 0x0F) : (byte >> 4);
            if (nib >= 8) nib -= 16;
            int32_t samp = (shift <= 12) ? ((nib << shift) >> 1) : ((nib < 0) ? -2048 : 0);
            switch (filter) {
            case 1: samp += p1 + ((-p1) >> 4); break;
            case 2: samp += (p1 << 1) + ((-((p1 << 1) + p1)) >> 5) - p2 + (p2 >> 4); break;
            case 3: samp += (p1 << 1) + ((-(p1 * 13)) >> 6) - p2 + ((p2 * 3) >> 4); break;
            default: break;
            }
            samp = clamp16(samp);
            samp = (int16_t)(samp << 1) >> 1;
            p2 = p1;
            p1 = samp;
            pcm[b * 16 + (uint32_t)i] = (int16_t)(clamp15(samp) << 1);
        }
    }

    int has_loop = (last_hdr & 2) != 0;
    uint32_t loop_smp = (has_loop && loop_start != 0xFFFFFFFFu && loop_start < size)
                        ? ((loop_start / 9) * 16) : 0;
    if (loop_smp >= nsmp) loop_smp = 0;
    pcm[nsmp] = has_loop ? pcm[loop_smp] : 0;

    disable_interrupts();
    uint32_t idx = g_num_samples;
    if (idx < MAX_SAMPLES) {
        g_samples[idx].pcm = pcm;
        g_samples[idx].num_samples = nsmp;
        g_samples[idx].loop_sample = loop_smp;
        g_samples[idx].has_loop = (uint8_t)has_loop;
        g_num_samples = idx + 1;
        out.id = idx + 1;
    }
    enable_interrupts();
    if (out.id == 0) {
        free(pcm);
        g_sample_bytes -= alloc_bytes;
    }
    return out;
}

void nshvc_sound_limits_set(const nshvc_sound_limits *l) { (void)l; }

/* ---- S-DSP voice & DSP state ------------------------------------------------- */

enum { ENV_OFF = 0, ENV_ATTACK, ENV_DECAY, ENV_SUSTAIN, ENV_RELEASE };

typedef struct {
    uint8_t  active;
    uint8_t  ended;
    uint32_t cur_sample;
    uint32_t next_sample;

    uint32_t pos_fx;      /* 20.12 fixed-point sample position */
    uint16_t pitch;       /* 14-bit S-DSP pitch (0x1000 = 32040 Hz) */

    int8_t   vol_l, vol_r;
    uint8_t  adsr_on;
    uint8_t  ar, dr, sl, sr;
    nshvc_gain_mode gain_mode;
    uint8_t  gain_val;

    int32_t  env;         /* 0..0x7FF */
    uint32_t env_acc;     /* sample accumulator toward next rate tick */
    uint8_t  env_state;

    uint8_t  noise_on;
    uint8_t  echo_on;
    uint8_t  pmon_on;
    int16_t  last_out;
} N64Voice;

#define NUM_VOICES       8
#define AUD_MAX_BLK      64
#define ECHO_BUF_SAMPLES 4096

static int      g_aud_mode        = N64_MUSIC_16KHZ;
static int      g_aud_rate        = 16020;
static int      g_aud_blk         = 32;
static int      g_aud_pitch_shift = 1;    /* 0=32kHz, 1=16kHz, 2=8kHz */
static int      g_aud_ticks_per_blk = 1;  /* 1 for 16k/32k, 2 for 8k */
static int      g_aud_interp      = 0;
static int      g_aud_echo_enable = 0;
static int      g_aud_bgm_muted   = 0;

static N64Voice g_voices[NUM_VOICES];
static int8_t   g_master_l = 0x7F;
static int8_t   g_master_r = 0x7F;
static int8_t   g_echo_l = 0;
static int8_t   g_echo_r = 0;
static int8_t   g_echo_fb = 0;
static uint8_t  g_echo_delay = 0;
static int8_t   g_echo_fir[8];
static int      g_echo_writes = 1;
static int      g_muted = 0;

static uint8_t  g_noise_rate = 0;
static uint32_t g_noise_acc = 0;
static int16_t  g_noise_val = 0x4000;

static int16_t  g_echo_buf[ECHO_BUF_SAMPLES * 2];
static uint32_t g_echo_pos = 0;
static int16_t  g_fir_hist_l[8];
static int16_t  g_fir_hist_r[8];
static uint32_t g_fir_pos = 0;

static const uint16_t k_rate_periods[32] = {
    0,
    2048, 1536, 1280, 1024, 768, 640, 512,
    384,  320,  256,  192,  160, 128, 96,  80,
    64,   48,   40,   32,   24,  20,  16,  12,
    10,   8,    6,    5,    4,   3,   2,   1
};

static int g_audio_initialized = 0;
static int g_cb_started = 0;
static void (*g_music_tick)(void) = NULL;
static int16_t g_cb_fifo[AUD_MAX_BLK * 2];
static size_t  g_cb_fifo_avail = 0;

uint32_t g_aud_dbg_samples = 0;
uint32_t g_aud_dbg_buflen = 32;
uint32_t g_aud_dbg_active = 0;
uint32_t g_aud_dbg_nbuf = 0;
uint32_t g_aud_dbg_mix_us = 0;
uint32_t g_aud_dbg_tick_us = 0;
uint32_t g_aud_dbg_synth_us = 0;
uint32_t g_aud_dbg_push_us = 0;
uint32_t g_aud_dbg_vox_us = 0;
uint32_t g_aud_dbg_ech_us = 0;
uint32_t g_aud_dbg_blk_call = 0;
uint32_t g_aud_dbg_dec_call = 0;
volatile uint32_t g_aud_dbg_total_us = 0;

static uint32_t g_blk_tick_acc = 0, g_blk_vox_acc = 0;

static void render_block_64(int16_t *out_lr, void (*tick)(void));

static void nshvc_audio_fill_cb(short *buffer, size_t numsamples)
{
    uint32_t t_start = TICKS_READ();
    g_blk_tick_acc = 0;
    g_blk_vox_acc = 0;
    static int16_t s_mix_buf[1024 * 2];
    uint32_t blk_cnt = 0;
    size_t done = 0;

    if (g_cb_fifo_avail > 0) {
        size_t take = g_cb_fifo_avail;
        if (take > numsamples)
            take = numsamples;
        memcpy(buffer, g_cb_fifo, take * 4);
        if (take < g_cb_fifo_avail)
            memmove(g_cb_fifo, g_cb_fifo + take * 2, (g_cb_fifo_avail - take) * 4);
        g_cb_fifo_avail -= take;
        done += take;
    }

    size_t mix_len = numsamples - done;
    int16_t *dst = (mix_len <= 1024) ? s_mix_buf : (int16_t *)buffer + done * 2;
    size_t pos_out = 0;
    const size_t blk_n = (size_t)g_aud_blk;

    while (pos_out + blk_n <= mix_len) {
        render_block_64(dst + pos_out * 2, g_music_tick);
        blk_cnt++;
        pos_out += blk_n;
    }

    if (pos_out < mix_len) {
        int16_t blk[AUD_MAX_BLK * 2];
        render_block_64(blk, g_music_tick);
        blk_cnt++;
        size_t rem = mix_len - pos_out;
        memcpy(dst + pos_out * 2, blk, rem * 4);
        size_t left = blk_n - rem;
        memcpy(g_cb_fifo, blk + rem * 2, left * 4);
        g_cb_fifo_avail = left;
    }

    if (mix_len > 0 && dst == s_mix_buf)
        memcpy((int16_t *)buffer + done * 2, s_mix_buf, mix_len * 4);

    uint32_t act = 0;
    for (int v = 0; v < NUM_VOICES; v++)
        if (g_voices[v].active) act++;
    g_aud_dbg_samples = (uint32_t)numsamples;
    g_aud_dbg_nbuf++;
    g_aud_dbg_active = act;
    g_aud_dbg_tick_us = TICKS_TO_US(g_blk_tick_acc);
    g_aud_dbg_synth_us = 0;
    g_aud_dbg_vox_us = TICKS_TO_US(g_blk_vox_acc);
    g_aud_dbg_ech_us = 0;
    g_aud_dbg_dec_call = g_sample_bytes / 1024;
    g_aud_dbg_blk_call = blk_cnt;
    g_aud_dbg_push_us = 0;
    {
        uint32_t mix_us = TICKS_TO_US(TICKS_READ() - t_start);
        g_aud_dbg_mix_us = mix_us;
        g_aud_dbg_total_us += mix_us;
    }
}

void nshvc_audio_init_n64(void);
void nshvc_audio_pump(void (*tick)(void));

void nshvc_audio_reset_samples(void)
{
    int16_t *to_free[MAX_SAMPLES];
    uint32_t nfree = 0;

    disable_interrupts();
    for (int vi = 0; vi < NUM_VOICES; vi++) {
        g_voices[vi].active = 0;
        g_voices[vi].ended = 1;
        g_voices[vi].cur_sample = 0;
        g_voices[vi].next_sample = 0;
        g_voices[vi].env = 0;
        g_voices[vi].env_state = ENV_OFF;
        g_voices[vi].last_out = 0;
    }
    for (uint32_t i = 0; i < g_num_samples; i++) {
        if (g_samples[i].pcm) {
            to_free[nfree++] = g_samples[i].pcm;
            g_samples[i].pcm = NULL;
        }
        g_samples[i].num_samples = 0;
        g_samples[i].loop_sample = 0;
        g_samples[i].has_loop = 0;
    }
    g_num_samples = 0;
    g_sample_bytes = 0;
    enable_interrupts();

    for (uint32_t i = 0; i < nfree; i++)
        free(to_free[i]);
}

int nshvc_audio_bgm_muted(void)
{
    return g_aud_bgm_muted;
}

void nshvc_audio_set_mode(int mode)
{
    if (mode < 0 || mode >= N64_MUSIC_MODE_COUNT)
        mode = N64_MUSIC_16KHZ;

    int new_rate = 16020;
    int new_blk = 32;
    int new_shift = 1;
    int new_ticks = 1;
    int new_interp = 0;
    int new_echo = 0;
    int new_bgm_mute = 0;
    int new_all_mute = 0;

    switch (mode) {
    case N64_MUSIC_16KHZ:
        new_rate = 16020; new_blk = 32; new_shift = 1; new_ticks = 1;
        break;
    case N64_MUSIC_16KHZ_ECHO:
        new_rate = 16020; new_blk = 32; new_shift = 1; new_ticks = 1;
        new_interp = 1; new_echo = 1;
        break;
    case N64_MUSIC_32KHZ_HIFI:
        new_rate = 32040; new_blk = 64; new_shift = 0; new_ticks = 1;
        new_interp = 1;
        break;
    case N64_MUSIC_8KHZ_FAST:
        new_rate = 8010;  new_blk = 32; new_shift = 2; new_ticks = 2;
        break;
    case N64_MUSIC_SFX_ONLY:
        new_rate = 16020; new_blk = 32; new_shift = 1; new_ticks = 1;
        new_bgm_mute = 1;
        break;
    case N64_MUSIC_OFF:
        new_rate = 8010;  new_blk = 32; new_shift = 2; new_ticks = 2;
        new_all_mute = 1;
        break;
    }

    int rate_changed = (new_rate != g_aud_rate);
    if (g_audio_initialized && rate_changed) {
        audio_close();
        g_audio_initialized = 0;
        g_cb_started = 0;
    }

    disable_interrupts();
    g_aud_mode = mode;
    g_aud_rate = new_rate;
    g_aud_blk = new_blk;
    g_aud_pitch_shift = new_shift;
    g_aud_ticks_per_blk = new_ticks;
    g_aud_interp = new_interp;
    g_aud_echo_enable = new_echo;
    g_aud_bgm_muted = new_bgm_mute;
    g_muted = new_all_mute;
    g_cb_fifo_avail = 0;
    g_aud_dbg_buflen = (uint32_t)new_blk;
    memset(g_echo_buf, 0, sizeof(g_echo_buf));
    memset(g_fir_hist_l, 0, sizeof(g_fir_hist_l));
    memset(g_fir_hist_r, 0, sizeof(g_fir_hist_r));
    g_echo_pos = 0;
    g_fir_pos = 0;
    enable_interrupts();

    if (!g_audio_initialized && g_music_tick) {
        nshvc_audio_init_n64();
        nshvc_audio_pump(g_music_tick);
    }
}

void nshvc_audio_init_n64(void)
{
    if (g_audio_initialized)
        return;
    audio_init(g_aud_rate, 4);
    g_audio_initialized = 1;
}

void nshvc_voice_key_on(uint32_t vi, nshvc_sample samp)
{
    if (vi >= NUM_VOICES) return;
    N64Voice *v = &g_voices[vi];
    v->cur_sample = samp.id;
    v->next_sample = samp.id;
    if (samp.id == 0 || samp.id > g_num_samples) {
        v->active = 0;
        v->ended = 1;
        return;
    }
    v->pos_fx = 0;
    v->env = 0;
    v->env_acc = 0;
    v->env_state = ENV_ATTACK;
    v->active = 1;
    v->ended = 0;
}

void nshvc_voice_key_off(uint32_t vi)
{
    if (vi >= NUM_VOICES) return;
    if (g_voices[vi].active)
        g_voices[vi].env_state = ENV_RELEASE;
}

void nshvc_voice_sample(uint32_t vi, nshvc_sample samp)
{
    if (vi >= NUM_VOICES) return;
    g_voices[vi].next_sample = samp.id;
}

void nshvc_voice_pitch(uint32_t vi, uint16_t pitch)
{
    if (vi >= NUM_VOICES) return;
    g_voices[vi].pitch = pitch & 0x3FFF;
}

void nshvc_voice_volume(uint32_t vi, int8_t left, int8_t right)
{
    if (vi >= NUM_VOICES) return;
    g_voices[vi].vol_l = left;
    g_voices[vi].vol_r = right;
}

void nshvc_voice_adsr(uint32_t vi, uint8_t attack, uint8_t decay, uint8_t sustain_level, uint8_t sustain_rate)
{
    if (vi >= NUM_VOICES) return;
    N64Voice *v = &g_voices[vi];
    v->adsr_on = 1;
    v->ar = attack & 15;
    v->dr = decay & 7;
    v->sl = sustain_level & 7;
    v->sr = sustain_rate & 31;
}

void nshvc_voice_gain(uint32_t vi, nshvc_gain_mode mode, uint8_t value)
{
    if (vi >= NUM_VOICES) return;
    N64Voice *v = &g_voices[vi];
    v->adsr_on = 0;
    v->gain_mode = mode;
    v->gain_val = value & 0x7F;
    if (mode == NSHVC_GAIN_DIRECT)
        v->env = (int32_t)(v->gain_val & 0x7F) << 4;
}

void nshvc_voice_options(uint32_t vi, uint8_t noise, uint8_t echo, uint8_t pitch_mod)
{
    if (vi >= NUM_VOICES) return;
    N64Voice *v = &g_voices[vi];
    v->noise_on = noise ? 1 : 0;
    v->echo_on = echo ? 1 : 0;
    v->pmon_on = pitch_mod ? 1 : 0;
}

nshvc_voice_state nshvc_voice_read(uint32_t vi)
{
    nshvc_voice_state st = { 0, 0, 1 };
    if (vi >= NUM_VOICES) return st;
    const N64Voice *v = &g_voices[vi];
    st.level = (uint8_t)(v->env >> 4);
    st.output = (int8_t)(v->last_out >> 8);
    st.ended = v->ended;
    return st;
}

void nshvc_sound_volume(int8_t left, int8_t right) { g_master_l = left; g_master_r = right; }
void nshvc_sound_noise_rate(uint8_t rate) { g_noise_rate = rate & 0x1F; }
void nshvc_sound_mute(int on) { g_muted = on ? 1 : 0; }
void nshvc_echo_writes(int on) { g_echo_writes = on ? 1 : 0; }

void nshvc_echo(uint8_t delay_16ms, int8_t feedback, int8_t left, int8_t right, const int8_t fir[8])
{
    g_echo_delay = delay_16ms & 15;
    g_echo_fb = feedback;
    g_echo_l = left;
    g_echo_r = right;
    if (fir)
        memcpy(g_echo_fir, fir, 8);
}

/* Advance a voice envelope by 64 samples (500.6 Hz block rate) */
static void step_voice_env_block64(N64Voice *v)
{
    if (v->env_state == ENV_RELEASE) {
        v->env -= 512; /* 8 * 64 */
        if (v->env <= 0) {
            v->env = 0;
            v->active = 0;
            v->ended = 1;
            v->env_state = ENV_OFF;
        }
        return;
    }

    if (!v->adsr_on && v->gain_mode == NSHVC_GAIN_DIRECT) {
        v->env = (int32_t)(v->gain_val & 0x7F) << 4;
        return;
    }

    int rem = 64;
    while (rem > 0 && v->active) {
        int rate = 0;
        if (v->adsr_on) {
            if (v->env_state == ENV_ATTACK) rate = v->ar * 2 + 1;
            else if (v->env_state == ENV_DECAY) rate = v->dr * 2 + 16;
            else if (v->env_state == ENV_SUSTAIN) rate = v->sr;
        } else {
            rate = v->gain_val & 0x1F;
        }

        uint16_t period = k_rate_periods[rate];
        if (period == 0)
            break;

        int need = (int)period - (int)v->env_acc;
        if (rem < need) {
            v->env_acc += (uint32_t)rem;
            break;
        }
        rem -= need;
        v->env_acc = 0;

        if (v->adsr_on) {
            if (v->env_state == ENV_ATTACK) {
                v->env += (v->ar == 15) ? 1024 : 32;
                if (v->env >= 0x7FF) { v->env = 0x7FF; v->env_state = ENV_DECAY; }
            } else if (v->env_state == ENV_DECAY) {
                v->env -= ((v->env - 1) >> 8) + 1;
                if (v->env < 0) v->env = 0;
                if ((v->env >> 8) <= v->sl) v->env_state = ENV_SUSTAIN;
            } else if (v->env_state == ENV_SUSTAIN) {
                v->env -= ((v->env - 1) >> 8) + 1;
                if (v->env < 0) v->env = 0;
            }
        } else {
            switch (v->gain_mode) {
            case NSHVC_GAIN_LINEAR_DOWN: v->env -= 32; if (v->env < 0) v->env = 0; break;
            case NSHVC_GAIN_EXP_DOWN:    v->env -= ((v->env - 1) >> 8) + 1; if (v->env < 0) v->env = 0; break;
            case NSHVC_GAIN_LINEAR_UP:   v->env += 32; if (v->env > 0x7FF) v->env = 0x7FF; break;
            case NSHVC_GAIN_BENT_UP:     v->env += (v->env < 0x600) ? 32 : 8; if (v->env > 0x7FF) v->env = 0x7FF; break;
            default: break;
            }
        }
    }
}

static void render_block_64(int16_t *out_lr, void (*tick)(void))
{
    const int blk_n = g_aud_blk;
    const int pshift = g_aud_pitch_shift;
    const int ticks_n = g_aud_ticks_per_blk;
    const int use_interp = g_aud_interp;

    uint32_t tt0 = TICKS_READ();
    if (tick == music_tick) {
        music_tick_64();
        if (ticks_n > 1)
            music_tick_64();
    } else if (tick) {
        int n = ticks_n * 64;
        for (int i = 0; i < n; i++)
            tick();
    }
    uint32_t tt1 = TICKS_READ();
    g_blk_tick_acc += (tt1 - tt0);

    if (g_muted) {
        memset(out_lr, 0, (size_t)blk_n * 4);
        return;
    }

    int any_voice = 0, any_noise = 0, any_pmon = 0;
    for (int vi = 0; vi < NUM_VOICES; vi++) {
        if (g_voices[vi].active) {
            any_voice = 1;
            if (g_voices[vi].noise_on) any_noise = 1;
            if (vi > 0 && g_voices[vi].pmon_on) any_pmon = 1;
        } else {
            g_voices[vi].last_out = 0;
        }
    }
    int echo_active = (g_aud_echo_enable && (g_echo_l != 0 || g_echo_r != 0)) ? 1 : 0;

    if (!any_voice && !echo_active) {
        memset(out_lr, 0, (size_t)blk_n * 4);
        return;
    }

    int16_t noise_buf[AUD_MAX_BLK];
    if (any_noise) {
        uint32_t nper_raw = k_rate_periods[g_noise_rate];
        uint16_t nper = (uint16_t)(nper_raw >> pshift);
        if (nper_raw && !nper) nper = 1;
        for (int i = 0; i < blk_n; i++) {
            if (nper > 0 && ++g_noise_acc >= nper) {
                g_noise_acc = 0;
                int bit = ((g_noise_val >> 14) ^ (g_noise_val >> 13)) & 1;
                g_noise_val = (int16_t)(((g_noise_val << 1) & 0x7FFF) | bit);
            }
            noise_buf[i] = (int16_t)((g_noise_val & 0x4000 ? (g_noise_val - 0x8000) : g_noise_val) << 1);
        }
    }

    int32_t acc_l[AUD_MAX_BLK], acc_r[AUD_MAX_BLK];
    int32_t ech_l[AUD_MAX_BLK], ech_r[AUD_MAX_BLK];
    int has_acc = 0;
    int has_ech = 0;
    if (echo_active) {
        memset(ech_l, 0, (size_t)blk_n * sizeof(int32_t));
        memset(ech_r, 0, (size_t)blk_n * sizeof(int32_t));
    }
    int16_t prev_vout[AUD_MAX_BLK];
    int16_t cur_vout[AUD_MAX_BLK];
    if (any_pmon)
        memset(prev_vout, 0, (size_t)blk_n * sizeof(int16_t));

    uint32_t tv0 = TICKS_READ();
    for (int vi = 0; vi < NUM_VOICES; vi++) {
        N64Voice *v = &g_voices[vi];
        if (!v->active || v->cur_sample == 0 || v->cur_sample > g_num_samples) {
            if (any_pmon && vi + 1 < NUM_VOICES && g_voices[vi + 1].pmon_on)
                memset(prev_vout, 0, (size_t)blk_n * sizeof(int16_t));
            continue;
        }

        int32_t env_start = v->env;
        step_voice_env_block64(v);
        if (ticks_n > 1)
            step_voice_env_block64(v);
        int32_t env_mid = (env_start + v->env) >> 1;

        /* Gain pre-multiplied to avoid shifting per sample inside the inner loop */
        int32_t gl = (env_mid * (int32_t)v->vol_l) >> 8;
        int32_t gr = (env_mid * (int32_t)v->vol_r) >> 8;

        int need_cur_vout = (vi + 1 < NUM_VOICES && g_voices[vi + 1].pmon_on);
        int echo_on = v->echo_on && echo_active;
        int pmon_on = (v->pmon_on && vi > 0);
        int noise_on = v->noise_on;
        uint32_t base_pitch = ((uint32_t)v->pitch) << pshift;

        if (noise_on) {
            int16_t last_o = 0;
            if (!has_acc) {
                for (int i = 0; i < blk_n; i++) {
                    int32_t smp = noise_buf[i];
                    if (need_cur_vout || i == blk_n - 1)
                        last_o = (int16_t)((smp * env_mid) >> 11);
                    if (need_cur_vout)
                        cur_vout[i] = last_o;
                    acc_l[i] = smp * gl;
                    acc_r[i] = smp * gr;
                    if (echo_on) { ech_l[i] += acc_l[i]; ech_r[i] += acc_r[i]; }
                }
                has_acc = 1;
            } else {
                for (int i = 0; i < blk_n; i++) {
                    int32_t smp = noise_buf[i];
                    if (need_cur_vout || i == blk_n - 1)
                        last_o = (int16_t)((smp * env_mid) >> 11);
                    if (need_cur_vout)
                        cur_vout[i] = last_o;
                    int32_t sl = smp * gl, sr = smp * gr;
                    acc_l[i] += sl;
                    acc_r[i] += sr;
                    if (echo_on) { ech_l[i] += sl; ech_r[i] += sr; }
                }
            }
            if (echo_on) has_ech = 1;
            v->last_out = v->active ? last_o : 0;
            if (need_cur_vout) memcpy(prev_vout, cur_vout, (size_t)blk_n * sizeof(int16_t));
            continue;
        }

        const N64Sample *s = &g_samples[v->cur_sample - 1];
        const int16_t *pcm = s->pcm;
        uint32_t end_fx = s->num_samples << 12;
        uint32_t pos = v->pos_fx;
        int16_t last_o = 0;

        if (!pmon_on && !need_cur_vout && !use_interp && !echo_on) {
            uint32_t step = base_pitch;
            if (pos + (uint32_t)blk_n * step < end_fx) {
                if (gl == 0 && gr == 0) {
                    pos += (uint32_t)blk_n * step;
                    v->pos_fx = pos;
                    v->last_out = 0;
                    continue;
                }
                if (!has_acc) {
                    for (int i = 0; i < blk_n; i++) {
                        int32_t smp = pcm[pos >> 12];
                        acc_l[i] = smp * gl;
                        acc_r[i] = smp * gr;
                        pos += step;
                    }
                    has_acc = 1;
                } else {
                    for (int i = 0; i < blk_n; i++) {
                        int32_t smp = pcm[pos >> 12];
                        acc_l[i] += smp * gl;
                        acc_r[i] += smp * gr;
                        pos += step;
                    }
                }
                int32_t lsmp = pcm[(pos - step) >> 12];
                v->pos_fx = pos;
                v->last_out = (int16_t)((lsmp * env_mid) >> 11);
                continue;
            }
            if (s->has_loop && (v->next_sample == 0 || v->next_sample > g_num_samples || v->next_sample == v->cur_sample)) {
                uint32_t loop_fx = s->loop_sample << 12;
                uint32_t span = (end_fx > loop_fx) ? (end_fx - loop_fx) : (1u << 12);
                if (gl == 0 && gr == 0) {
                    pos += (uint32_t)blk_n * step;
                    if (pos >= end_fx) {
                        uint32_t over = pos - end_fx;
                        pos = loop_fx + (over < span ? over : over % span);
                    }
                    v->pos_fx = pos;
                    v->last_out = 0;
                    continue;
                }
                int32_t lsmp = 0;
                if (!has_acc) {
                    for (int i = 0; i < blk_n; i++) {
                        int32_t smp = pcm[pos >> 12];
                        lsmp = smp;
                        acc_l[i] = smp * gl;
                        acc_r[i] = smp * gr;
                        pos += step;
                        if (__builtin_expect(pos >= end_fx, 0)) {
                            uint32_t over = pos - end_fx;
                            pos = loop_fx + (__builtin_expect(over < span, 1) ? over : over % span);
                        }
                    }
                    has_acc = 1;
                } else {
                    for (int i = 0; i < blk_n; i++) {
                        int32_t smp = pcm[pos >> 12];
                        lsmp = smp;
                        acc_l[i] += smp * gl;
                        acc_r[i] += smp * gr;
                        pos += step;
                        if (__builtin_expect(pos >= end_fx, 0)) {
                            uint32_t over = pos - end_fx;
                            pos = loop_fx + (__builtin_expect(over < span, 1) ? over : over % span);
                        }
                    }
                }
                v->pos_fx = pos;
                v->last_out = (int16_t)((lsmp * env_mid) >> 11);
                continue;
            }
        }

        if (!has_acc) {
            memset(acc_l, 0, (size_t)blk_n * sizeof(int32_t));
            memset(acc_r, 0, (size_t)blk_n * sizeof(int32_t));
            has_acc = 1;
        }
        if (echo_on) has_ech = 1;

        for (int i = 0; i < blk_n; i++) {
            uint32_t idx = pos >> 12;
            int32_t smp;
            if (use_interp) {
                int32_t s0 = pcm[idx];
                int32_t s1 = pcm[idx + 1];
                smp = s0 + (((s1 - s0) * (int32_t)(pos & 0xFFFu)) >> 12);
            } else {
                smp = pcm[idx];
            }

            if (need_cur_vout || i == blk_n - 1) {
                last_o = (int16_t)((smp * env_mid) >> 11);
                if (need_cur_vout) cur_vout[i] = last_o;
            }

            int32_t sl = smp * gl;
            int32_t sr = smp * gr;
            acc_l[i] += sl;
            acc_r[i] += sr;
            if (echo_on) {
                ech_l[i] += sl;
                ech_r[i] += sr;
            }

            int32_t step = (int32_t)base_pitch;
            if (pmon_on)
                step += (((int32_t)(prev_vout[i] >> 4)) * step) >> 10;
            if (step < 0) step = 0;
            if (step > 0xFFFF) step = 0xFFFF;

            pos += (uint32_t)step;
            if (pos >= end_fx) {
                if (s->has_loop) {
                    uint32_t over = pos - end_fx;
                    if (v->next_sample > 0 && v->next_sample <= g_num_samples && v->next_sample != v->cur_sample) {
                        v->cur_sample = v->next_sample;
                        s = &g_samples[v->cur_sample - 1];
                        pcm = s->pcm;
                        end_fx = s->num_samples << 12;
                    }
                    uint32_t loop_fx = s->loop_sample << 12;
                    uint32_t span = (end_fx > loop_fx) ? (end_fx - loop_fx) : (1u << 12);
                    while (over >= span) over -= span;
                    pos = loop_fx + over;
                } else {
                    v->active = 0;
                    v->ended = 1;
                    v->env = 0;
                    v->env_state = ENV_OFF;
                    if (need_cur_vout) {
                        for (int j = i + 1; j < blk_n; j++) cur_vout[j] = 0;
                    }
                    break;
                }
            }
        }

        v->pos_fx = pos;
        v->last_out = v->active ? last_o : 0;
        if (need_cur_vout)
            memcpy(prev_vout, cur_vout, (size_t)blk_n * sizeof(int16_t));
    }

    uint32_t tv1 = TICKS_READ();
    g_blk_vox_acc += (tv1 - tv0);

    if (!has_acc && !echo_active) {
        memset(out_lr, 0, (size_t)blk_n * 4);
        return;
    }
    if (!has_acc) {
        memset(acc_l, 0, (size_t)blk_n * sizeof(int32_t));
        memset(acc_r, 0, (size_t)blk_n * sizeof(int32_t));
    }

    int32_t ml = g_master_l, mr = g_master_r;
    if (!echo_active) {
        for (int i = 0; i < blk_n; i++) {
            int32_t ol = ((acc_l[i] >> 10) * ml) >> 7;
            int32_t or_ = ((acc_r[i] >> 10) * mr) >> 7;
            out_lr[i * 2 + 0] = (int16_t)clamp16(ol);
            out_lr[i * 2 + 1] = (int16_t)clamp16(or_);
        }
    } else {
        /* 16,020 Hz stereo 16-bit echo with 8-tap FIR filter */
        uint32_t delay_len = g_echo_delay ? ((uint32_t)g_echo_delay * 256u) : 1u;
        if (delay_len > ECHO_BUF_SAMPLES) delay_len = ECHO_BUF_SAMPLES;
        if (g_echo_pos >= delay_len) g_echo_pos = 0;

        int fir_nonzero = 0;
        for (int k = 0; k < 8; k++)
            if (g_echo_fir[k] != 0) { fir_nonzero = 1; break; }

        int32_t el = g_echo_l, er = g_echo_r, efb = g_echo_fb;
        for (int i = 0; i < blk_n; i++) {
            int16_t dl = g_echo_buf[g_echo_pos * 2 + 0];
            int16_t dr = g_echo_buf[g_echo_pos * 2 + 1];

            g_fir_hist_l[g_fir_pos] = dl;
            g_fir_hist_r[g_fir_pos] = dr;

            int32_t fl, fr;
            if (fir_nonzero) {
                fl = 0; fr = 0;
                for (int k = 0; k < 8; k++) {
                    uint32_t hidx = (g_fir_pos - (uint32_t)k) & 7u;
                    int32_t c = g_echo_fir[k];
                    fl += (int32_t)g_fir_hist_l[hidx] * c;
                    fr += (int32_t)g_fir_hist_r[hidx] * c;
                }
                fl >>= 7;
                fr >>= 7;
            } else {
                fl = dl;
                fr = dr;
            }
            g_fir_pos = (g_fir_pos + 1u) & 7u;

            if (g_echo_writes) {
                int32_t in_l = has_ech ? (ech_l[i] >> 10) : 0;
                int32_t in_r = has_ech ? (ech_r[i] >> 10) : 0;
                g_echo_buf[g_echo_pos * 2 + 0] = (int16_t)clamp16(in_l + ((fl * efb) >> 7));
                g_echo_buf[g_echo_pos * 2 + 1] = (int16_t)clamp16(in_r + ((fr * efb) >> 7));
            }
            if (++g_echo_pos >= delay_len) g_echo_pos = 0;

            int32_t ol = (((acc_l[i] >> 10) * ml) >> 7) + ((fl * el) >> 7);
            int32_t or_ = (((acc_r[i] >> 10) * mr) >> 7) + ((fr * er) >> 7);
            out_lr[i * 2 + 0] = (int16_t)clamp16(ol);
            out_lr[i * 2 + 1] = (int16_t)clamp16(or_);
        }
    }
}

void nshvc_audio_pump(void (*tick)(void))
{
    if (!g_audio_initialized)
        return;
    if (!g_cb_started) {
        g_music_tick = tick;
        audio_set_buffer_callback(nshvc_audio_fill_cb);
        g_cb_started = 1;
        /* Kick AI DMA so interrupt-driven buffer refills run continuously at 32,040 Hz. */
        audio_write_silence();
    }
}
