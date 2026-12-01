#ifndef N64_CONFIG_H
#define N64_CONFIG_H

#include <stdint.h>

enum {
    N64_MUSIC_16KHZ      = 0,  /* 16,020 Hz crisp S-DSP (balanced default) */
    N64_MUSIC_16KHZ_ECHO = 1,  /* 16,020 Hz + authentic 16-bit stereo echo */
    N64_MUSIC_32KHZ_HIFI = 2,  /* 32,040 Hz full-rate S-DSP + linear interp */
    N64_MUSIC_8KHZ_FAST  = 3,  /* 8,010 Hz fast S-DSP (lowest CPU overhead) */
    N64_MUSIC_SFX_ONLY   = 4,  /* Music off, SFX only (16,020 Hz) */
    N64_MUSIC_OFF        = 5,  /* All audio muted */
    N64_MUSIC_MODE_COUNT = 6
};

enum {
    N64_LAUNCH_GAME       = 0, /* Normal PolyStunt 64 game */
    N64_LAUNCH_TOUR       = 1, /* All-Tracks Demo Tour (12 Speed Trax tracks) */
    N64_LAUNCH_PLAY_TRACK = 2  /* Direct Drop-In playable race on selected track */
};

enum {
    N64_VIDEO_240P_AA        = 0,  /* 320x240p + True N64 HW Coverage AA */
    N64_VIDEO_240P_SHARP     = 1,  /* 320x240p Unfiltered Sharp */
    N64_VIDEO_480I_AA        = 2,  /* 512x480i Hi-Res + HW AA + Deflicker */
    N64_VIDEO_480I_SHARP     = 3,  /* 512x480i Hi-Res Sharp */
    N64_VIDEO_320x480I_SHARP = 4,  /* 320x480i Sharp (2.0x px vs 240p) */
    N64_VIDEO_384x480I_SHARP = 5,  /* 384x480i Sharp (2.4x px vs 240p) */
    N64_VIDEO_448x480I_SHARP = 6,  /* 448x480i Sharp (2.8x px vs 240p) */
    N64_VIDEO_MODE_COUNT     = 7
};

enum {
    N64_PERF_OFF  = 0,  /* Hidden */
    N64_PERF_FPS  = 1,  /* Compact 1-line FPS / ms / SPD% */
    N64_PERF_FULL = 2,  /* Full CPU + HW RDP + Geometry + Config stats */
    N64_PERF_PROF = 3,  /* Micro-profiler: DR near + CPU update breakdown */
    N64_PERF_MODE_COUNT = 4
};

#define N64_TOUR_COURSE_COUNT 12

typedef struct {
    int aspect_16_9;           /* 1 = 16:9 Widescreen, 0 = 4:3 Original */
    int video_mode;            /* N64_VIDEO_* */
    int music_mode;            /* N64_MUSIC_* */
    int launch_mode;           /* N64_LAUNCH_* */
    int tour_start_course;     /* 0..11 (Course 01 .. Course 12) */
    int tour_seconds;          /* fallback max seconds per track in auto-tour */
    int overscan;              /* CRT safe inset in virtual px: 0, 6, 10, 14, 18 */
    int demo_npcs;             /* 0 = Solo (1 car), 1 = Rival NPCs ON (4 cars) */
    int solid_wheels;          /* 1 = 3D RSP Cylinders, 0 = Original 16-bit Sprites */
    int solid_eyes;            /* 1 = 3D Half-Domes,    0 = Original 16-bit Sprites */
    int solid_trees;           /* 1 = 3D Faceted Trees, 0 = Original 16-bit Sprites */
    int fast_render;           /* 0 = QUALITY (2-cyc Fog), 1 = FAST (1-cyc No Fog) */
    int perf_hud;              /* N64_PERF_* */
} N64LauncherConfig;

static inline int n64_cfg_fast_render(void)
{
    extern N64LauncherConfig g_n64_cfg;
    return g_n64_cfg.fast_render != 0;
}

static inline int n64_cfg_aa_enabled(void)
{
    extern N64LauncherConfig g_n64_cfg;
    return (g_n64_cfg.video_mode == N64_VIDEO_240P_AA || g_n64_cfg.video_mode == N64_VIDEO_480I_AA);
}

static inline int n64_cfg_is_480i(void)
{
    extern N64LauncherConfig g_n64_cfg;
    return (g_n64_cfg.video_mode >= N64_VIDEO_480I_AA && g_n64_cfg.video_mode < N64_VIDEO_MODE_COUNT);
}

static inline int n64_cfg_target_w(int mode)
{
    switch (mode) {
    case N64_VIDEO_320x480I_SHARP: return 320;
    case N64_VIDEO_384x480I_SHARP: return 384;
    case N64_VIDEO_448x480I_SHARP: return 448;
    case N64_VIDEO_480I_AA:
    case N64_VIDEO_480I_SHARP:     return 512;
    default:                       return 320;
    }
}

static inline int n64_cfg_target_h(int mode)
{
    return (mode >= N64_VIDEO_480I_AA && mode < N64_VIDEO_MODE_COUNT) ? 480 : 240;
}

extern N64LauncherConfig g_n64_cfg;

/* Tour overlay & launcher return state */
extern int  g_n64_tour_active;
extern int  g_n64_tour_course;
extern int  g_n64_tour_paused;
extern int  g_n64_tour_cam_mode;
extern int  g_n64_tour_hist_offset;
extern int  g_n64_tour_hist_count;
extern int  g_n64_reopen_launcher;
extern int  g_n64_session_reset_req;
extern char g_n64_tour_banner[96];

/* Course names for launcher & Demo Tour HUD */
const char *n64_tour_course_name(int course);

/* Consume edge-triggered N64 controller hotkeys during Demo Tour */
void n64_tour_consume_hotkeys(int *next_trk, int *prev_trk, int *toggle_hold, int *toggle_cam,
                              int *step_fwd, int *step_back, int *exit_tour);

/* Persistent EEPROM launcher settings */
void n64_cfg_load(void);
void n64_cfg_save(void);

/* Interactive PolyStunt 64 Launcher screen (runs before game start & on tour exit) */
void n64_launcher_run(int auto_start_sec);

/* Audio configuration & BGM mute query */
void nshvc_audio_set_mode(int mode);
int  nshvc_audio_bgm_muted(void);

/* Runtime-gated micro-profiler flag (active only in N64_PERF_PROF mode) */
extern uint8_t g_n64_micro_prof;

#endif /* N64_CONFIG_H */
