/*
 * n64_launcher.c: PolyStunt 64 boot launcher with runtime Aspect Ratio,
 * Music Render selection, Normal vs All-Tracks Demo Tour mode, and a visual
 * N64 controller layout graphic.
 */
#include <libdragon.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "n64_config.h"

/* ---- shared configuration & tour state --------------------------------------- */

N64LauncherConfig g_n64_cfg = {
#ifdef N64_TEST_43
    .aspect_16_9       = 0,
#else
    .aspect_16_9       = 1,
#endif
#ifdef N64_TEST_480I
    .video_mode        = N64_VIDEO_480I_AA,
#elif defined(N64_TEST_480I_SHARP)
    .video_mode        = N64_VIDEO_480I_SHARP,
#elif defined(N64_TEST_448_480I)
    .video_mode        = N64_VIDEO_448x480I_SHARP,
#elif defined(N64_TEST_384_480I)
    .video_mode        = N64_VIDEO_384x480I_SHARP,
#elif defined(N64_TEST_320_480I)
    .video_mode        = N64_VIDEO_320x480I_SHARP,
#elif defined(N64_TEST_240P_SHARP)
    .video_mode        = N64_VIDEO_240P_SHARP,
#else
    .video_mode        = N64_VIDEO_240P_AA,
#endif
    .music_mode        = N64_MUSIC_16KHZ,
#ifdef N64_TEST_AQUA
    .launch_mode       = N64_LAUNCH_TOUR,
    .tour_start_course = 1,
    .tour_seconds      = 35,
#elif defined(N64_TEST_TOUR_ALL12)
    .launch_mode       = N64_LAUNCH_TOUR,
#ifdef N64_TEST_TOUR_START
    .tour_start_course = N64_TEST_TOUR_START,
#else
    .tour_start_course = 0,
#endif
#ifdef N64_TEST_TOUR_SECS
    .tour_seconds      = N64_TEST_TOUR_SECS,
#else
    .tour_seconds      = 5,
#endif
#else
    .launch_mode       = N64_LAUNCH_GAME,
    .tour_start_course = 0,
    .tour_seconds      = 90,
#endif
    .overscan          = 8,
    .demo_npcs         = 0,
#ifdef N64_TEST_ALL_3D
    .solid_wheels      = 1,
    .solid_eyes        = 1,
    .solid_trees       = 1,
#elif defined(N64_TEST_ALL_SPRITE)
    .solid_wheels      = 0,
    .solid_eyes        = 0,
    .solid_trees       = 0,
#else
    .solid_wheels      = 1,
    .solid_eyes        = 0,
    .solid_trees       = 0,
#endif
#ifdef N64_TEST_FAST_RENDER
    .fast_render       = 1,
#else
    .fast_render       = 0,
#endif
#ifdef N64_TEST_PERF_HUD
    .perf_hud          = N64_TEST_PERF_HUD,
#else
    .perf_hud          = N64_PERF_OFF,
#endif
};

int  g_n64_tour_active       = 0;
int  g_n64_tour_course       = 0;
int  g_n64_tour_paused       = 0;
int  g_n64_tour_cam_mode     = 0;
int  g_n64_tour_hist_offset  = 0;
int  g_n64_tour_hist_count   = 0;
int  g_n64_reopen_launcher   = 0;
int  g_n64_session_reset_req = 0;
char g_n64_tour_banner[96]   = { 0 };

static char s_course_names[N64_TOUR_COURSE_COUNT][20];
static int  s_course_names_init = 0;

static void init_course_names_from_cart(void)
{
    if (s_course_names_init)
        return;
    s_course_names_init = 1;
    for (int i = 0; i < N64_TOUR_COURSE_COUNT; i++)
        snprintf(s_course_names[i], sizeof(s_course_names[i]), "TRACK %02d", i + 1);

    int fd = dfs_open("/cart.dat");
    if (fd < 0)
        return;
    uint8_t buf[256];
    dfs_seek(fd, 0x38000, SEEK_SET);
    int rd = dfs_read(buf, 1, sizeof(buf), fd);
    dfs_close(fd);
    if (rd < 0xD0)
        return;

    for (int i = 0; i < N64_TOUR_COURSE_COUNT; i++) {
        uint16_t ptr = (uint16_t)buf[i * 2] | ((uint16_t)buf[i * 2 + 1] << 8);
        uint32_t off = (uint32_t)(ptr & 0x7FFFu);
        if (off >= (uint32_t)rd)
            continue;
        uint8_t len = buf[off];
        if (len == 0 || len >= sizeof(s_course_names[i]) || off + 1u + len > (uint32_t)rd)
            continue;
        for (uint8_t k = 0; k < len; k++) {
            uint8_t b = buf[off + 1u + k];
            char ch;
            if (b == 0xFFu)
                ch = ' ';
            else if (b == 0x26u)
                ch = '\'';
            else if (b >= 0x0Au && b <= 0x23u)
                ch = (char)(b + 55u);
            else
                ch = '?';
            s_course_names[i][k] = ch;
        }
        s_course_names[i][len] = '\0';
    }
}

const char *n64_tour_course_name(int course)
{
    if (course < 0 || course >= N64_TOUR_COURSE_COUNT)
        return "UNKNOWN";
    init_course_names_from_cart();
    return s_course_names[course];
}

static const char *video_mode_label(int mode)
{
    switch (mode) {
    case N64_VIDEO_240P_AA:        return "240p + HW AA";
    case N64_VIDEO_240P_SHARP:     return "240p SHARP";
    case N64_VIDEO_320x480I_SHARP: return "320x480i SHARP";
    case N64_VIDEO_384x480I_SHARP: return "384x480i SHARP";
    case N64_VIDEO_448x480I_SHARP: return "448x480i SHARP";
    case N64_VIDEO_480I_SHARP:     return "512x480i SHARP";
    case N64_VIDEO_480I_AA:        return "512x480i + AA";
    default:                       return "240p + HW AA";
    }
}

static const int k_video_order[N64_VIDEO_MODE_COUNT] = {
    N64_VIDEO_240P_AA,
    N64_VIDEO_240P_SHARP,
    N64_VIDEO_320x480I_SHARP,
    N64_VIDEO_384x480I_SHARP,
    N64_VIDEO_448x480I_SHARP,
    N64_VIDEO_480I_SHARP,
    N64_VIDEO_480I_AA
};

static int video_order_step(int cur, int delta)
{
    int idx = 0;
    for (int i = 0; i < N64_VIDEO_MODE_COUNT; i++) {
        if (k_video_order[i] == cur) {
            idx = i;
            break;
        }
    }
    idx = (idx + delta + N64_VIDEO_MODE_COUNT) % N64_VIDEO_MODE_COUNT;
    return k_video_order[idx];
}

static const char *music_mode_label(int mode)
{
    switch (mode) {
    case N64_MUSIC_16KHZ:      return "16kHz CRISP";
    case N64_MUSIC_16KHZ_ECHO: return "16kHz + ECHO";
    case N64_MUSIC_32KHZ_HIFI: return "32kHz HI-FI";
    case N64_MUSIC_8KHZ_FAST:  return "8kHz FAST";
    case N64_MUSIC_SFX_ONLY:   return "SFX ONLY";
    case N64_MUSIC_OFF:        return "AUDIO OFF";
    default:                   return "16kHz CRISP";
    }
}

static const char *perf_hud_label(int mode)
{
    switch (mode) {
    case N64_PERF_OFF:  return "OFF";
    case N64_PERF_FPS:  return "FPS ONLY";
    case N64_PERF_FULL: return "FULL STATS";
    case N64_PERF_PROF: return "PROF MICRO";
    default:            return "FULL STATS";
    }
}

/* ---- RDPQ filled-rectangle UI helpers ---------------------------------------- */

static inline void ui_rect(int x, int y, int w, int h, color_t c)
{
    if (w <= 0 || h <= 0) return;
    rdpq_set_mode_fill(c);
    rdpq_fill_rectangle(x, y, x + w, y + h);
}

static void ui_box_outline(int x, int y, int w, int h, color_t fill, color_t border)
{
    ui_rect(x, y, w, h, border);
    if (w > 2 && h > 2)
        ui_rect(x + 1, y + 1, w - 2, h - 2, fill);
}

/* Draw the iconic three-prong N64 controller graphic inside x=12..136, y=144..218 */
static void draw_n64_controller_graphic(int anim_tick)
{
    const int ox = -4;
    const color_t c_shell_hi = RGBA32(138, 148, 168, 255);
    const color_t c_shell    = RGBA32(104, 114, 134, 255);
    const color_t c_shell_dk = RGBA32(66,  74,  90,  255);
    const color_t c_shoulder = RGBA32(176, 186, 204, 255);
    const color_t c_dpad     = RGBA32(42,  46,  56,  255);
    const color_t c_dpad_hi  = RGBA32(68,  74,  88,  255);
    const color_t c_stick_bg = RGBA32(52,  58,  72,  255);
    const color_t c_stick    = RGBA32(226, 232, 242, 255);
    const color_t c_start    = RGBA32(232, 48,  48,  255);
    const color_t c_btn_a    = RGBA32(42,  122, 255, 255);
    const color_t c_btn_b    = RGBA32(42,  204, 96,  255);
    const color_t c_btn_c    = RGBA32(246, 208, 44,  255);
    const color_t c_z_trig   = RGBA32(64,  220, 244, 255);

    /* Subtle drop shadow */
    ui_rect(25 + ox, 157, 114, 28, RGBA32(6, 10, 20, 255));
    ui_rect(27 + ox, 185, 20, 30,  RGBA32(6, 10, 20, 255));
    ui_rect(72 + ox, 185, 20, 31,  RGBA32(6, 10, 20, 255));
    ui_rect(117 + ox, 185, 20, 30, RGBA32(6, 10, 20, 255));

    /* L and R shoulder buttons */
    ui_rect(25 + ox, 148, 29, 6, c_shoulder);
    ui_rect(27 + ox, 147, 25, 2, RGBA32(215, 224, 238, 255));
    ui_rect(106 + ox, 148, 29, 6, c_shoulder);
    ui_rect(108 + ox, 147, 25, 2, RGBA32(215, 224, 238, 255));

    /* Main upper shell body */
    ui_rect(23 + ox, 154, 114, 29, c_shell);
    ui_rect(25 + ox, 153, 110, 3,  c_shell_hi);
    ui_rect(21 + ox, 158, 118, 21, c_shell);
    ui_rect(23 + ox, 181, 114, 3,  c_shell_dk);

    /* Left, Center, Right trident prongs */
    ui_rect(25 + ox, 183, 20, 27, c_shell);
    ui_rect(27 + ox, 209, 16, 4,  c_shell_dk);
    ui_rect(25 + ox, 183, 3,  25, c_shell_hi);

    ui_rect(70 + ox, 183, 20, 28, c_shell);
    ui_rect(72 + ox, 210, 16, 4,  c_shell_dk);
    ui_rect(70 + ox, 183, 3,  26, c_shell_hi);
    /* Z-Trigger indicator bar beneath center prong */
    ui_rect(73 + ox, 214, 14, 3,  c_z_trig);

    ui_rect(115 + ox, 183, 20, 27, c_shell);
    ui_rect(117 + ox, 209, 16, 4,  c_shell_dk);
    ui_rect(132 + ox, 183, 3,  25, c_shell_dk);

    /* D-Pad (left wing) */
    ui_rect(36 + ox, 159, 6, 18, c_dpad);
    ui_rect(30 + ox, 165, 18, 6, c_dpad);
    ui_rect(37 + ox, 160, 4, 16, c_dpad_hi);
    ui_rect(31 + ox, 166, 16, 4, c_dpad_hi);
    ui_rect(37 + ox, 166, 4, 4,  c_dpad);

    /* Red START button (center upper) */
    ui_rect(76 + ox, 161, 8, 8, c_shell_dk);
    ui_rect(77 + ox, 162, 6, 6, c_start);
    ui_rect(78 + ox, 163, 2, 2, RGBA32(255, 150, 150, 255));

    /* Analog Stick well + subtle animated thumb cap */
    ui_rect(72 + ox, 174, 16, 16, c_stick_bg);
    ui_rect(74 + ox, 176, 12, 12, RGBA32(78, 86, 104, 255));
    int sx_off = ((anim_tick / 45) & 3) == 1 ? -1 : (((anim_tick / 45) & 3) == 3 ? 1 : 0);
    ui_rect(76 + ox + sx_off, 178, 8, 8, c_stick);
    ui_rect(78 + ox + sx_off, 180, 4, 4, RGBA32(180, 188, 204, 255));

    /* Green B button & Blue A button */
    ui_rect(94 + ox,  167, 8, 8, c_shell_dk);
    ui_rect(95 + ox,  168, 6, 6, c_btn_b);
    ui_rect(103 + ox, 173, 8, 8, c_shell_dk);
    ui_rect(104 + ox, 174, 6, 6, c_btn_a);

    /* Yellow C-Button Cluster (Up, Down, Left, Right) */
    ui_rect(116 + ox, 157, 6, 5, c_btn_c); /* C-Up */
    ui_rect(116 + ox, 169, 6, 5, c_btn_c); /* C-Down */
    ui_rect(109 + ox, 163, 6, 5, c_btn_c); /* C-Left */
    ui_rect(123 + ox, 163, 6, 5, c_btn_c); /* C-Right */
}

/* ---- interactive launcher loop ----------------------------------------------- */

enum {
    OPT_LAUNCH = 0,
    OPT_MODE,
    OPT_TRACK,
    OPT_NPCS,
    OPT_VIDEO,
    OPT_ASPECT,
    OPT_MUSIC,
    OPT_OVERSCAN,
    OPT_MODELS_PAGE,
    OPT_COUNT
};

enum {
    MOPT_BACK = 0,
    MOPT_PRESET,
    MOPT_WHEELS,
    MOPT_EYES,
    MOPT_TREES,
    MOPT_RENDER,
    MOPT_PERF,
    MOPT_LAUNCH,
    MOPT_COUNT
};

static const int k_overscan_vals[5] = { 0, 6, 8, 12, 16 };

static int overscan_index(int px)
{
    for (int i = 0; i < 5; i++) {
        if (k_overscan_vals[i] == px) return i;
    }
    return 2; /* 8px default */
}

static void set_all_models(int all_3d)
{
    int v = all_3d ? 1 : 0;
    g_n64_cfg.solid_wheels = v;
    g_n64_cfg.solid_eyes   = v;
    g_n64_cfg.solid_trees  = v;
}

static const char *launch_mode_label(int mode)
{
    switch (mode) {
    case N64_LAUNCH_GAME:       return "NORMAL GAME";
    case N64_LAUNCH_TOUR:       return "ALL-TRACK DEMO";
    case N64_LAUNCH_PLAY_TRACK: return "DROP-IN TRACK";
    default:                    return "NORMAL GAME";
    }
}

void n64_launcher_run(int auto_start_sec)
{
#if defined(N64_TEST_TOUR_ALL12) || defined(N64_TEST_GAMESEL) || defined(N64_TEST_480I) || defined(N64_TEST_AQUA) || defined(N64_TEST_240P_SHARP) || defined(N64_TEST_480I_SHARP) || defined(N64_TEST_320_480I) || defined(N64_TEST_384_480I) || defined(N64_TEST_448_480I)
    (void)auto_start_sec;
    return;
#endif
    int page = 0;
    int sel = OPT_LAUNCH;
    int launched = 0;
    int user_interacted = (auto_start_sec <= 0) ? 1 : 0;
    uint64_t launch_start_ticks = timer_ticks();
    uint64_t auto_deadline_ticks = launch_start_ticks + (uint64_t)auto_start_sec * (uint64_t)TICKS_PER_SECOND;
    int anim_tick = 0;

    int stick_prev_y = 0;
    int stick_prev_x = 0;
    int hold_repeat_y = 0;
    int hold_repeat_x = 0;

    /* Drain any held buttons from boot/tour before accepting launch presses */
    int settle_frames = 12;

    while (!launched) {
        uint64_t frame_t0 = timer_ticks();
        joypad_poll();
        joypad_inputs_t in = joypad_get_inputs(JOYPAD_PORT_1);
        joypad_buttons_t pr = joypad_get_buttons_pressed(JOYPAD_PORT_1);

        int sy = (in.stick_y > 38) ? -1 : ((in.stick_y < -38) ? 1 : 0);
        int sx = (in.stick_x > 38) ? 1  : ((in.stick_x < -38) ? -1 : 0);

        int dy = 0, dx = 0;
        if (pr.d_up || pr.c_up)       dy = -1;
        else if (pr.d_down || pr.c_down) dy = 1;
        else if (sy != 0) {
            if (sy != stick_prev_y) { dy = sy; hold_repeat_y = 18; }
            else if (--hold_repeat_y <= 0) { dy = sy; hold_repeat_y = 7; }
        }
        stick_prev_y = sy;

        if (pr.d_left || pr.c_left)       dx = -1;
        else if (pr.d_right || pr.c_right) dx = 1;
        else if (sx != 0) {
            if (sx != stick_prev_x) { dx = sx; hold_repeat_x = 18; }
            else if (--hold_repeat_x <= 0) { dx = sx; hold_repeat_x = 7; }
        }
        stick_prev_x = sx;

        if (settle_frames > 0) {
            settle_frames--;
        } else {
            if (dy != 0 || dx != 0 || pr.a || pr.b || pr.z || pr.start || pr.l || pr.r)
                user_interacted = 1;

            int opt_count = (page == 0) ? OPT_COUNT : MOPT_COUNT;
            if (pr.l || pr.r) {
                page = !page;
                sel = (page == 0) ? OPT_MODELS_PAGE : MOPT_PRESET;
            } else if (page == 1 && pr.b) {
                page = 0;
                sel = OPT_MODELS_PAGE;
            } else {
                if (dy != 0) {
                    sel = (sel + dy + opt_count) % opt_count;
                }
                if (page == 0) {
                    if (dx != 0) {
                        switch (sel) {
                        case OPT_LAUNCH:
                        case OPT_MODE:
                            g_n64_cfg.launch_mode = (g_n64_cfg.launch_mode + dx + 3) % 3;
                            break;
                        case OPT_TRACK:
                            g_n64_cfg.tour_start_course = (g_n64_cfg.tour_start_course + dx + N64_TOUR_COURSE_COUNT)
                                                          % N64_TOUR_COURSE_COUNT;
                            if (g_n64_cfg.launch_mode == N64_LAUNCH_GAME)
                                g_n64_cfg.launch_mode = N64_LAUNCH_PLAY_TRACK;
                            break;
                        case OPT_NPCS:
                            g_n64_cfg.demo_npcs = !g_n64_cfg.demo_npcs;
                            break;
                        case OPT_VIDEO:
                            g_n64_cfg.video_mode = video_order_step(g_n64_cfg.video_mode, dx);
                            break;
                        case OPT_ASPECT:
                            g_n64_cfg.aspect_16_9 = !g_n64_cfg.aspect_16_9;
                            break;
                        case OPT_MUSIC:
                            g_n64_cfg.music_mode = (g_n64_cfg.music_mode + dx + N64_MUSIC_MODE_COUNT)
                                                   % N64_MUSIC_MODE_COUNT;
                            break;
                        case OPT_OVERSCAN: {
                            int oi = (overscan_index(g_n64_cfg.overscan) + dx + 5) % 5;
                            g_n64_cfg.overscan = k_overscan_vals[oi];
                            break;
                        }
                        case OPT_MODELS_PAGE:
                            if (dx > 0) {
                                page = 1;
                                sel = MOPT_PRESET;
                            }
                            break;
                        }
                    }
                    if (pr.start) {
                        launched = 1;
                    } else if (pr.a && page == 0) {
                        if (sel == OPT_LAUNCH) {
                            launched = 1;
                        } else if (sel == OPT_MODELS_PAGE) {
                            page = 1;
                            sel = MOPT_PRESET;
                        } else {
                            /* Pressing A on an option cycles it forward cleanly */
                            switch (sel) {
                            case OPT_MODE:
                                g_n64_cfg.launch_mode = (g_n64_cfg.launch_mode + 1) % 3;
                                break;
                            case OPT_TRACK:
                                g_n64_cfg.tour_start_course = (g_n64_cfg.tour_start_course + 1) % N64_TOUR_COURSE_COUNT;
                                if (g_n64_cfg.launch_mode == N64_LAUNCH_GAME)
                                    g_n64_cfg.launch_mode = N64_LAUNCH_PLAY_TRACK;
                                break;
                            case OPT_NPCS:
                                g_n64_cfg.demo_npcs = !g_n64_cfg.demo_npcs;
                                break;
                            case OPT_VIDEO:
                                g_n64_cfg.video_mode = video_order_step(g_n64_cfg.video_mode, 1);
                                break;
                            case OPT_ASPECT:
                                g_n64_cfg.aspect_16_9 = !g_n64_cfg.aspect_16_9;
                                break;
                            case OPT_MUSIC:
                                g_n64_cfg.music_mode = (g_n64_cfg.music_mode + 1) % N64_MUSIC_MODE_COUNT;
                                break;
                            case OPT_OVERSCAN: {
                                int oi = (overscan_index(g_n64_cfg.overscan) + 1) % 5;
                                g_n64_cfg.overscan = k_overscan_vals[oi];
                                break;
                            }
                            }
                        }
                    }
                } else {
                    int all_3d = (g_n64_cfg.solid_wheels && g_n64_cfg.solid_eyes && g_n64_cfg.solid_trees);
                    int all_sp = (!g_n64_cfg.solid_wheels && !g_n64_cfg.solid_eyes && !g_n64_cfg.solid_trees);
                    if (dx != 0) {
                        switch (sel) {
                        case MOPT_BACK:
                            if (dx < 0) {
                                page = 0;
                                sel = OPT_MODELS_PAGE;
                            }
                            break;
                        case MOPT_PRESET:
                            if (dx > 0) set_all_models(all_3d ? 0 : 1);
                            else        set_all_models(all_sp ? 1 : 0);
                            break;
                        case MOPT_WHEELS:
                            g_n64_cfg.solid_wheels = !g_n64_cfg.solid_wheels;
                            break;
                        case MOPT_EYES:
                            g_n64_cfg.solid_eyes = !g_n64_cfg.solid_eyes;
                            break;
                        case MOPT_TREES:
                            g_n64_cfg.solid_trees = !g_n64_cfg.solid_trees;
                            break;
                        case MOPT_RENDER:
                            g_n64_cfg.fast_render = !g_n64_cfg.fast_render;
                            break;
                        case MOPT_PERF:
                            g_n64_cfg.perf_hud = (g_n64_cfg.perf_hud + dx + N64_PERF_MODE_COUNT)
                                                 % N64_PERF_MODE_COUNT;
                            break;
                        }
                    }
                    if (pr.start) {
                        launched = 1;
                    } else if (pr.a && page == 1) {
                        switch (sel) {
                        case MOPT_BACK:
                            page = 0;
                            sel = OPT_MODELS_PAGE;
                            break;
                        case MOPT_PRESET:
                            set_all_models(all_3d ? 0 : 1);
                            break;
                        case MOPT_WHEELS:
                            g_n64_cfg.solid_wheels = !g_n64_cfg.solid_wheels;
                            break;
                        case MOPT_EYES:
                            g_n64_cfg.solid_eyes = !g_n64_cfg.solid_eyes;
                            break;
                        case MOPT_TREES:
                            g_n64_cfg.solid_trees = !g_n64_cfg.solid_trees;
                            break;
                        case MOPT_RENDER:
                            g_n64_cfg.fast_render = !g_n64_cfg.fast_render;
                            break;
                        case MOPT_PERF:
                            g_n64_cfg.perf_hud = (g_n64_cfg.perf_hud + 1) % N64_PERF_MODE_COUNT;
                            break;
                        case MOPT_LAUNCH:
                            launched = 1;
                            break;
                        }
                    }
                }
            }
        }

        uint32_t rem_sec = 0;
        if (!user_interacted && auto_start_sec > 0) {
            uint64_t now = timer_ticks();
            if (now >= auto_deadline_ticks) {
                launched = 1;
            } else {
                rem_sec = (uint32_t)(((auto_deadline_ticks - now) + (uint64_t)TICKS_PER_SECOND - 1u) / (uint64_t)TICKS_PER_SECOND);
            }
        }

        /* ---- render launcher frame (320 x 240) ---- */
        surface_t *fb = display_get();
        rdpq_attach(fb, NULL);

        /* Deep N64 navy backdrop */
        ui_rect(0, 0, 320, 240, RGBA32(10, 16, 34, 255));

        /* Top header banner with racing tri-stripe */
        ui_rect(0, 0,  320, 25, RGBA32(16, 30, 68, 255));
        ui_rect(0, 25, 320, 1,  RGBA32(255, 204, 48, 255));
        ui_rect(0, 26, 320, 1,  RGBA32(230, 52,  52, 255));
        ui_rect(0, 27, 320, 1,  RGBA32(56,  188, 248, 255));

        /* Options panel card */
        ui_box_outline(8, 31, 304, 96, RGBA32(16, 26, 54, 255), RGBA32(56, 104, 176, 255));

        static const int row_y[OPT_COUNT] = { 34, 44, 54, 64, 74, 84, 94, 104, 114 };
        static const int mrow_y[MOPT_COUNT] = { 34, 45, 56, 67, 78, 89, 100, 112 };
        if (page == 0) {
            color_t hi_bg = (sel == OPT_LAUNCH) ? RGBA32(28, 86, 52, 255) : RGBA32(30, 64, 128, 255);
            color_t hi_bd = (sel == OPT_LAUNCH) ? RGBA32(92, 232, 136, 255) : RGBA32(255, 208, 64, 255);
            ui_box_outline(13, row_y[sel] - 1, 294, 10, hi_bg, hi_bd);
        } else {
            color_t hi_bg = (sel == MOPT_LAUNCH) ? RGBA32(28, 86, 52, 255) : RGBA32(30, 64, 128, 255);
            color_t hi_bd = (sel == MOPT_LAUNCH) ? RGBA32(92, 232, 136, 255) : RGBA32(255, 208, 64, 255);
            ui_box_outline(13, mrow_y[sel] - 1, 294, 10, hi_bg, hi_bd);
        }

        /* Lower panel card */
        ui_box_outline(8, 131, 304, 90, RGBA32(14, 22, 46, 255), RGBA32(56, 104, 176, 255));
        ui_rect(9, 132, 302, 12, RGBA32(22, 40, 82, 255));
        if (page == 0)
            draw_n64_controller_graphic(anim_tick);

        /* Footer bar */
        ui_rect(0, 225, 320, 15, RGBA32(8, 13, 28, 255));
        ui_rect(0, 224, 320, 1,  RGBA32(48, 84, 144, 255));

        rdpq_detach_wait();

        /* ---- crisp CPU text pass (after RDP finishes) ---- */
        const uint32_t col_white  = graphics_make_color(245, 248, 255, 255);
        const uint32_t col_gold   = graphics_make_color(255, 214, 68,  255);
        const uint32_t col_cyan   = graphics_make_color(96,  228, 255, 255);
        const uint32_t col_green  = graphics_make_color(104, 242, 144, 255);
        const uint32_t col_blue   = graphics_make_color(116, 184, 255, 255);
        const uint32_t col_red    = graphics_make_color(255, 112, 112, 255);
        const uint32_t col_dim    = graphics_make_color(132, 148, 178, 255);
        const uint32_t col_label  = graphics_make_color(184, 204, 236, 255);

        /* Header text (respect heavy CRT overscan if configured) */
        int ov_nudge = (g_n64_cfg.overscan >= 12) ? 4 : 0;
        graphics_set_color(col_gold, 0);
        graphics_draw_text(fb, 10 + ov_nudge, 4 + ov_nudge, "POLYSTUNT 64");
        graphics_set_color(col_cyan, 0);
        graphics_draw_text(fb, 122 + ov_nudge, 4 + ov_nudge, "BUILD 40");
        graphics_set_color(page == 0 ? col_gold : col_cyan, 0);
        graphics_draw_text(fb, 240 - ov_nudge, 4 + ov_nudge, page == 0 ? "PAGE 1/2" : "PAGE 2/2");
        graphics_set_color(col_dim, 0);
        graphics_draw_text(fb, 10 + ov_nudge, 15 + (ov_nudge ? 2 : 0), "N64 NATIVE EDITION");
        graphics_set_color(col_green, 0);
        graphics_draw_text(fb, 222 - ov_nudge, 15 + (ov_nudge ? 2 : 0), "8MB PAK OK");

        const char *launch_txt = (g_n64_cfg.launch_mode == N64_LAUNCH_TOUR)
                                     ? "START ALL-TRACKS DEMO TOUR"
                                     : ((g_n64_cfg.launch_mode == N64_LAUNCH_PLAY_TRACK)
                                            ? "DROP IN TO SELECTED TRACK"
                                            : "START POLYSTUNT 64");

        if (page == 0) {
            /* Row 0: LAUNCH */
            graphics_set_color(sel == OPT_LAUNCH ? col_green : col_white, 0);
            graphics_draw_text(fb, 18, row_y[OPT_LAUNCH], sel == OPT_LAUNCH ? ">" : " ");
            graphics_draw_text(fb, 28, row_y[OPT_LAUNCH], launch_txt);

            /* Row 1: PLAY MODE */
            {
                char mode_buf[32];
                snprintf(mode_buf, sizeof(mode_buf), "< %s >", launch_mode_label(g_n64_cfg.launch_mode));
                graphics_set_color(sel == OPT_MODE ? col_gold : col_label, 0);
                graphics_draw_text(fb, 18, row_y[OPT_MODE], sel == OPT_MODE ? ">" : " ");
                graphics_draw_text(fb, 28, row_y[OPT_MODE], "PLAY MODE");
                graphics_set_color(sel == OPT_MODE ? col_white : col_cyan, 0);
                graphics_draw_text(fb, 134, row_y[OPT_MODE], mode_buf);
            }

            /* Row 2: TRACK */
            {
                char trk_buf[32];
                snprintf(trk_buf, sizeof(trk_buf), "< %02d %s >",
                         g_n64_cfg.tour_start_course + 1,
                         n64_tour_course_name(g_n64_cfg.tour_start_course));
                int use_trk = (g_n64_cfg.launch_mode != N64_LAUNCH_GAME);
                graphics_set_color(sel == OPT_TRACK ? col_gold : (use_trk ? col_label : col_dim), 0);
                graphics_draw_text(fb, 18, row_y[OPT_TRACK], sel == OPT_TRACK ? ">" : " ");
                graphics_draw_text(fb, 28, row_y[OPT_TRACK], "TRACK");
                graphics_set_color(sel == OPT_TRACK ? col_white : (use_trk ? col_gold : col_dim), 0);
                graphics_draw_text(fb, 134, row_y[OPT_TRACK], trk_buf);
            }

            /* Row 3: DEMO NPCS */
            {
                int use_trk = (g_n64_cfg.launch_mode != N64_LAUNCH_GAME);
                graphics_set_color(sel == OPT_NPCS ? col_gold : (use_trk ? col_label : col_dim), 0);
                graphics_draw_text(fb, 18, row_y[OPT_NPCS], sel == OPT_NPCS ? ">" : " ");
                graphics_draw_text(fb, 28, row_y[OPT_NPCS], "RIVAL NPCS");
                graphics_set_color(sel == OPT_NPCS ? col_white : (use_trk ? col_cyan : col_dim), 0);
                graphics_draw_text(fb, 134, row_y[OPT_NPCS],
                                   g_n64_cfg.demo_npcs ? "< ON (4 CARS) >" : "< OFF (SOLO) >");
            }

            /* Row 4: VIDEO MODE */
            {
                char vid_buf[32];
                snprintf(vid_buf, sizeof(vid_buf), "< %s >", video_mode_label(g_n64_cfg.video_mode));
                graphics_set_color(sel == OPT_VIDEO ? col_gold : col_label, 0);
                graphics_draw_text(fb, 18, row_y[OPT_VIDEO], sel == OPT_VIDEO ? ">" : " ");
                graphics_draw_text(fb, 28, row_y[OPT_VIDEO], "VIDEO");
                graphics_set_color(sel == OPT_VIDEO ? col_white : col_cyan, 0);
                graphics_draw_text(fb, 134, row_y[OPT_VIDEO], vid_buf);
            }

            /* Row 5: ASPECT RATIO */
            graphics_set_color(sel == OPT_ASPECT ? col_gold : col_label, 0);
            graphics_draw_text(fb, 18, row_y[OPT_ASPECT], sel == OPT_ASPECT ? ">" : " ");
            graphics_draw_text(fb, 28, row_y[OPT_ASPECT], "ASPECT");
            graphics_set_color(sel == OPT_ASPECT ? col_white : col_cyan, 0);
            graphics_draw_text(fb, 134, row_y[OPT_ASPECT],
                               g_n64_cfg.aspect_16_9 ? "< 16:9 WIDESCREEN >" : "< 4:3 ORIGINAL >");

            /* Row 6: MUSIC RENDER */
            {
                char mus_buf[32];
                snprintf(mus_buf, sizeof(mus_buf), "< %s >", music_mode_label(g_n64_cfg.music_mode));
                graphics_set_color(sel == OPT_MUSIC ? col_gold : col_label, 0);
                graphics_draw_text(fb, 18, row_y[OPT_MUSIC], sel == OPT_MUSIC ? ">" : " ");
                graphics_draw_text(fb, 28, row_y[OPT_MUSIC], "MUSIC DSP");
                graphics_set_color(sel == OPT_MUSIC ? col_white : col_cyan, 0);
                graphics_draw_text(fb, 134, row_y[OPT_MUSIC], mus_buf);
            }

            /* Row 7: OVERSCAN */
            {
                char ov_buf[24];
                if (g_n64_cfg.overscan <= 0)
                    snprintf(ov_buf, sizeof(ov_buf), "< OFF >");
                else
                    snprintf(ov_buf, sizeof(ov_buf), "< %d PX SAFE >", g_n64_cfg.overscan);
                graphics_set_color(sel == OPT_OVERSCAN ? col_gold : col_label, 0);
                graphics_draw_text(fb, 18, row_y[OPT_OVERSCAN], sel == OPT_OVERSCAN ? ">" : " ");
                graphics_draw_text(fb, 28, row_y[OPT_OVERSCAN], "OVERSCAN");
                graphics_set_color(sel == OPT_OVERSCAN ? col_white : col_cyan, 0);
                graphics_draw_text(fb, 134, row_y[OPT_OVERSCAN], ov_buf);
            }

            /* Row 8: 3D / SPRITE MODELS PAGE */
            graphics_set_color(sel == OPT_MODELS_PAGE ? col_gold : col_label, 0);
            graphics_draw_text(fb, 18, row_y[OPT_MODELS_PAGE], sel == OPT_MODELS_PAGE ? ">" : " ");
            graphics_draw_text(fb, 28, row_y[OPT_MODELS_PAGE], "3D / SPRITES");
            graphics_set_color(sel == OPT_MODELS_PAGE ? col_white : col_gold, 0);
            graphics_draw_text(fb, 134, row_y[OPT_MODELS_PAGE], "[OPEN PAGE 2 >>]");

            /* Controls section header + controller button tags */
            graphics_set_color(col_gold, 0);
            graphics_draw_text(fb, 14, 134, "N64 CONTROLS");
            graphics_set_color(col_dim, 0);
            graphics_draw_text(fb, 152, 134, "IN-RACE MAPPING");

            graphics_set_color(col_white, 0);
            graphics_draw_text(fb, 12, 148, "L");
            graphics_draw_text(fb, 133, 148, "R");
            graphics_set_color(col_cyan, 0);
            graphics_draw_text(fb, 88, 210, "Z");

            graphics_set_color(col_white, 0);
            graphics_draw_text(fb, 152, 148, "STICK/DPAD: Steer");
            graphics_set_color(col_blue, 0);
            graphics_draw_text(fb, 152, 158, "A (Blue)  : Gas/OK");
            graphics_set_color(col_green, 0);
            graphics_draw_text(fb, 152, 168, "B (Green) : Brake");
            graphics_set_color(col_cyan, 0);
            graphics_draw_text(fb, 152, 178, "Z / C-DN  : Boost");
            graphics_set_color(col_label, 0);
            graphics_draw_text(fb, 152, 188, "L / R     : Turn");
            graphics_set_color(col_gold, 0);
            graphics_draw_text(fb, 152, 198, "C-UP      : Camera");
            graphics_set_color(col_red, 0);
            graphics_draw_text(fb, 152, 208, "START     : Pause");
        } else {
            int all_3d = (g_n64_cfg.solid_wheels && g_n64_cfg.solid_eyes && g_n64_cfg.solid_trees);
            int all_sp = (!g_n64_cfg.solid_wheels && !g_n64_cfg.solid_eyes && !g_n64_cfg.solid_trees);

            /* MOPT_BACK */
            graphics_set_color(sel == MOPT_BACK ? col_gold : col_cyan, 0);
            graphics_draw_text(fb, 18, mrow_y[MOPT_BACK], sel == MOPT_BACK ? ">" : " ");
            graphics_draw_text(fb, 28, mrow_y[MOPT_BACK], "<< BACK TO MAIN MENU");

            /* MOPT_PRESET */
            graphics_set_color(sel == MOPT_PRESET ? col_gold : col_label, 0);
            graphics_draw_text(fb, 18, mrow_y[MOPT_PRESET], sel == MOPT_PRESET ? ">" : " ");
            graphics_draw_text(fb, 28, mrow_y[MOPT_PRESET], "QUICK PRESET");
            graphics_set_color(sel == MOPT_PRESET ? col_white : (all_3d ? col_green : (all_sp ? col_cyan : col_gold)), 0);
            graphics_draw_text(fb, 136, mrow_y[MOPT_PRESET],
                               all_3d ? "< ALL 3D MODELS >" : (all_sp ? "< ALL 2D SPRITES >" : "< CUSTOM (MIXED) >"));

            /* MOPT_WHEELS */
            graphics_set_color(sel == MOPT_WHEELS ? col_gold : col_label, 0);
            graphics_draw_text(fb, 18, mrow_y[MOPT_WHEELS], sel == MOPT_WHEELS ? ">" : " ");
            graphics_draw_text(fb, 28, mrow_y[MOPT_WHEELS], "CAR WHEELS");
            graphics_set_color(sel == MOPT_WHEELS ? col_white : (g_n64_cfg.solid_wheels ? col_green : col_cyan), 0);
            graphics_draw_text(fb, 136, mrow_y[MOPT_WHEELS],
                               g_n64_cfg.solid_wheels ? "< 3D RSP CYLINDER >" : "< 2D SPRITE >");

            /* MOPT_EYES */
            graphics_set_color(sel == MOPT_EYES ? col_gold : col_label, 0);
            graphics_draw_text(fb, 18, mrow_y[MOPT_EYES], sel == MOPT_EYES ? ">" : " ");
            graphics_draw_text(fb, 28, mrow_y[MOPT_EYES], "CAR EYES");
            graphics_set_color(sel == MOPT_EYES ? col_white : (g_n64_cfg.solid_eyes ? col_green : col_cyan), 0);
            graphics_draw_text(fb, 136, mrow_y[MOPT_EYES],
                               g_n64_cfg.solid_eyes ? "< 3D HALF-DOME >" : "< 2D SPRITE >");

            /* MOPT_TREES */
            graphics_set_color(sel == MOPT_TREES ? col_gold : col_label, 0);
            graphics_draw_text(fb, 18, mrow_y[MOPT_TREES], sel == MOPT_TREES ? ">" : " ");
            graphics_draw_text(fb, 28, mrow_y[MOPT_TREES], "TREES & BUSH");
            graphics_set_color(sel == MOPT_TREES ? col_white : (g_n64_cfg.solid_trees ? col_green : col_cyan), 0);
            graphics_draw_text(fb, 136, mrow_y[MOPT_TREES],
                               g_n64_cfg.solid_trees ? "< 3D POLYGONS >" : "< 2D SPRITE >");

            /* MOPT_RENDER */
            graphics_set_color(sel == MOPT_RENDER ? col_gold : col_label, 0);
            graphics_draw_text(fb, 18, mrow_y[MOPT_RENDER], sel == MOPT_RENDER ? ">" : " ");
            graphics_draw_text(fb, 28, mrow_y[MOPT_RENDER], "RENDER MODE");
            graphics_set_color(sel == MOPT_RENDER ? col_white : (g_n64_cfg.fast_render ? col_green : col_cyan), 0);
            graphics_draw_text(fb, 136, mrow_y[MOPT_RENDER],
                               g_n64_cfg.fast_render ? "< FAST (1-CYCLE) >" : "< QUALITY (FOG) >");

            /* MOPT_PERF */
            {
                char pbuf[24];
                snprintf(pbuf, sizeof(pbuf), "< %s >", perf_hud_label(g_n64_cfg.perf_hud));
                graphics_set_color(sel == MOPT_PERF ? col_gold : col_label, 0);
                graphics_draw_text(fb, 18, mrow_y[MOPT_PERF], sel == MOPT_PERF ? ">" : " ");
                graphics_draw_text(fb, 28, mrow_y[MOPT_PERF], "PERF HUD");
                graphics_set_color(sel == MOPT_PERF ? col_white : (g_n64_cfg.perf_hud ? col_green : col_dim), 0);
                graphics_draw_text(fb, 136, mrow_y[MOPT_PERF], pbuf);
            }

            /* MOPT_LAUNCH */
            graphics_set_color(sel == MOPT_LAUNCH ? col_green : col_white, 0);
            graphics_draw_text(fb, 18, mrow_y[MOPT_LAUNCH], sel == MOPT_LAUNCH ? ">" : " ");
            graphics_draw_text(fb, 28, mrow_y[MOPT_LAUNCH], launch_txt);

            /* Lower card: MODEL OPTIONS GUIDE */
            graphics_set_color(col_gold, 0);
            graphics_draw_text(fb, 14, 134, "MODEL OPTIONS GUIDE");
            graphics_set_color(col_dim, 0);
            graphics_draw_text(fb, 182, 134, "EEPROM AUTO-SAVE");

            graphics_set_color(col_white, 0);
            graphics_draw_text(fb, 14, 145, "QUICK PRESET : Flip all 3 at once");
            graphics_set_color(col_label, 0);
            graphics_draw_text(fb, 14, 154, "CAR WHEELS   : 3D cylinder / 2D tire");
            graphics_set_color(col_label, 0);
            graphics_draw_text(fb, 14, 163, "CAR EYES     : 3D half-dome / 2D eye");
            graphics_set_color(col_label, 0);
            graphics_draw_text(fb, 14, 172, "TREES & BUSH : 3D polygons / 2D tree");
            graphics_set_color(col_label, 0);
            graphics_draw_text(fb, 14, 181, "RENDER MODE  : Quality fog vs 1-cyc FPS");
            graphics_set_color(col_green, 0);
            graphics_draw_text(fb, 14, 190, "PERF HUD     : FPS/CPU/RDP (L+R+CDn)");
            graphics_set_color(col_cyan, 0);
            graphics_draw_text(fb, 14, 200, "L / R        : Switch Page 1 <-> 2");
            graphics_set_color(col_gold, 0);
            graphics_draw_text(fb, 14, 210, "A:Toggle  B:Back  START:Launch Game");
        }

        /* Bottom footer bar */
        if (!user_interacted && auto_start_sec > 0 && rem_sec > 0) {
            char fbuf[48];
            snprintf(fbuf, sizeof(fbuf), "START:GO  AUTO-BOOT %us (MOVE TO HOLD)",
                     (unsigned)rem_sec);
            graphics_set_color(col_gold, 0);
            graphics_draw_text(fb, 8 + ov_nudge, 229 - ov_nudge, fbuf);
        } else if (page == 0) {
            graphics_set_color(col_cyan, 0);
            graphics_draw_text(fb, 8 + ov_nudge, 229 - ov_nudge, "L/R:3D MODELS  A:SET  START:GO");
        } else {
            graphics_set_color(col_cyan, 0);
            graphics_draw_text(fb, 8 + ov_nudge, 229 - ov_nudge, "L/R or B:MAIN  A:TOGGLE  START:GO");
        }

        display_show(fb);
        anim_tick++;

        /* Pace cleanly to ~60 Hz so triple-buffering never spins faster than VSync */
        while ((timer_ticks() - frame_t0) < (uint64_t)(TICKS_PER_SECOND / 60)) {
            /* spin cleanly */
        }
    }

    n64_cfg_save();

    /* Clean black transition frame */
    surface_t *fb = display_get();
    graphics_fill_screen(fb, graphics_make_color(0, 0, 0, 255));
    display_show(fb);
}
