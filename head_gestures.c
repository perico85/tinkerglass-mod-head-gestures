/*
 * head_gestures.c — thin dji_glasses preload bridge for Head Gestures (Goggles 3, fw 01.00.1600).
 *
 * Responsibilities inside dji_glasses (kept minimal for crash isolation):
 *   1. Starts head_gestures_daemon at session boot when auto_start=1 (and stops it on live
 *      config change if auto_start is turned off).
 *   2. Samples verified DJI runtime state strictly on the Embedded Wizard UI thread via
 *      core.display->ui_post (DuOSDCommonStatus connected/armed with fail-closed link-loss
 *      retention, RecordManager::getRecState(), and VstManager::getVstState()).
 *   3. Serves an owner-only (0600) non-blocking AF_UNIX SOCK_STREAM bridge socket in
 *      run/head_gestures/bridge.sock so head_gestures_daemon queries live state and dispatches
 *      single-byte commands purely in RAM (zero flash writes for live state):
 *        '?'  Return current live state snapshot
 *        'R'  Toggle goggles 1080p DVR on UI thread (RecordManager; blocks stop while armed unless allowed)
 *        'M'  Toggle buzzer Quick Mute (interposes gs_buzzer_playback; auto-clears if daemon stops)
 *        'U'  Explicitly clear buzzer Quick Mute
 *        'V'  Toggle Real View on UI thread (single toggle; strictly refused while armed or in Analog/fpvOS)
 *        'C'  Open console via TG_FILE_LAUNCH (strictly refused while armed)
 *
 * All 100 Hz IMU handling, gesture DSP, thermal/battery/SD telemetry, and overlay rendering
 * live in the separate head_gestures_daemon process.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#include "tg.h"
#include "tg_request.h"
#include "tg_sym.h"
#include "gesture.h"

TG_MOD("head_gestures");

enum { REC_IDLE = 1, REC_STARTING = 2, REC_RECORDING = 3, REC_STOPPING = 4 };

typedef int (*gs_playback_fn)(void *, unsigned int, unsigned int, int);

static const tg_host *H;
static const tg_display_api *g_display;
static volatile int g_active;
static volatile int g_quick_mute;
static volatile int g_auto_start = 1;
static volatile int g_allow_stop_armed = 0;
static volatile int g_want_restart_check;
static gs_playback_fn g_real_note;

static char g_daemon_bin[300];
static char g_run_dir[256];
static char g_cfg_file[256];
static char g_bridge_sock[256];
static char g_daemon_lock[280];

/* Verified DJI Goggles 3 fw 01.00.1600 symbols (matching mods/analog & core.display) */
static struct {
    void *(*auto_object)(void *, void *);
    void *status, *status_class;
    int (*connected)(void *), (*motors)(void *);

    void *(*rec_get)(void);
    int (*rec_start)(void *), (*rec_stop)(void *), (*rec_state)(void *);
    void **rec_instance;

    void *(*vst_get)(void);
    int (*vst_state)(void *);
    void (*vst_toggle)(void *);
    void *(*vlv_get)(void);
    void (*vlv_toggle)(void *);
} D;

/* Fail-closed until UI thread confirms valid symbols and status object. */
static volatile int g_connected = 0;
static volatile int g_armed = 1;
static int g_osd_known = 0; /* UI thread only */
static volatile int g_rec_now = 0;
static volatile int g_vst_now = 0;
static volatile int g_ui_pending = 0;

/* UI-thread DVR toggle state */
static volatile int g_rec_pending = 0;
static volatile int g_rec_seq = 0;
static volatile int g_rec_err = 0;
static volatile int g_rec_action = 0;

/* UI-thread Real View toggle handoff (worker tracks completion without blocking UI thread) */
static volatile int g_vst_pending = 0;
static volatile int g_vst_req_done = 0;
static volatile int g_vst_dispatched = 0;
static volatile int g_vst_was_open = 0;
static volatile int g_vst_seq = 0;
static volatile int g_vst_ok = 0;
static volatile int g_vst_open = 0;

/* Worker-computed counters served directly from RAM over bridge.sock */
static int g_flight_s = 0;
static int g_rec_s = 0;
static int g_analog_now = 0;
static int g_fpvos_now = 0;

static int64_t mono_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

static int64_t mono_s(void) { return mono_ms() / 1000; }

/* Exported: silences buzzer notes strictly while Quick Mute is active; otherwise transparent. */
__attribute__((visibility("default")))
int gs_buzzer_playback(void *buzzer, unsigned int hz, unsigned int duty, int ms) {
    if (__atomic_load_n(&g_active, __ATOMIC_ACQUIRE) &&
        __atomic_load_n(&g_quick_mute, __ATOMIC_RELAXED)) {
        if (ms > 0) usleep((useconds_t)ms * 1000u);
        return 0;
    }
    gs_playback_fn real = __atomic_load_n(&g_real_note, __ATOMIC_RELAXED);
    if (!real) {
        real = (gs_playback_fn)dlsym(RTLD_NEXT, "gs_buzzer_playback");
        __atomic_store_n(&g_real_note, real, __ATOMIC_RELAXED);
    }
    return real ? real(buzzer, hz, duty, ms) : -1;
}

static void resolve_dji_symbols(void) {
    *(void **)&D.auto_object = tg_sym("EwGetAutoObject");
    D.status = tg_sym("DuOSDgCommonStatus");
    D.status_class = tg_sym("__vmt_DuOSDCommonStatus");
    *(void **)&D.connected = tg_sym("DuOSDCommonStatus_OnGetIsUavConnectedProp");
    *(void **)&D.motors = tg_sym("DuOSDCommonStatus_OnGetIsMotorUpProp");

    *(void **)&D.rec_get = tg_sym("_ZN13RecordManager11getInstanceEv");
    *(void **)&D.rec_start = tg_sym("_ZN13RecordManager11startRecordEv");
    *(void **)&D.rec_stop = tg_sym("_ZN13RecordManager10stopRecordEv");
    *(void **)&D.rec_state = tg_sym("_ZN13RecordManager11getRecStateEv");
    D.rec_instance = (void **)tg_sym("_ZN13RecordManager9mInstanceE");

    *(void **)&D.vst_get = tg_sym("_ZN10VstManager11getInstanceEv");
    *(void **)&D.vst_state = tg_sym("_ZNK10VstManager11getVstStateEv");
    *(void **)&D.vst_toggle = tg_sym("_ZN10VstManager29triggerNormalVstToggleRequestEv");
    *(void **)&D.vlv_get = tg_sym("_ZN16VirtualLvManager11getInstanceEv");
    *(void **)&D.vlv_toggle = tg_sym("_ZN16VirtualLvManager32triggerVirtualToggleRequestByIMUEv");
    TG_LOG(H, TG_INFO, "symbols: osd=%d rec=%d vst=%d vlv=%d",
           (D.auto_object && D.status && D.status_class && D.connected && D.motors) ? 1 : 0,
           (D.rec_get && D.rec_start && D.rec_stop && D.rec_state) ? 1 : 0,
           (D.vst_get && D.vst_state && D.vst_toggle) ? 1 : 0,
           (D.vlv_get && D.vlv_toggle) ? 1 : 0);
}

/* ---- UI-thread callbacks (ALL DJI object access lives here via ui_post) --- */

static int vst_active_ui(void) {
    if (!D.vst_get || !D.vst_state) return 0;
    void *v = D.vst_get();
    return v && (D.vst_state(v) & 1);
}

static int rec_active_ui(void) {
    void *rm = D.rec_instance ? *D.rec_instance : NULL;
    if (!rm || !D.rec_state) return 0;
    int st = D.rec_state(rm);
    return st == REC_STARTING || st == REC_RECORDING;
}

static void sample_ui_status(void *arg) {
    (void)arg;
    int sym_ok = (D.auto_object && D.status && D.status_class && D.connected && D.motors) ? 1 : 0;
    void *s = sym_ok ? D.auto_object(D.status, D.status_class) : NULL;
    int conn = s ? ((D.connected(s) & 0xff) != 0) : 0;
    int motors = (s && conn) ? ((D.motors(s) & 0xff) != 0) : 0;
    int prev_arm = __atomic_load_n(&g_armed, __ATOMIC_RELAXED);
    int arm = hg_eval_armed_state(sym_ok, s != NULL, conn, motors, &g_osd_known, prev_arm);

    __atomic_store_n(&g_connected, conn, __ATOMIC_RELAXED);
    __atomic_store_n(&g_armed, arm, __ATOMIC_RELAXED);
    __atomic_store_n(&g_rec_now, rec_active_ui(), __ATOMIC_RELAXED);
    __atomic_store_n(&g_vst_now, vst_active_ui(), __ATOMIC_RELAXED);
    __atomic_store_n(&g_ui_pending, 0, __ATOMIC_RELEASE);
}

static void ui_do_record_toggle(void *arg) {
    (void)arg;
    if (!D.rec_get || !D.rec_start || !D.rec_stop || !D.rec_state) {
        TG_LOG(H, TG_WARN, "record toggle: RecordManager symbols unavailable");
        __atomic_store_n(&g_rec_err, HG_REC_ERR_NO_SERVICE, __ATOMIC_RELAXED);
        __atomic_store_n(&g_rec_action, 1, __ATOMIC_RELAXED);
        __atomic_add_fetch(&g_rec_seq, 1, __ATOMIC_RELEASE);
        __atomic_store_n(&g_rec_pending, 0, __ATOMIC_RELEASE);
        return;
    }
    void *rm = D.rec_get();
    if (!rm) {
        TG_LOG(H, TG_WARN, "record toggle: RecordManager instance is NULL");
        __atomic_store_n(&g_rec_err, HG_REC_ERR_NO_SERVICE, __ATOMIC_RELAXED);
        __atomic_store_n(&g_rec_action, 1, __ATOMIC_RELAXED);
        __atomic_add_fetch(&g_rec_seq, 1, __ATOMIC_RELEASE);
        __atomic_store_n(&g_rec_pending, 0, __ATOMIC_RELEASE);
        return;
    }
    int st = D.rec_state(rm);
    if (st == REC_STOPPING) {
        __atomic_store_n(&g_rec_err, HG_REC_ERR_STOPPING, __ATOMIC_RELAXED);
        __atomic_store_n(&g_rec_action, 0, __ATOMIC_RELAXED);
        __atomic_add_fetch(&g_rec_seq, 1, __ATOMIC_RELEASE);
        __atomic_store_n(&g_rec_pending, 0, __ATOMIC_RELEASE);
        return;
    }
    int want_start = !(st == REC_STARTING || st == REC_RECORDING);
    if (!want_start && __atomic_load_n(&g_armed, __ATOMIC_RELAXED) &&
        !__atomic_load_n(&g_allow_stop_armed, __ATOMIC_RELAXED)) {
        TG_LOG(H, TG_INFO, "gesture: DVR stop blocked while aircraft is armed");
        __atomic_store_n(&g_rec_err, HG_REC_ERR_ARMED_STOP, __ATOMIC_RELAXED);
        __atomic_store_n(&g_rec_action, 0, __ATOMIC_RELAXED);
        __atomic_add_fetch(&g_rec_seq, 1, __ATOMIC_RELEASE);
        __atomic_store_n(&g_rec_pending, 0, __ATOMIC_RELEASE);
        return;
    }
    int r = want_start ? D.rec_start(rm) : D.rec_stop(rm);
    __atomic_store_n(&g_rec_err, r, __ATOMIC_RELAXED);
    __atomic_store_n(&g_rec_action, want_start, __ATOMIC_RELAXED);
    if (r == 0) __atomic_store_n(&g_rec_now, want_start, __ATOMIC_RELAXED);
    __atomic_add_fetch(&g_rec_seq, 1, __ATOMIC_RELEASE);
    __atomic_store_n(&g_rec_pending, 0, __ATOMIC_RELEASE);
    TG_LOG(H, r ? TG_WARN : TG_INFO, "gesture: DVR %s (was %d): %d",
           want_start ? "start" : "stop", st, r);
}

/* Fires AT MOST ONE Real View toggle on the UI thread (never double-fires both VLV and VST). */
static void ui_do_realview_toggle(void *arg) {
    int ext_blocked = (int)(intptr_t)arg;
    int has_vlv = (D.vlv_get && D.vlv_toggle);
    int has_vst = (D.vst_get && D.vst_state && D.vst_toggle);
    int open_now = vst_active_ui();
    __atomic_store_n(&g_vst_now, open_now, __ATOMIC_RELAXED);

    int dispatched = 0;
    if (!has_vlv && !has_vst) {
        TG_LOG(H, TG_WARN, "realview toggle: VstManager/VirtualLvManager symbols unavailable");
    } else if (!open_now && (__atomic_load_n(&g_armed, __ATOMIC_RELAXED) || ext_blocked)) {
        TG_LOG(H, TG_INFO, "gesture: Real View blocked (%s)",
               __atomic_load_n(&g_armed, __ATOMIC_RELAXED) ? "aircraft armed or unknown" : "Analog/fpvOS active");
    } else if (has_vlv) {
        void *vlv = D.vlv_get();
        if (vlv) {
            D.vlv_toggle(vlv);
            dispatched = 1;
            TG_LOG(H, TG_INFO, "gesture: Real View (VirtualLv) %s", open_now ? "closing" : "opening");
        }
    } else if (has_vst) {
        void *v = D.vst_get();
        if (v) {
            D.vst_toggle(v);
            dispatched = 1;
            TG_LOG(H, TG_INFO, "gesture: Real View (NormalVst) %s", open_now ? "closing" : "opening");
        }
    }

    __atomic_store_n(&g_vst_was_open, open_now, __ATOMIC_RELAXED);
    __atomic_store_n(&g_vst_dispatched, dispatched, __ATOMIC_RELAXED);
    __atomic_store_n(&g_vst_req_done, 1, __ATOMIC_RELEASE);
}

/* ---- Worker-thread lock & launch helpers (never called on UI thread) ------ */

static int lock_is_held(const char *path) {
    int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return 0;
    int held = flock(fd, LOCK_SH | LOCK_NB) != 0;
    close(fd);
    return held;
}

static int analog_active(void) {
    char p[256];
    snprintf(p, sizeof p, "%s/service.lock", TG_PATH_ANALOG_DIR);
    return lock_is_held(p);
}

static int fpvos_active(void) {
    char p[256];
    snprintf(p, sizeof p, "%s/fpvos/view.lock", TG_PATH_RUN);
    return lock_is_held(p);
}

static void open_console(void) {
    if (__atomic_load_n(&g_armed, __ATOMIC_RELAXED)) {
        TG_LOG(H, TG_INFO, "gesture: Open Console blocked while aircraft is armed");
        return;
    }
    static const char line[] = "core.settings\n";
    char prefix[300], path[TG_REQUEST_PATH];
    snprintf(prefix, sizeof prefix, "%s/%s", TG_PATH_RUN, TG_FILE_LAUNCH);
    if (tg_request_put(prefix, "head_gestures", line, sizeof line - 1, path, sizeof path) < 0)
        TG_LOG(H, TG_WARN, "gesture: Open Console request failed: %s", strerror(errno));
    else
        TG_LOG(H, TG_INFO, "gesture: Open Console requested");
}

static void run_daemon_ctl(const char *cmd, int watch_pid) {
    extern char **environ;
    static char *env[256];
    char env_run[300], env_cfg[300], env_root[128], env_cur[128], env_id[48];
    char pid_arg[32];
    int n = 0;
    for (int i = 0; environ[i] && n < 248; i++)
        if (strncmp(environ[i], "LD_PRELOAD=", 11) && strncmp(environ[i], "TG_", 3))
            env[n++] = environ[i];
    snprintf(env_id, sizeof env_id, "TG_MOD_ID=head_gestures");
    snprintf(env_run, sizeof env_run, "TG_RUN_DIR=%s", g_run_dir);
    snprintf(env_cfg, sizeof env_cfg, "TG_CONFIG_FILE=%s", g_cfg_file);
    snprintf(env_root, sizeof env_root, "TG_RUN_ROOT=%s", TG_PATH_RUN);
    snprintf(env_cur, sizeof env_cur, "TG_CURRENT_DIR=%s", TG_PATH_CURRENT);
    env[n++] = env_id;
    env[n++] = env_run;
    env[n++] = env_cfg;
    env[n++] = env_root;
    env[n++] = env_cur;
    env[n] = NULL;

    snprintf(pid_arg, sizeof pid_arg, "%d", watch_pid);
    char *argv_start[] = { g_daemon_bin, (char *)cmd, (char *)"--watch-pid", pid_arg, NULL };
    char *argv_stop[]  = { g_daemon_bin, (char *)cmd, NULL };
    char **argv = watch_pid > 0 ? argv_start : argv_stop;

    pid_t pid = fork();
    if (pid == 0) {
        if (fork() != 0) _exit(0);
        setsid();
        int nul = open("/dev/null", O_RDWR);
        if (nul >= 0) { dup2(nul, 0); dup2(nul, 1); dup2(nul, 2); }
        for (int fd = 3; fd < 1024; fd++) close(fd);
        execve(g_daemon_bin, argv, env);
        _exit(127);
    }
    if (pid > 0) waitpid(pid, NULL, 0);
}

static int open_bridge_socket(void) {
    struct sockaddr_un a;
    memset(&a, 0, sizeof a);
    a.sun_family = AF_UNIX;
    if (snprintf(a.sun_path, sizeof a.sun_path, "%s", g_bridge_sock) >= (int)sizeof a.sun_path)
        return -1;
    unlink(g_bridge_sock);
    int fd = socket(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (fd < 0) return -1;
    if (bind(fd, (struct sockaddr *)&a, sizeof a) < 0) {
        close(fd);
        return -1;
    }
    chmod(g_bridge_sock, 0600);
    if (listen(fd, 8) < 0) {
        close(fd);
        unlink(g_bridge_sock);
        return -1;
    }
    return fd;
}

static int format_live_state(char *buf, size_t cap) {
    return snprintf(buf, cap,
                    "pid=%d\nconnected=%d\narmed=%d\nrec=%d\nvst=%d\nmuted=%d\nanalog=%d\nfpvos=%d\n"
                    "flight_s=%d\nrec_s=%d\nrec_seq=%d\nrec_err=%d\nrec_action=%d\n"
                    "vst_seq=%d\nvst_ok=%d\nvst_open=%d\n",
                    (int)getpid(),
                    __atomic_load_n(&g_connected, __ATOMIC_RELAXED),
                    __atomic_load_n(&g_armed, __ATOMIC_RELAXED),
                    __atomic_load_n(&g_rec_now, __ATOMIC_RELAXED),
                    __atomic_load_n(&g_vst_now, __ATOMIC_RELAXED),
                    __atomic_load_n(&g_quick_mute, __ATOMIC_RELAXED),
                    g_analog_now,
                    g_fpvos_now,
                    g_flight_s,
                    g_rec_s,
                    __atomic_load_n(&g_rec_seq, __ATOMIC_ACQUIRE),
                    __atomic_load_n(&g_rec_err, __ATOMIC_RELAXED),
                    __atomic_load_n(&g_rec_action, __ATOMIC_RELAXED),
                    __atomic_load_n(&g_vst_seq, __ATOMIC_ACQUIRE),
                    __atomic_load_n(&g_vst_ok, __ATOMIC_RELAXED),
                    __atomic_load_n(&g_vst_open, __ATOMIC_RELAXED));
}

static int read_bool_cfg(const char *key, int dflt) {
    char v[16];
    if (H->cfg_get(NULL, key, v, sizeof v) <= 0) return dflt;
    return hg_parse_bool(v, dflt);
}

static void dispatch_cmd(char c, int *vst_watch_active, int64_t *vst_watch_deadline) {
    if (c == 'R') {
        if (g_display && !__atomic_exchange_n(&g_rec_pending, 1, __ATOMIC_ACQ_REL)) {
            if (g_display->ui_post(ui_do_record_toggle, NULL) < 0)
                __atomic_store_n(&g_rec_pending, 0, __ATOMIC_RELEASE);
        }
    } else if (c == 'M') {
        int m = !__atomic_load_n(&g_quick_mute, __ATOMIC_RELAXED);
        __atomic_store_n(&g_quick_mute, m, __ATOMIC_RELAXED);
        TG_LOG(H, TG_INFO, "gesture: Quick Mute %s", m ? "ON" : "OFF");
    } else if (c == 'U') {
        if (__atomic_exchange_n(&g_quick_mute, 0, __ATOMIC_RELAXED))
            TG_LOG(H, TG_INFO, "gesture: Quick Mute cleared");
    } else if (c == 'V') {
        if (g_display && !*vst_watch_active &&
            !__atomic_exchange_n(&g_vst_pending, 1, __ATOMIC_ACQ_REL)) {
            int ext_blk = (analog_active() || fpvos_active()) ? 1 : 0;
            __atomic_store_n(&g_vst_req_done, 0, __ATOMIC_RELAXED);
            if (g_display->ui_post(ui_do_realview_toggle, (void *)(intptr_t)ext_blk) < 0) {
                __atomic_store_n(&g_vst_pending, 0, __ATOMIC_RELEASE);
            } else {
                *vst_watch_active = 1;
                *vst_watch_deadline = mono_ms() + 1200;
            }
        }
    } else if (c == 'C') {
        open_console();
    }
}

static void *worker(void *arg) {
    (void)arg;
    int srv = open_bridge_socket();
    if (srv < 0) TG_LOG(H, TG_WARN, "bridge socket failed: %s", strerror(errno));

    /* Settle briefly so dji_glasses & core.hub are up before spawning the daemon */
    for (int i = 0; i < 12; i++) usleep(250000);
    resolve_dji_symbols();

    if (__atomic_load_n(&g_auto_start, __ATOMIC_RELAXED)) {
        TG_LOG(H, TG_INFO, "starting head_gestures_daemon (auto_start=1)");
        run_daemon_ctl("start", (int)getpid());
    }

    int64_t armed_since = 0, rec_since = 0;
    int last_flight_s = 0, was_armed = 0, was_rec = 0;
    int64_t last_sample_ms = 0;
    int vst_watch_active = 0;
    int64_t vst_watch_deadline = 0;

    for (;;) {
        int poll_ms = vst_watch_active ? 60 : 250;
        if (srv >= 0) {
            struct pollfd p = { srv, POLLIN, 0 };
            if (poll(&p, 1, poll_ms) > 0 && (p.revents & POLLIN)) {
                for (int burst = 0; burst < 16; burst++) {
                    int cfd = accept4(srv, NULL, NULL, SOCK_NONBLOCK | SOCK_CLOEXEC);
                    if (cfd < 0) break;
                    char cmd = '?';
                    struct pollfd cp = { cfd, POLLIN, 0 };
                    if (poll(&cp, 1, 50) > 0) (void)!read(cfd, &cmd, 1);
                    if (cmd != '?') dispatch_cmd(cmd, &vst_watch_active, &vst_watch_deadline);
                    char buf[512];
                    int n = format_live_state(buf, sizeof buf);
                    if (n > 0 && (size_t)n < sizeof buf) (void)!write(cfd, buf, (size_t)n);
                    close(cfd);
                }
            }
        } else {
            usleep((useconds_t)poll_ms * 1000u);
        }

        /* Handle live auto_start toggle */
        if (__atomic_exchange_n(&g_want_restart_check, 0, __ATOMIC_ACQUIRE)) {
            int want = __atomic_load_n(&g_auto_start, __ATOMIC_RELAXED);
            TG_LOG(H, TG_INFO, "auto_start changed to %d", want);
            if (!want && __atomic_exchange_n(&g_quick_mute, 0, __ATOMIC_RELAXED))
                TG_LOG(H, TG_INFO, "Quick Mute auto-cleared (auto_start off)");
            run_daemon_ctl(want ? "start" : "stop", want ? (int)getpid() : 0);
        }

        /* Safety: never leave Quick Mute stuck ON if daemon was toggled off or exited */
        if (__atomic_load_n(&g_quick_mute, __ATOMIC_RELAXED) && !lock_is_held(g_daemon_lock)) {
            __atomic_store_n(&g_quick_mute, 0, __ATOMIC_RELAXED);
            TG_LOG(H, TG_INFO, "Quick Mute auto-cleared (daemon stopped)");
        }

        int64_t now = mono_ms();
        int sample_interval = vst_watch_active ? 80 : 250;
        if (g_display && now - last_sample_ms >= sample_interval &&
            !__atomic_load_n(&g_ui_pending, __ATOMIC_ACQUIRE)) {
            last_sample_ms = now;
            __atomic_store_n(&g_ui_pending, 1, __ATOMIC_RELEASE);
            if (g_display->ui_post(sample_ui_status, NULL) < 0)
                __atomic_store_n(&g_ui_pending, 0, __ATOMIC_RELEASE);
        }

        /* Complete pending Real View watch off the UI thread (zero double-toggle) */
        if (vst_watch_active && __atomic_load_n(&g_vst_req_done, __ATOMIC_ACQUIRE)) {
            int disp = __atomic_load_n(&g_vst_dispatched, __ATOMIC_RELAXED);
            int was_open = __atomic_load_n(&g_vst_was_open, __ATOMIC_RELAXED);
            int cur_open = __atomic_load_n(&g_vst_now, __ATOMIC_RELAXED);
            if (!disp) {
                __atomic_store_n(&g_vst_ok, 0, __ATOMIC_RELAXED);
                __atomic_store_n(&g_vst_open, cur_open, __ATOMIC_RELAXED);
                __atomic_add_fetch(&g_vst_seq, 1, __ATOMIC_RELEASE);
                __atomic_store_n(&g_vst_pending, 0, __ATOMIC_RELEASE);
                vst_watch_active = 0;
            } else if (cur_open != was_open || !D.vst_state) {
                __atomic_store_n(&g_vst_ok, 1, __ATOMIC_RELAXED);
                __atomic_store_n(&g_vst_open, D.vst_state ? cur_open : !was_open, __ATOMIC_RELAXED);
                __atomic_add_fetch(&g_vst_seq, 1, __ATOMIC_RELEASE);
                __atomic_store_n(&g_vst_pending, 0, __ATOMIC_RELEASE);
                vst_watch_active = 0;
            } else if (now >= vst_watch_deadline) {
                TG_LOG(H, TG_WARN, "gesture: Real View state did not change within 1.2 s (was %d)", was_open);
                __atomic_store_n(&g_vst_ok, 0, __ATOMIC_RELAXED);
                __atomic_store_n(&g_vst_open, cur_open, __ATOMIC_RELAXED);
                __atomic_add_fetch(&g_vst_seq, 1, __ATOMIC_RELEASE);
                __atomic_store_n(&g_vst_pending, 0, __ATOMIC_RELEASE);
                vst_watch_active = 0;
            }
        }

        int armed = __atomic_load_n(&g_armed, __ATOMIC_RELAXED);
        int rec = __atomic_load_n(&g_rec_now, __ATOMIC_RELAXED);
        g_analog_now = analog_active();
        g_fpvos_now = fpvos_active();

        int64_t now_s = mono_s();
        if (armed && !was_armed) armed_since = now_s;
        else if (!armed && was_armed && armed_since > 0) last_flight_s = (int)(now_s - armed_since);
        was_armed = armed;
        g_flight_s = armed && armed_since > 0 ? (int)(now_s - armed_since) : last_flight_s;

        if (rec && !was_rec) rec_since = now_s;
        else if (!rec) rec_since = 0;
        was_rec = rec;
        g_rec_s = rec && rec_since > 0 ? (int)(now_s - rec_since) : 0;
    }
    return NULL;
}

__attribute__((visibility("default")))
void tg_mod_changed(int what) {
    if (!(what & TG_CHANGED_CONFIG) || !__atomic_load_n(&g_active, __ATOMIC_ACQUIRE)) return;
    int a = read_bool_cfg("auto_start", 1);
    if (a != __atomic_exchange_n(&g_auto_start, a, __ATOMIC_RELAXED))
        __atomic_store_n(&g_want_restart_check, 1, __ATOMIC_RELEASE);
    __atomic_store_n(&g_allow_stop_armed, read_bool_cfg("allow_stop_armed", 0), __ATOMIC_RELAXED);
}

__attribute__((visibility("default")))
int tg_mod_init(const tg_host *host) {
    H = host;
    g_display = (const tg_display_api *)H->service_get(TG_SERVICE_DISPLAY, 2);

    char files[200];
    if (H->path(TG_PATH_KIND_FILES, NULL, files, sizeof files) < 0 ||
        H->path(TG_PATH_KIND_RUN, NULL, g_run_dir, sizeof g_run_dir) < 0 ||
        H->path(TG_PATH_KIND_CONFIG, NULL, g_cfg_file, sizeof g_cfg_file) < 0) {
        TG_LOG(H, TG_ERROR, "paths unavailable");
        return -1;
    }
    mkdir(g_run_dir, 0771);
    snprintf(g_daemon_bin, sizeof g_daemon_bin, "%s/bin/head_gestures_daemon", files);
    snprintf(g_bridge_sock, sizeof g_bridge_sock, "%s/%s", g_run_dir, HG_BRIDGE_SOCK_NAME);
    snprintf(g_daemon_lock, sizeof g_daemon_lock, "%s/daemon.lock", g_run_dir);
    g_auto_start = read_bool_cfg("auto_start", 1);
    g_allow_stop_armed = read_bool_cfg("allow_stop_armed", 0);

    pthread_t th;
    pthread_attr_t attr;
    pthread_attr_init(&attr);
    pthread_attr_setdetachstate(&attr, PTHREAD_CREATE_DETACHED);
    int r = pthread_create(&th, &attr, worker, NULL);
    pthread_attr_destroy(&attr);
    if (r != 0) {
        TG_LOG(H, TG_ERROR, "worker thread failed");
        return -1;
    }
    __atomic_store_n(&g_active, 1, __ATOMIC_RELEASE);
    TG_LOG(H, TG_INFO, "head_gestures loaded (auto_start=%d, allow_stop_armed=%d)",
           g_auto_start, g_allow_stop_armed);
    return 0;
}
