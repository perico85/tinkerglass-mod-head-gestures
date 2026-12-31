// SPDX-License-Identifier: AGPL-3.0-or-later
/*
 * osmo_cli_parse.h — Minimal standalone parser for optional companion osmo_action_cli output.
 */
#ifndef HG_OSMO_CLI_PARSE_H
#define HG_OSMO_CLI_PARSE_H

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct {
    int  ok;
    int  recording;
    int  battery_pct;
    int  sd_mb;
    int  rec_s;
    char err_code[32];
    char detail[80];
} osmo_cli_res_t;

typedef struct {
    char title[48];
    char sub[80];
    int  tone; /* 0 = grey/stopped, 1 = red/rec, 2 = amber/warn, 3 = green/ok */
} osmo_toast_t;

static inline void osmo_parse_cli_output(const char *text, osmo_cli_res_t *r)
{
    memset(r, 0, sizeof *r);
    r->recording = -1;
    r->battery_pct = -1;
    r->sd_mb = -1;
    if (!text || !*text) {
        snprintf(r->err_code, sizeof r->err_code, "no_response");
        snprintf(r->detail, sizeof r->detail, "osmo_action_cli gave no output");
        return;
    }
    for (const char *l = text; l && *l; ) {
        const char *nl = strchr(l, '\n');
        size_t len = nl ? (size_t)(nl - l) : strlen(l);
        if (len && l[len - 1] == '\r') len--;
        if (len >= 3 && len < 220) {
            char line[220];
            memcpy(line, l, len);
            line[len] = 0;
            if (!strncmp(line, "OK ", 3) || !strcmp(line, "OK")) {
                r->ok = 1;
                r->err_code[0] = 0;
                const char *p = line + 2, *k;
                if ((k = strstr(p, "rec=")))    r->recording = atoi(k + 4);
                if ((k = strstr(p, "bat=")))    r->battery_pct = atoi(k + 4);
                if ((k = strstr(p, "sd=")))     r->sd_mb = atoi(k + 3);
                if ((k = strstr(p, "rec_s=")))  r->rec_s = atoi(k + 6);
                if ((k = strstr(p, "msg=")))    snprintf(r->detail, sizeof r->detail, "%.*s", (int)(sizeof r->detail - 1), k + 4);
            } else if (!strncmp(line, "ERR ", 4)) {
                r->ok = 0;
                const char *sp = strchr(line + 4, ' ');
                if (sp) {
                    size_t cl = (size_t)(sp - (line + 4));
                    if (cl >= sizeof r->err_code) cl = sizeof r->err_code - 1;
                    memcpy(r->err_code, line + 4, cl);
                    r->err_code[cl] = 0;
                    snprintf(r->detail, sizeof r->detail, "%.*s", (int)(sizeof r->detail - 1), sp + 1);
                } else {
                    snprintf(r->err_code, sizeof r->err_code, "%.*s", (int)(sizeof r->err_code - 1), line + 4);
                    r->detail[0] = 0;
                }
            }
        }
        l = nl ? nl + 1 : NULL;
    }
    if (!r->ok && !r->err_code[0]) {
        snprintf(r->err_code, sizeof r->err_code, "failed");
        snprintf(r->detail, sizeof r->detail, "BLE command failed");
    }
}

static inline void osmo_format_toast(const osmo_cli_res_t *r, osmo_toast_t *t)
{
    memset(t, 0, sizeof *t);
    if (!r || !r->ok) {
        t->tone = 2;
        if (r && !strcmp(r->err_code, "not_paired")) {
            snprintf(t->title, sizeof t->title, "ACTION 6 LINK FIRST");
            snprintf(t->sub, sizeof t->sub, "Open Osmo Action 6 -> Scan & Connect");
        } else if (r && !strcmp(r->err_code, "no_hci0")) {
            snprintf(t->title, sizeof t->title, "G3 BLUETOOTH OFF");
            snprintf(t->sub, sizeof t->sub, "Enable Auto-enable hci0 in Osmo mod");
        } else if (r && !strcmp(r->err_code, "bt_busy")) {
            snprintf(t->title, sizeof t->title, "BT USED BY DJI");
            snprintf(t->sub, sizeof t->sub, "Restart goggles to free bluetoothd");
        } else if (r && !strcmp(r->err_code, "timeout")) {
            snprintf(t->title, sizeof t->title, "ACTION 6 TIMEOUT");
            snprintf(t->sub, sizeof t->sub, "BLE command timed out");
        } else if (r && !strcmp(r->err_code, "not_installed")) {
            snprintf(t->title, sizeof t->title, "OSMO MOD MISSING");
            snprintf(t->sub, sizeof t->sub, "Install Osmo Action BLE mod first");
        } else {
            snprintf(t->title, sizeof t->title, "ACTION 6 BLE ERR");
            snprintf(t->sub, sizeof t->sub, "%s", (r && r->detail[0]) ? r->detail : "Camera out of range or off");
        }
        return;
    }
    if (r->recording == 1) {
        t->tone = 1;
        snprintf(t->title, sizeof t->title, "ACTION 6 REC ON");
    } else if (r->recording == 0) {
        t->tone = 0;
        snprintf(t->title, sizeof t->title, "ACTION 6 STOPPED");
    } else {
        t->tone = 3;
        snprintf(t->title, sizeof t->title, "ACTION 6 READY");
    }
    if (r->battery_pct >= 0 && r->sd_mb >= 0) {
        snprintf(t->sub, sizeof t->sub, "Bat %d%% · %.1f GB free", r->battery_pct, (double)r->sd_mb / 1024.0);
    } else if (r->battery_pct >= 0) {
        snprintf(t->sub, sizeof t->sub, "Battery %d%%", r->battery_pct);
    } else {
        snprintf(t->sub, sizeof t->sub, "%s", r->detail[0] ? r->detail : "BLE command acknowledged");
    }
}

#endif /* HG_OSMO_CLI_PARSE_H */
