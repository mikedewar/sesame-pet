#include "diag.h"
#include "diag_proto.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "sdkconfig.h"

#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#if CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#endif

static const char *TAG = "diag";

#define DIAG_MAX_COMMANDS   16
#define DIAG_LINE_MAX       512
#define DIAG_RESP_MAX       1024
#define DIAG_FIELDS_MAX     512

static diag_command_t s_cmds[DIAG_MAX_COMMANDS];
static size_t s_cmd_count = 0;

static const char *result_name(diag_result_t r) {
    switch (r) {
        case DIAG_RESULT_PASS:  return "PASS";
        case DIAG_RESULT_FAIL:  return "FAIL";
        case DIAG_RESULT_SKIP:  return "SKIP";
        default:                return "ERROR";
    }
}

size_t diag_command_count(void) {
    return s_cmd_count;
}

void diag_register(const diag_command_t *cmd) {
    if (!cmd || s_cmd_count >= DIAG_MAX_COMMANDS) {
        ESP_LOGE(TAG, "diag_register overflow (n=%u)", (unsigned)s_cmd_count);
        return;
    }
    s_cmds[s_cmd_count++] = *cmd;
    ESP_LOGI(TAG, "registered command: %s (timeout=%ums)",
             cmd->name, (unsigned)cmd->timeout_ms);
}

static const diag_command_t *find_cmd(const char *name) {
    for (size_t i = 0; i < s_cmd_count; ++i) {
        if (strcmp(s_cmds[i].name, name) == 0) return &s_cmds[i];
    }
    return NULL;
}

void diag_emit_line(const char *cmd, const char *status, const char *extra) {
    char buf[DIAG_RESP_MAX];
    int n = diag_response_begin(buf, sizeof(buf), cmd, status);
    if (n < 0) return;
    if (extra && *extra) {
        int remaining = (int)sizeof(buf) - n - 2;
        if (remaining > 0) {
            int w = snprintf(buf + n, remaining, "%s", extra);
            if (w > 0 && w < remaining) n += w;
        }
    }
    if ((size_t)n + 2 < sizeof(buf)) {
        buf[n++] = '}';
        buf[n++] = '\n';
        buf[n] = 0;
    }
    /* Write directly to stdout — bypass ESP_LOG so the line is clean. */
    fputs(buf, stdout);
    fflush(stdout);
}

static void emit_response(const char *cmd,
                          diag_result_t result,
                          const char *fields_or_null) {
    diag_emit_line(cmd, result_name(result), fields_or_null);
}

/* Blocking line-read from stdin. Returns bytes read excluding the
 * newline, or -1 on EOF/error. */
static int read_line(char *buf, size_t cap) {
    size_t i = 0;
    while (i + 1 < cap) {
        int c = getchar();
        if (c == EOF) {
            if (i == 0) return -1;
            break;
        }
        if (c == '\r') continue;
        if (c == '\n') break;
        buf[i++] = (char)c;
    }
    buf[i] = 0;
    return (int)i;
}

/* Built-in command: status. */
static diag_result_t cmd_status(const char *args, diag_fields_t *fields) {
    (void)args;
    int n = snprintf(fields->buf, fields->cap,
                     ",\"firmware\":\"%s\",\"build\":\"%s\",\"commands\":%u",
                     diag_firmware_version(), diag_build_id(),
                     (unsigned)s_cmd_count);
    if (n < 0 || (size_t)n >= fields->cap) return DIAG_RESULT_ERROR;
    return DIAG_RESULT_PASS;
}

/* Built-in command: system.self_test — walks the registry and calls
 * each handler whose name starts with "audio.", "camera.", "system." and
 * reports a compact JSON array. For phase-3 scope we just report that
 * no peripheral drivers have claimed self-test duty yet. */
static diag_result_t cmd_self_test(const char *args, diag_fields_t *fields) {
    (void)args;
    /* Count peripheral-ish commands we know about. */
    unsigned peripheral = 0;
    for (size_t i = 0; i < s_cmd_count; ++i) {
        const char *n = s_cmds[i].name;
        if (strncmp(n, "audio.", 6) == 0 ||
            strncmp(n, "camera.", 7) == 0) ++peripheral;
    }
    int n = snprintf(fields->buf, fields->cap,
                     ",\"peripheral_commands\":%u,\"total_commands\":%u",
                     peripheral, (unsigned)s_cmd_count);
    if (n < 0 || (size_t)n >= fields->cap) return DIAG_RESULT_ERROR;
    return DIAG_RESULT_PASS;
}

/* Built-in command: system.reset. Emits PASS, flushes, then calls
 * esp_restart() so the host sees the ack before the board bounces. */
static diag_result_t cmd_reset(const char *args, diag_fields_t *fields) {
    (void)args;
    (void)fields;
    extern void esp_restart(void);
    emit_response("system.reset", DIAG_RESULT_PASS, NULL);
    fflush(stdout);
    vTaskDelay(pdMS_TO_TICKS(100));
    esp_restart();
    return DIAG_RESULT_PASS; /* not reached */
}

/* Built-in command: ping (timing sanity). */
static diag_result_t cmd_ping(const char *args, diag_fields_t *fields) {
    (void)args;
    int n = snprintf(fields->buf, fields->cap,
                     ",\"uptime_ms\":%lld",
                     esp_timer_get_time() / 1000);
    if (n < 0 || (size_t)n >= fields->cap) return DIAG_RESULT_ERROR;
    return DIAG_RESULT_PASS;
}

static void register_builtins(void) {
    static const diag_command_t ping = {
        "ping", cmd_ping, 500, "liveness check"
    };
    static const diag_command_t status = {
        "status", cmd_status, 500, "firmware + build info"
    };
    static const diag_command_t self_test = {
        "system.self_test", cmd_self_test, 2000, "cross-component self-test"
    };
    static const diag_command_t reset = {
        "system.reset", cmd_reset, 2000, "soft-reboot the board"
    };
    diag_register(&ping);
    diag_register(&status);
    diag_register(&self_test);
    diag_register(&reset);
}

static void diag_task(void *arg) {
    (void)arg;
    char line[DIAG_LINE_MAX];
    char fields_buf[DIAG_FIELDS_MAX];
    diag_fields_t fields = {fields_buf, sizeof(fields_buf)};

    /* Banner so the host can confirm the handler is live. */
    diag_emit_line("diag.ready", "PASS", NULL);

    while (1) {
        int n = read_line(line, sizeof(line));
        if (n < 0) {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }
        if (n == 0) continue;
        diag_request_t req;
        if (diag_parse_request(line, &req) != 0) {
            /* Not a command line — ignore (likely ESP_LOG echo etc.). */
            continue;
        }
        const diag_command_t *cmd = find_cmd(req.cmd);
        if (!cmd) {
            emit_response(req.cmd, DIAG_RESULT_ERROR,
                          ",\"reason\":\"unknown_command\"");
            continue;
        }
        fields_buf[0] = 0;
        int64_t t0 = esp_timer_get_time();
        diag_result_t res = cmd->fn(req.args_json, &fields);
        int64_t dt_ms = (esp_timer_get_time() - t0) / 1000;

        /* Timeout check — handlers are expected to be well-behaved;
         * if one blew past its budget we annotate the result but still
         * emit whatever it managed to produce. */
        char annotated[DIAG_FIELDS_MAX + 64];
        int w = snprintf(annotated, sizeof(annotated),
                         "%s,\"duration_ms\":%lld%s",
                         fields_buf, (long long)dt_ms,
                         ((uint32_t)dt_ms > cmd->timeout_ms) ? ",\"timeout_exceeded\":true" : "");
        if (w < 0 || (size_t)w >= sizeof(annotated)) {
            emit_response(req.cmd, res, NULL);
        } else {
            emit_response(req.cmd, res, annotated);
        }
    }
}

void diag_start(void) {
    if (s_cmd_count == 0) {
        register_builtins();
    }
#if CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
    /* On real hardware with USB-serial-JTAG as console, stdin only becomes
     * readable after the driver is installed and bound to the VFS. Without
     * this, getchar() returns EOF forever and the diag loop just spins. */
    static bool s_usj_installed = false;
    if (!s_usj_installed) {
        usb_serial_jtag_driver_config_t cfg = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
        if (usb_serial_jtag_driver_install(&cfg) == ESP_OK) {
            usb_serial_jtag_vfs_use_driver();
            s_usj_installed = true;
        }
    }
#endif
    /* 8 KB: `getchar()` -> newlib VFS -> UART driver eats more stack than
     * expected; 4 KB stack-overflowed on QEMU esp32s3. */
    xTaskCreatePinnedToCore(diag_task, "diag", 8192, NULL, 5, NULL, 0);
}
