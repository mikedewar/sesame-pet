/* Diagnostic command interface — line-delimited JSON over stdio.
 *
 * Model:
 *   host → device: one JSON object per line, must include "command".
 *   device → host: one JSON object per line, includes "test" + "status".
 *
 * All regular ESP_LOG traffic continues on the same UART. Hosts must
 * ignore any line that does not parse as JSON with a "test" field.
 *
 * Handlers are registered at app init. Each has a timeout; the diag
 * task enforces it by returning TIMEOUT if the handler doesn't complete.
 *
 * This is a thin coordinator — the heavy work lives in
 * `components/diag_proto/` (host-testable parse/escape) and in the
 * individual command handlers.
 */
#ifndef SESAME_DIAG_H
#define SESAME_DIAG_H

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    DIAG_RESULT_PASS = 0,
    DIAG_RESULT_FAIL = 1,
    DIAG_RESULT_SKIP = 2,
    DIAG_RESULT_ERROR = 3,
} diag_result_t;

/* Buffer the handler writes its extra JSON fields into. It should
 * produce a snippet like  ,"peak":1234,"clipping":false
 * (leading comma, no outer braces). May be left empty. */
typedef struct {
    char *buf;
    size_t cap;
} diag_fields_t;

/* Handler signature: args_json is the raw "args":{...} slice from the
 * request, or "" when absent. Return one of diag_result_t. */
typedef diag_result_t (*diag_handler_fn)(const char *args_json,
                                         diag_fields_t *fields);

typedef struct {
    const char *name;             /* e.g. "audio.mic_test" */
    diag_handler_fn fn;
    uint32_t timeout_ms;
    const char *description;
} diag_command_t;

/* Register one command. Call during init, before diag_start(). */
void diag_register(const diag_command_t *cmd);

/* Start the diag task. Spawns a FreeRTOS task that reads stdin by lines
 * and dispatches. */
void diag_start(void);

/* Convenience: write a status-only line directly. Used by startup
 * self-test / banner. */
void diag_emit_line(const char *cmd, const char *status, const char *extra_fields_or_null);

/* How many commands are registered (for the "status" response). */
size_t diag_command_count(void);

/* Firmware build id — exposed so callers can print it. The symbol is
 * defined in diag_build.c and uses the usual __DATE__/__TIME__ + git sha
 * baked in via CMake. */
const char *diag_build_id(void);
const char *diag_firmware_version(void);

#ifdef __cplusplus
}
#endif

#endif
