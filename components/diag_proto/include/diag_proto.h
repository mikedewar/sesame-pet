/* Diagnostic command protocol — pure parsing/formatting, no I/O.
 *
 * Wire format: one line per frame, terminated by '\n'.
 * Request:  {"command":"status"}                         (optional "args":{})
 * Response: {"test":"status","status":"PASS", ...}       (free fields)
 * Keeping the protocol line-delimited means normal ESP_LOG output can
 * share the same USB serial without framing confusion as long as the
 * host ignores any line that is not valid JSON with a "test" field.
 */
#ifndef SESAME_DIAG_PROTO_H
#define SESAME_DIAG_PROTO_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define DIAG_CMD_MAX_LEN   64
#define DIAG_ARGS_MAX_LEN  256

typedef struct {
    char cmd[DIAG_CMD_MAX_LEN];
    char args_json[DIAG_ARGS_MAX_LEN]; /* raw JSON slice or empty string */
} diag_request_t;

/* Minimal parser: picks out the "command" string value and the (optional)
 * "args" object slice. Returns 0 on success, -1 on error. The firmware
 * uses a full JSON parser in production — this is deliberately dumb and
 * host-testable without pulling cJSON into the host test harness. */
int diag_parse_request(const char *line, diag_request_t *out);

/* Compact escape of a C string into a JSON string (without the quotes).
 * Returns bytes written (not counting the NUL) or -1 on overflow. */
int diag_json_escape(const char *in, char *out, size_t out_size);

/* Build a canonical response head:
 *     {"test":"<cmd>","status":"<status>"
 * Extra fields can be appended by the caller before the closing '}\n'.
 * Returns bytes written (not counting NUL) or -1 on overflow. */
int diag_response_begin(char *out, size_t out_size,
                        const char *cmd, const char *status);

#ifdef __cplusplus
}
#endif

#endif
