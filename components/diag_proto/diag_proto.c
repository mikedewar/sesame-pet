#include "diag_proto.h"
#include <stdio.h>
#include <string.h>
#include <ctype.h>

/* Return the position after a matching double-quoted JSON string value,
 * writing the unescaped value into `out`. Returns NULL on error. */
static const char *scan_string(const char *p, char *out, size_t out_size) {
    if (*p != '"') return NULL;
    ++p;
    size_t i = 0;
    while (*p && *p != '"') {
        if (i + 1 >= out_size) return NULL;
        if (*p == '\\' && p[1]) {
            char next = p[1];
            char esc = next;
            switch (next) {
                case 'n': esc = '\n'; break;
                case 't': esc = '\t'; break;
                case 'r': esc = '\r'; break;
                case '"': esc = '"';  break;
                case '\\': esc = '\\'; break;
                default: break; /* leave as-is */
            }
            out[i++] = esc;
            p += 2;
        } else {
            out[i++] = *p++;
        }
    }
    if (*p != '"') return NULL;
    out[i] = 0;
    return p + 1;
}

/* Skip whitespace. */
static const char *skip_ws(const char *p) {
    while (*p && isspace((unsigned char)*p)) ++p;
    return p;
}

/* Extract the matching braced slice, inclusive of the braces. Returns a
 * pointer to the first byte after the closing brace or NULL on imbalance. */
static const char *scan_object(const char *p, char *out, size_t out_size) {
    if (*p != '{') return NULL;
    int depth = 0;
    size_t i = 0;
    for (; *p; ++p) {
        if (i + 1 >= out_size) return NULL;
        out[i++] = *p;
        if (*p == '{') ++depth;
        else if (*p == '}') {
            --depth;
            if (depth == 0) {
                out[i] = 0;
                return p + 1;
            }
        }
    }
    return NULL;
}

int diag_parse_request(const char *line, diag_request_t *out) {
    if (!line || !out) return -1;
    out->cmd[0] = 0;
    out->args_json[0] = 0;

    const char *p = skip_ws(line);
    if (*p != '{') return -1;
    ++p;
    int saw_cmd = 0;
    while (1) {
        p = skip_ws(p);
        if (*p == '}') { ++p; break; }
        char key[32];
        p = scan_string(p, key, sizeof(key));
        if (!p) return -1;
        p = skip_ws(p);
        if (*p != ':') return -1;
        ++p;
        p = skip_ws(p);
        if (strcmp(key, "command") == 0) {
            p = scan_string(p, out->cmd, sizeof(out->cmd));
            if (!p) return -1;
            saw_cmd = 1;
        } else if (strcmp(key, "args") == 0) {
            p = scan_object(p, out->args_json, sizeof(out->args_json));
            if (!p) return -1;
        } else {
            /* Skip unknown value: string or object. */
            if (*p == '"') {
                char junk[128];
                p = scan_string(p, junk, sizeof(junk));
                if (!p) return -1;
            } else if (*p == '{') {
                char junk[DIAG_ARGS_MAX_LEN];
                p = scan_object(p, junk, sizeof(junk));
                if (!p) return -1;
            } else {
                return -1;
            }
        }
        p = skip_ws(p);
        if (*p == ',') { ++p; continue; }
        if (*p == '}') { ++p; break; }
        return -1;
    }
    return saw_cmd ? 0 : -1;
}

int diag_json_escape(const char *in, char *out, size_t out_size) {
    if (!in || !out || out_size == 0) return -1;
    size_t i = 0;
    for (const char *p = in; *p; ++p) {
        const char *rep = NULL;
        switch (*p) {
            case '"':  rep = "\\\""; break;
            case '\\': rep = "\\\\"; break;
            case '\n': rep = "\\n";  break;
            case '\r': rep = "\\r";  break;
            case '\t': rep = "\\t";  break;
            default: break;
        }
        if (rep) {
            size_t n = strlen(rep);
            if (i + n + 1 >= out_size) return -1;
            memcpy(out + i, rep, n);
            i += n;
        } else {
            if ((unsigned char)*p < 0x20) {
                /* Non-printable control char: skip. */
                continue;
            }
            if (i + 1 + 1 >= out_size) return -1;
            out[i++] = *p;
        }
    }
    out[i] = 0;
    return (int)i;
}

int diag_response_begin(char *out, size_t out_size,
                        const char *cmd, const char *status) {
    if (!out || out_size < 32 || !cmd || !status) return -1;
    char esc_cmd[DIAG_CMD_MAX_LEN * 2];
    char esc_status[32];
    if (diag_json_escape(cmd, esc_cmd, sizeof(esc_cmd)) < 0) return -1;
    if (diag_json_escape(status, esc_status, sizeof(esc_status)) < 0) return -1;
    int n = snprintf(out, out_size,
                     "{\"test\":\"%s\",\"status\":\"%s\"",
                     esc_cmd, esc_status);
    if (n < 0 || (size_t)n >= out_size) return -1;
    return n;
}
