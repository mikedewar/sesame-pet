/* Tiny host-side test binary for sesame-pet.
 *
 * Linked against the pure-C components (audio_utils, diag_proto) that the
 * firmware also uses. Writes one JSON object per test to stdout so the
 * Python pytest wrapper can diff expected vs actual without parsing free
 * text. Exits with the number of failed tests (capped at 255).
 */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "audio_utils.h"
#include "diag_proto.h"

static int g_failed = 0;

#define CHECK(name, cond, extra_fmt, ...)                                 \
    do {                                                                  \
        int _ok = (cond);                                                 \
        if (!_ok) ++g_failed;                                             \
        printf("{\"test\":\"%s\",\"status\":\"%s\"," extra_fmt "}\n",     \
               name, _ok ? "PASS" : "FAIL", ##__VA_ARGS__);               \
    } while (0)

static int approx_eq(double a, double b, double eps) {
    double d = a - b;
    if (d < 0) d = -d;
    return d <= eps;
}

static void test_wav_header(void) {
    uint8_t hdr[WAV_HEADER_BYTES];
    int rc = wav_mono16_header(hdr, 32000, 16000);
    CHECK("wav_header.rc_zero", rc == 0, "\"rc\":%d", rc);
    CHECK("wav_header.riff_marker", memcmp(hdr, "RIFF", 4) == 0, "\"got\":\"%.4s\"", hdr);
    CHECK("wav_header.wave_marker", memcmp(hdr + 8, "WAVE", 4) == 0, "\"got\":\"%.4s\"", hdr + 8);
    CHECK("wav_header.data_marker", memcmp(hdr + 36, "data", 4) == 0, "\"got\":\"%.4s\"", hdr + 36);
    uint32_t pcm = (uint32_t)hdr[40] | ((uint32_t)hdr[41] << 8) |
                   ((uint32_t)hdr[42] << 16) | ((uint32_t)hdr[43] << 24);
    CHECK("wav_header.data_size_32000", pcm == 32000, "\"got\":%u", pcm);
    uint32_t sr = (uint32_t)hdr[24] | ((uint32_t)hdr[25] << 8) |
                  ((uint32_t)hdr[26] << 16) | ((uint32_t)hdr[27] << 24);
    CHECK("wav_header.sample_rate_16000", sr == 16000, "\"got\":%u", sr);
    uint16_t channels = (uint16_t)hdr[22] | ((uint16_t)hdr[23] << 8);
    CHECK("wav_header.mono", channels == 1, "\"got\":%u", channels);
    uint16_t bits = (uint16_t)hdr[34] | ((uint16_t)hdr[35] << 8);
    CHECK("wav_header.16_bit", bits == 16, "\"got\":%u", bits);
}

static void test_audio_peak_rms(void) {
    int16_t silence[128] = {0};
    CHECK("peak.silence_is_zero", audio_peak_i16(silence, 128) == 0, "\"n\":128");
    CHECK("rms.silence_is_zero",  audio_rms_i16(silence, 128) == 0.0, "\"n\":128");

    int16_t spike[4] = {0, -12345, 0, 12345};
    CHECK("peak.spike_abs", audio_peak_i16(spike, 4) == 12345, "\"spike\":12345");

    /* RMS of a symmetric square wave at amplitude A is A. */
    int16_t sq[4] = {1000, -1000, 1000, -1000};
    double rms = audio_rms_i16(sq, 4);
    CHECK("rms.square_wave", approx_eq(rms, 1000.0, 0.1), "\"rms\":%.3f", rms);
}

static void test_dbfs(void) {
    double db = audio_amp_to_dbfs_i16(32767.0, -120.0);
    CHECK("dbfs.full_scale_near_zero", approx_eq(db, 0.0, 0.01), "\"db\":%.3f", db);
    db = audio_amp_to_dbfs_i16(0.0, -120.0);
    CHECK("dbfs.zero_clamped_to_floor", db == -120.0, "\"db\":%.3f", db);
    db = audio_amp_to_dbfs_i16(3276.7, -120.0);
    CHECK("dbfs.minus_20db", approx_eq(db, -20.0, 0.01), "\"db\":%.3f", db);
}

static void test_clipping(void) {
    int16_t clean[3] = {100, -200, 32000};
    CHECK("clip.no_false_positive", audio_has_clipping_i16(clean, 3) == 0, "\"n\":3");
    int16_t hi[3] = {100, 32767, 0};
    CHECK("clip.detects_positive_full_scale", audio_has_clipping_i16(hi, 3) == 1, "\"n\":3");
    int16_t lo[3] = {100, -32768, 0};
    CHECK("clip.detects_negative_full_scale", audio_has_clipping_i16(lo, 3) == 1, "\"n\":3");
}

static void test_diag_parse(void) {
    diag_request_t req;
    int rc = diag_parse_request("{\"command\":\"status\"}", &req);
    CHECK("diag.parse_status", rc == 0 && strcmp(req.cmd, "status") == 0,
          "\"rc\":%d,\"cmd\":\"%s\"", rc, req.cmd);

    rc = diag_parse_request("  { \"command\" : \"audio.mic_test\" } ", &req);
    CHECK("diag.parse_whitespace",
          rc == 0 && strcmp(req.cmd, "audio.mic_test") == 0,
          "\"rc\":%d,\"cmd\":\"%s\"", rc, req.cmd);

    rc = diag_parse_request("{\"command\":\"audio.mic_test\",\"args\":{\"secs\":2}}", &req);
    char esc_args[DIAG_ARGS_MAX_LEN * 2];
    (void)diag_json_escape(req.args_json, esc_args, sizeof(esc_args));
    CHECK("diag.parse_with_args",
          rc == 0 && strcmp(req.cmd, "audio.mic_test") == 0 &&
              strcmp(req.args_json, "{\"secs\":2}") == 0,
          "\"rc\":%d,\"cmd\":\"%s\",\"args\":\"%s\"", rc, req.cmd, esc_args);

    rc = diag_parse_request("not json", &req);
    CHECK("diag.parse_rejects_garbage", rc == -1, "\"rc\":%d", rc);

    rc = diag_parse_request("{\"nocommand\":1}", &req);
    CHECK("diag.parse_requires_command", rc == -1, "\"rc\":%d", rc);
}

static void test_diag_response(void) {
    char buf[128];
    int n = diag_response_begin(buf, sizeof(buf), "audio.mic_test", "PASS");
    char buf_esc[256];
    (void)diag_json_escape(buf, buf_esc, sizeof(buf_esc));
    CHECK("diag.response_prefix_ok", n > 0, "\"n\":%d", n);
    CHECK("diag.response_contains_cmd",
          strstr(buf, "\"test\":\"audio.mic_test\"") != NULL, "\"buf\":\"%s\"", buf_esc);
    CHECK("diag.response_contains_status",
          strstr(buf, "\"status\":\"PASS\"") != NULL, "\"buf\":\"%s\"", buf_esc);

    /* Escape must handle control chars + quotes. Re-escape the result when
     * embedding it in this test's own JSON log. */
    char esc[64];
    int er = diag_json_escape("a\"b\\c\nd", esc, sizeof(esc));
    char esc_log[128];
    (void)diag_json_escape(esc, esc_log, sizeof(esc_log));
    CHECK("diag.escape_quote_backslash_newline",
          er > 0 && strcmp(esc, "a\\\"b\\\\c\\nd") == 0,
          "\"rc\":%d,\"esc\":\"%s\"", er, esc_log);
}

int main(void) {
    test_wav_header();
    test_audio_peak_rms();
    test_dbfs();
    test_clipping();
    test_diag_parse();
    test_diag_response();
    return g_failed > 255 ? 255 : g_failed;
}
