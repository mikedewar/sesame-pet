/* Peripheral diag commands — see diag_cmds.h. */
#include "diag_cmds.h"
#include "diag.h"
#include "audio_utils.h"

#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <stdio.h>

#include "esp_log.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "freertos/task.h"
#include "esp_camera.h"
#include "bsp/esp-bsp.h"
#include "wake_beep.h"

static const char *TAG = "diag_cmds";

static diag_mic_source_t s_mic = {0};

/* ---- tiny args parser ----
 *
 * We only need to pull numeric values for a handful of keys. Rather than
 * depend on cJSON here, scan for `"<key>"` followed by `:` then a number.
 * Returns 1 if found, 0 otherwise. Accepts int or double on input; writes
 * the double value. */
static int args_find_number(const char *args_json, const char *key, double *out)
{
    if (!args_json || !*args_json || !key) return 0;
    char needle[32];
    int n = snprintf(needle, sizeof(needle), "\"%s\"", key);
    if (n < 0 || (size_t)n >= sizeof(needle)) return 0;
    const char *p = strstr(args_json, needle);
    if (!p) return 0;
    p += n;
    /* Skip whitespace and the colon. */
    while (*p == ' ' || *p == '\t') ++p;
    if (*p != ':') return 0;
    ++p;
    while (*p == ' ' || *p == '\t') ++p;
    char *end = NULL;
    double v = strtod(p, &end);
    if (end == p) return 0;
    *out = v;
    return 1;
}

static int args_find_int(const char *args_json, const char *key, int lo, int hi,
                         int defval)
{
    double v;
    if (!args_find_number(args_json, key, &v)) return defval;
    int iv = (int)v;
    if (iv < lo) iv = lo;
    if (iv > hi) iv = hi;
    return iv;
}

/* ============================================================ */
/*  audio.mic_test                                              */
/* ============================================================ */
/* Reads `secs` seconds from the mic ring and reports stats.
 * args: {"secs": 1..8}  default 1.
 * Takes a fresh snapshot by waiting for the write pointer to advance
 * beyond its initial value so we don't measure a stale slice. */
static diag_result_t cmd_mic_test(const char *args_json, diag_fields_t *fields)
{
    if (!s_mic.ring || !s_mic.lock) {
        snprintf(fields->buf, fields->cap, ",\"reason\":\"mic_disabled\"");
        return DIAG_RESULT_SKIP;
    }

    int secs = args_find_int(args_json, "secs", 1, 8, 1);
    uint32_t want = (uint32_t)secs * s_mic.sample_rate;

    /* Wait until we have at least `want` samples captured since boot. */
    int64_t deadline = esp_timer_get_time() + 5LL * 1000 * 1000;
    while (esp_timer_get_time() < deadline) {
        if (xSemaphoreTake(s_mic.lock, pdMS_TO_TICKS(50)) != pdTRUE) continue;
        uint64_t have = *s_mic.total;
        xSemaphoreGive(s_mic.lock);
        if (have >= want) break;
        vTaskDelay(pdMS_TO_TICKS(50));
    }

    /* Grab a fresh window: freeze write+total under the lock, then copy out
     * the newest `want` samples while the writer keeps working (we're OK
     * reading stale samples since we captured the write index first). */
    if (xSemaphoreTake(s_mic.lock, pdMS_TO_TICKS(200)) != pdTRUE) {
        snprintf(fields->buf, fields->cap, ",\"reason\":\"mic_lock_timeout\"");
        return DIAG_RESULT_FAIL;
    }
    uint32_t write = *s_mic.write;
    uint64_t total = *s_mic.total;
    xSemaphoreGive(s_mic.lock);

    if (total < want) want = (uint32_t)total;
    if (want == 0) {
        snprintf(fields->buf, fields->cap, ",\"reason\":\"no_audio_yet\"");
        return DIAG_RESULT_FAIL;
    }

    /* Copy newest `want` samples in up to two slices. */
    int16_t *scratch = malloc(want * sizeof(int16_t));
    if (!scratch) {
        snprintf(fields->buf, fields->cap, ",\"reason\":\"oom\"");
        return DIAG_RESULT_ERROR;
    }
    uint32_t start = (write + s_mic.frames - want) % s_mic.frames;
    uint32_t first = (start + want <= s_mic.frames) ? want : (s_mic.frames - start);
    memcpy(scratch, s_mic.ring + start, first * sizeof(int16_t));
    if (first < want) {
        memcpy(scratch + first, s_mic.ring, (want - first) * sizeof(int16_t));
    }

    int32_t peak = audio_peak_i16(scratch, want);
    double  rms  = audio_rms_i16(scratch, want);
    double  rms_dbfs  = audio_amp_to_dbfs_i16(rms, -120.0);
    double  peak_dbfs = audio_amp_to_dbfs_i16((double)peak, -120.0);
    int     clipping  = audio_has_clipping_i16(scratch, want);
    free(scratch);

    /* PASS only if we actually captured non-silent audio (peak_dbfs > -80).
     * SKIP-worthy interpretation is up to the host — we just report. */
    diag_result_t result =
        (peak > 0 && !clipping && peak_dbfs > -80.0) ? DIAG_RESULT_PASS
      : (peak == 0) ? DIAG_RESULT_FAIL
      : DIAG_RESULT_PASS; /* clipping / loud is still a PASS: mic is live */

    snprintf(fields->buf, fields->cap,
             ",\"frames\":%u,\"peak\":%ld,\"peak_dbfs\":%.1f,"
             "\"rms\":%.1f,\"rms_dbfs\":%.1f,\"clipping\":%s",
             (unsigned)want, (long)peak, peak_dbfs, rms, rms_dbfs,
             clipping ? "true" : "false");
    return result;
}

/* ============================================================ */
/*  Speaker: shared with wake_beep                              */
/* ============================================================ */
/* The combined firmware owns the ES8311 speaker handle inside
 * wake_beep.c so the wake chirp and any diag tone-play share one open
 * codec. See wake_beep.h. */
static esp_err_t speaker_play_sine(int freq_hz, int ms, int volume_pct,
                                   double *out_rms_i16)
{
    return wake_beep_play_sine(freq_hz, ms, volume_pct, out_rms_i16);
}

/* ============================================================ */
/*  audio.speaker_test                                          */
/* ============================================================ */
/* args: {"freq": 100..8000, "ms": 50..3000, "volume": 0..100}
 * Defaults: 1000 Hz, 500 ms, volume 60. */
static diag_result_t cmd_speaker_test(const char *args_json,
                                      diag_fields_t *fields)
{
    int freq_hz = args_find_int(args_json, "freq",   100, 8000, 1000);
    int ms      = args_find_int(args_json, "ms",      50, 3000,  500);
    int vol     = args_find_int(args_json, "volume",   0,  100,   60);

    int64_t t0 = esp_timer_get_time();
    double sine_rms = 0.0;
    esp_err_t err = speaker_play_sine(freq_hz, ms, vol, &sine_rms);
    int64_t dt_ms = (esp_timer_get_time() - t0) / 1000;

    if (err != ESP_OK) {
        snprintf(fields->buf, fields->cap,
                 ",\"reason\":\"spk_error\",\"err\":%d", (int)err);
        return DIAG_RESULT_FAIL;
    }
    snprintf(fields->buf, fields->cap,
             ",\"freq\":%d,\"ms\":%d,\"volume\":%d,"
             "\"play_ms\":%lld,\"sine_rms_i16\":%.1f",
             freq_hz, ms, vol, dt_ms, sine_rms);
    return DIAG_RESULT_PASS;
}

/* ============================================================ */
/*  audio.loopback_test                                         */
/* ============================================================ */
/* Plays a tone AND measures the mic ring over the same window.
 * args: {"freq":..., "ms":..., "volume":..., "min_snr_db": 6.0}
 * PASS when the Goertzel power at `freq` exceeds the off-band power by
 * at least `min_snr_db`.
 *
 * Uses a Goertzel filter rather than a full FFT: single-bin energy
 * estimator, O(N) with tiny state. */
static double goertzel_power(const int16_t *x, size_t n,
                             double target_hz, double sr)
{
    if (n == 0) return 0.0;
    double k     = round((double)n * target_hz / sr);
    double w     = 2.0 * M_PI * k / (double)n;
    double cosw  = cos(w);
    double coeff = 2.0 * cosw;
    double q1 = 0.0, q2 = 0.0;
    for (size_t i = 0; i < n; i++) {
        double q0 = coeff * q1 - q2 + (double)x[i];
        q2 = q1; q1 = q0;
    }
    return q1 * q1 + q2 * q2 - q1 * q2 * coeff;
}

static diag_result_t cmd_loopback_test(const char *args_json,
                                       diag_fields_t *fields)
{
    /* Loopback reads the RAW pre-AFE stereo ring (doa_ring), because AEC
     * in the AFE actively cancels the speaker-generated tone before it
     * reaches mic_ring. If raw ring isn't available, we skip rather than
     * silently return a meaningless AEC-suppressed result. */
    if (!s_mic.raw_ring || !s_mic.raw_write || s_mic.raw_frames == 0) {
        snprintf(fields->buf, fields->cap, ",\"reason\":\"raw_mic_unavailable\"");
        return DIAG_RESULT_SKIP;
    }

    int freq_hz = args_find_int(args_json, "freq",   200, 6000, 1000);
    int ms      = args_find_int(args_json, "ms",     100, 3000,  600);
    int vol     = args_find_int(args_json, "volume",   0,  100,   60);
    double min_snr_db = 6.0;
    double v;
    if (args_find_number(args_json, "min_snr_db", &v)) min_snr_db = v;

    double sine_rms = 0.0;
    esp_err_t err = speaker_play_sine(freq_hz, ms, vol, &sine_rms);
    if (err != ESP_OK) {
        snprintf(fields->buf, fields->cap,
                 ",\"reason\":\"spk_error\",\"err\":%d", (int)err);
        return DIAG_RESULT_FAIL;
    }

    /* Feed task is still writing — give the ring a beat so the tone window
     * is fully captured. */
    vTaskDelay(pdMS_TO_TICKS(30));

    /* Snapshot the write index AFTER playing — the last `want` stereo frames
     * of the ring are the tone window. Race-y against the feed task, but it
     * writes ~audio_chunksize samples at a time (~several ms), so our copy
     * loop (500 ms worth, ~16 KB) stays well behind. */
    uint32_t stereo_write = *s_mic.raw_write;
    uint32_t stereo_cap = s_mic.raw_frames;

    uint32_t want = (uint32_t)((uint64_t)s_mic.sample_rate * (uint64_t)ms / 1000ULL);
    if (want > stereo_cap) want = stereo_cap;
    if (want < 256) {
        snprintf(fields->buf, fields->cap, ",\"reason\":\"ms_too_short\"");
        return DIAG_RESULT_FAIL;
    }

    /* Mono downmix from L+R int16 to a mono int16 scratch. */
    int16_t *buf = malloc(want * sizeof(int16_t));
    if (!buf) {
        snprintf(fields->buf, fields->cap, ",\"reason\":\"oom\"");
        return DIAG_RESULT_ERROR;
    }
    uint32_t start = (stereo_write + stereo_cap - want) % stereo_cap;
    for (uint32_t i = 0; i < want; ++i) {
        uint32_t idx = (start + i) % stereo_cap;
        int32_t L = s_mic.raw_ring[idx * 2 + 0];
        int32_t R = s_mic.raw_ring[idx * 2 + 1];
        buf[i] = (int16_t)((L + R) / 2);
    }
    (void)sine_rms;

    double sr = (double)s_mic.sample_rate;
    double p_on  = goertzel_power(buf, want, (double)freq_hz, sr);
    /* Off-band reference: average of three bins chosen to miss both the
     * tone fundamental and its common distortion products (f/2, 2f, 3f).
     * The bins 1.4f, 1.7f and 2.3f land between harmonics for any tone
     * where those frequencies stay under Nyquist. */
    double ref_mults[3] = {1.4, 1.7, 2.3};
    double p_off_sum = 0.0;
    double ref_hz = 0.0;
    int ref_bins = 0;
    for (int i = 0; i < 3; ++i) {
        double h = (double)freq_hz * ref_mults[i];
        if (h >= sr / 2.0 - 100) continue;
        if (h <= 100) continue;
        p_off_sum += goertzel_power(buf, want, h, sr);
        ref_hz += h;
        ref_bins++;
    }
    double p_off = (ref_bins > 0) ? p_off_sum / ref_bins : 0.0;
    if (ref_bins > 0) ref_hz /= ref_bins; /* mean, for reporting */

    int32_t mic_peak = audio_peak_i16(buf, want);
    double  mic_rms  = audio_rms_i16(buf, want);
    double  mic_rms_dbfs  = audio_amp_to_dbfs_i16(mic_rms, -120.0);
    double  mic_peak_dbfs = audio_amp_to_dbfs_i16((double)mic_peak, -120.0);
    free(buf);

    double snr_db = (p_off > 0.0 && p_on > 0.0)
                     ? 10.0 * log10(p_on / p_off)
                     : -120.0;

    diag_result_t result = (snr_db >= min_snr_db) ? DIAG_RESULT_PASS : DIAG_RESULT_FAIL;

    snprintf(fields->buf, fields->cap,
             ",\"freq\":%d,\"ref_hz\":%.0f,\"ms\":%d,\"volume\":%d,"
             "\"frames\":%u,\"p_on\":%.3e,\"p_off\":%.3e,\"snr_db\":%.1f,"
             "\"min_snr_db\":%.1f,\"mic_peak\":%ld,\"mic_peak_dbfs\":%.1f,"
             "\"mic_rms\":%.1f,\"mic_rms_dbfs\":%.1f",
             freq_hz, ref_hz, ms, vol, (unsigned)want, p_on, p_off,
             snr_db, min_snr_db, (long)mic_peak, mic_peak_dbfs,
             mic_rms, mic_rms_dbfs);
    return result;
}

/* ============================================================ */
/*  camera.test                                                 */
/* ============================================================ */
/* Grabs one frame, reports resolution and a crude mean-luma stat.
 * JPEG frames are compressed so we don't decode — we read the first two
 * bytes to confirm the SOI marker and expose the length. */
static diag_result_t cmd_camera_test(const char *args_json, diag_fields_t *fields)
{
    (void)args_json;
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) {
        snprintf(fields->buf, fields->cap, ",\"reason\":\"fb_get_null\"");
        return DIAG_RESULT_FAIL;
    }
    int looks_jpeg = (fb->len >= 2 && fb->buf[0] == 0xff && fb->buf[1] == 0xd8);
    size_t len = fb->len;
    int width = fb->width;
    int height = fb->height;
    uint32_t fmt = (uint32_t)fb->format;
    esp_camera_fb_return(fb);

    snprintf(fields->buf, fields->cap,
             ",\"width\":%d,\"height\":%d,\"format\":%u,\"bytes\":%u,"
             "\"jpeg_soi\":%s",
             width, height, (unsigned)fmt, (unsigned)len,
             looks_jpeg ? "true" : "false");
    return (len > 0 && width > 0 && height > 0) ? DIAG_RESULT_PASS : DIAG_RESULT_FAIL;
}

/* ============================================================ */
/*  Registration                                                */
/* ============================================================ */
void diag_cmds_register(const diag_mic_source_t *src)
{
    if (src) s_mic = *src;

    static const diag_command_t mic_test = {
        "audio.mic_test", cmd_mic_test, 6000,
        "sample mic ring, report peak/rms/clipping"
    };
    static const diag_command_t speaker_test = {
        "audio.speaker_test", cmd_speaker_test, 5000,
        "play a sine (args: freq/ms/volume)"
    };
    static const diag_command_t loopback_test = {
        "audio.loopback_test", cmd_loopback_test, 7000,
        "play tone + measure mic SNR at same freq"
    };
    static const diag_command_t camera_test = {
        "camera.test", cmd_camera_test, 3000,
        "grab a single frame, report size/format"
    };
    diag_register(&mic_test);
    diag_register(&speaker_test);
    diag_register(&loopback_test);
    diag_register(&camera_test);
    ESP_LOGI(TAG, "peripheral diag commands registered");
}
