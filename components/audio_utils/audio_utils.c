#include "audio_utils.h"
#include <math.h>
#include <string.h>

static void write_le_u32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v);
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
    p[3] = (uint8_t)(v >> 24);
}

static void write_le_u16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v);
    p[1] = (uint8_t)(v >> 8);
}

int wav_mono16_header(uint8_t *hdr, uint32_t pcm_bytes, uint32_t sample_rate) {
    if (!hdr || sample_rate == 0) {
        return -1;
    }
    const uint16_t channels = 1;
    const uint16_t bits = 16;
    const uint32_t byte_rate = sample_rate * channels * (bits / 8);
    const uint16_t block_align = (uint16_t)(channels * (bits / 8));

    memcpy(hdr + 0, "RIFF", 4);
    write_le_u32(hdr + 4, 36u + pcm_bytes);
    memcpy(hdr + 8, "WAVE", 4);
    memcpy(hdr + 12, "fmt ", 4);
    write_le_u32(hdr + 16, 16u);           /* PCM fmt chunk size */
    write_le_u16(hdr + 20, 1u);            /* audio format = PCM */
    write_le_u16(hdr + 22, channels);
    write_le_u32(hdr + 24, sample_rate);
    write_le_u32(hdr + 28, byte_rate);
    write_le_u16(hdr + 32, block_align);
    write_le_u16(hdr + 34, bits);
    memcpy(hdr + 36, "data", 4);
    write_le_u32(hdr + 40, pcm_bytes);
    return 0;
}

int32_t audio_peak_i16(const int16_t *s, size_t n) {
    int32_t peak = 0;
    for (size_t i = 0; i < n; ++i) {
        int32_t v = s[i];
        if (v < 0) v = -v;
        if (v > peak) peak = v;
    }
    return peak;
}

double audio_rms_i16(const int16_t *s, size_t n) {
    if (n == 0) return 0.0;
    double acc = 0.0;
    for (size_t i = 0; i < n; ++i) {
        double v = (double)s[i];
        acc += v * v;
    }
    return sqrt(acc / (double)n);
}

double audio_amp_to_dbfs_i16(double amplitude, double floor_dbfs) {
    const double full_scale = 32767.0;
    if (amplitude <= 0.0) return floor_dbfs;
    return 20.0 * log10(amplitude / full_scale);
}

int audio_has_clipping_i16(const int16_t *s, size_t n) {
    for (size_t i = 0; i < n; ++i) {
        if (s[i] == 32767 || s[i] == -32768) return 1;
    }
    return 0;
}
