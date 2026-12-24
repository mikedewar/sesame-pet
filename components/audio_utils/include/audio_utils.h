/* Pure-C audio utilities. No ESP-IDF, no FreeRTOS — safe to compile on the
 * host for unit testing. The firmware links the same .c file into the ESP
 * build via components/audio_utils/CMakeLists.txt.
 */
#ifndef SESAME_AUDIO_UTILS_H
#define SESAME_AUDIO_UTILS_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Canonical 44-byte RIFF/WAVE/fmt/data header for mono 16-bit PCM. */
#define WAV_HEADER_BYTES 44

/* Fill a 44-byte WAV header for mono 16-bit PCM at `sample_rate`.
 * `pcm_bytes` is the payload size that follows the header.
 * `hdr` must point to at least WAV_HEADER_BYTES writable bytes.
 * Returns 0 on success, -1 on argument error. */
int wav_mono16_header(uint8_t *hdr, uint32_t pcm_bytes, uint32_t sample_rate);

/* Peak absolute value over `n` int16 samples. */
int32_t audio_peak_i16(const int16_t *samples, size_t n);

/* RMS (floating) over `n` int16 samples.
 * Returns 0.0 for n==0; otherwise sqrt(sum(x^2)/n). */
double audio_rms_i16(const int16_t *samples, size_t n);

/* Linear-amplitude to dBFS for a signed 16-bit scale. Values <= 0 return
 * `floor_dbfs` (typically -120.0). */
double audio_amp_to_dbfs_i16(double amplitude, double floor_dbfs);

/* Report whether any absolute sample reaches ±INT16_MAX. */
int audio_has_clipping_i16(const int16_t *samples, size_t n);

#ifdef __cplusplus
}
#endif

#endif
