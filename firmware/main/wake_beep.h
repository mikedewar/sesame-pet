/* Wake-word acknowledgement motif — "curious_v2" from robot_sounds_v2.
 *
 * Owns a dedicated speaker codec handle on the duplex I2S channel. The
 * detect task posts an event whenever WakeNet fires and a small background
 * worker plays the three-note C5 → F5 → A5 chirp without blocking AFE.
 *
 * Single-owner: diag_cmds.c defers to wake_beep_play_sine() when it also
 * needs to drive the speaker, so we never open the codec twice.
 */
#pragma once

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Open the ES8311 speaker handle and start the beep worker. Idempotent;
 * safe to call from app_main regardless of whether diag is enabled. */
esp_err_t wake_beep_start(void);

/* Post a wake event to the beep worker. Non-blocking; drops the event
 * silently if the worker isn't running or the queue is full. Safe from
 * any task, including the AFE fetch loop. */
void wake_beep_trigger(int wake_seq);

/* Play a single tone on the shared speaker handle, blocking until done.
 * Used by diag_cmds.c so the diag path doesn't double-open the codec.
 * Returns ESP_ERR_INVALID_STATE if the speaker isn't open yet. */
esp_err_t wake_beep_play_sine(int freq_hz, int ms, int volume_pct,
                              double *out_rms_i16);

#ifdef __cplusplus
}
#endif
