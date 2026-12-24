/* Peripheral diag commands for the combined (non-diag-only) firmware.
 *
 * Builds only when CONFIG_SESAME_DIAG_ENABLE is set and the production
 * `main.c` is being compiled (i.e. CONFIG_SESAME_DIAG_ONLY is NOT set).
 *
 * The `.test` handlers reach into main.c for the live mic ring buffer
 * and the camera driver, so this file is intentionally not host-linkable.
 */
#pragma once

#include <stdint.h>
#include <stddef.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Accessor the mic-owning code (main.c) fills in BEFORE registering the
 * audio diag commands. Lets diag_cmds.c read the ring without copy-pasting
 * the ring layout. */
typedef struct {
    SemaphoreHandle_t lock;   /* mic_lock */
    int16_t          *ring;   /* mic_ring (mono 16-bit, sample_rate) */
    const uint32_t   *write;  /* pointer to mic_ring_write */
    const uint64_t   *total;  /* pointer to mic_ring_total */
    uint32_t          frames; /* ring size in frames */
    uint32_t          sample_rate;

    /* Optional raw (pre-AFE) stereo ring, used by loopback_test so the
     * AEC doesn't cancel the self-generated tone before we see it. */
    int16_t          *raw_ring;          /* interleaved L,R int16 */
    const uint32_t   *raw_write;         /* stereo-frame write index */
    uint32_t          raw_frames;        /* raw ring capacity in frames */
} diag_mic_source_t;

/* Install the mic source and register all peripheral diag commands
 * (audio.mic_test, audio.speaker_test, audio.loopback_test, camera.test).
 * Safe to call before or after diag_start(). */
void diag_cmds_register(const diag_mic_source_t *src);

#ifdef __cplusplus
}
#endif
