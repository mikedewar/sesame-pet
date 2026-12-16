#pragma once

#include <stdint.h>
#include "esp_err.h"

#define MIC_CHANNELS   4
#define MIC_SAMPLE_HZ  16000
#define MIC_BITS       16

esp_err_t mic_init(void);

esp_err_t mic_read(int16_t *buffer, size_t bytes);
