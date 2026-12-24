/*
 * sesame-pet DIAG-ONLY build.
 *
 * Minimal firmware target that brings up nothing except the diag JSON
 * command loop. Everything in the production image that the Pi's QEMU
 * can't honestly emulate — camera (OV5640 over DVP), ES8311 codec,
 * Wi-Fi radio, esp-sr WakeNet, etc. — is deliberately absent so this
 * build can run under `qemu-system-xtensa -machine esp32s3` without
 * faulting in unmodelled peripherals.
 *
 * Purpose: prove the diagnostic command plumbing (parse → dispatch →
 * respond) end-to-end on an emulated ESP32-S3, with no board attached.
 * That's the phase-4 "QEMU layer" promise — a feedback loop a human or
 * agent can run with zero hardware.
 *
 * Selected by `CONFIG_SESAME_DIAG_ONLY=y` in the firmware Kconfig.
 */
#include "esp_log.h"
#include "esp_err.h"
#include "nvs_flash.h"

#include "diag.h"

static const char *TAG = "sesame-diag-only";

void app_main(void)
{
    ESP_LOGI(TAG, "diag-only build (phase-4 QEMU target)");
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    diag_start();
    ESP_LOGI(TAG, "diag ready");
}
