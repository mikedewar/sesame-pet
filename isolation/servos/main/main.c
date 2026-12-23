/* Sesame-pet servo isolation test.
 *
 * Goals (from Mike, 2026-12-23):
 *   - zero every servo to centre first
 *   - wait a safety beat so the user can kill power if a leg lurches
 *   - then move each servo one by one: beep → gentle sweep around centre → return
 *   - beep tone rises from low (channel 0, L1) to high (channel 7, R4)
 *   - when testing a SHOULDER, first lift that leg's foot off the surface by
 *     bending its own knee, so the shoulder isn't dragging the foot across the
 *     table. Return the knee to centre afterwards.
 *
 * Channel map (docs/wiring.md § Servo channels):
 *   0 L1 front-left shoulder
 *   1 L3 front-left knee
 *   2 R1 front-right shoulder
 *   3 R3 front-right knee
 *   4 L2 back-left shoulder
 *   5 L4 back-left knee
 *   6 R2 back-right shoulder
 *   7 R4 back-right knee
 *
 * Sweep is intentionally conservative: centre ±30 ticks (≈ ±0.15 ms, ≈ ±14°).
 * Existing sesame firmware uses 150–600 ticks full range; we stay well inside.
 *
 * KNEE_LIFT_SIGN assumes +ticks curls the knee to lift the foot. If your
 * mechanical build is the other way round (the first shoulder test drives
 * the foot INTO the table instead of away from it), flip this to -1.
 */
#define KNEE_LIFT_SIGN      (+1)
#define KNEE_LIFT_TICKS     80     /* bigger than SERVO_SWEEP_TICKS: real lift, not a wiggle */

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_err.h"
#include "driver/i2c_master.h"

#include "bsp/esp-bsp.h"
#include "esp_codec_dev.h"
#include "esp_io_expander.h"

static const char *TAG = "iso_servos";

/* ---- PCA9685 ----------------------------------------------------------- */

#define PCA9685_ADDR        0x40
#define PCA9685_MODE1       0x00
#define PCA9685_PRESCALE    0xFE
#define PCA9685_LED0_ON_L   0x06

#define SERVO_FREQ_HZ       50       /* standard 50 Hz for hobby servos */
#define SERVO_CENTRE_TICKS  307      /* 1.5 ms @ 50 Hz with 12-bit counter */
#define SERVO_SWEEP_TICKS   30       /* ±30 ticks ≈ ±0.15 ms, intentionally gentle */

#define NUM_SERVOS          8

static const char *s_servo_label[NUM_SERVOS] = {
    "ch0 L1 front-left shoulder",
    "ch1 L3 front-left knee",
    "ch2 R1 front-right shoulder",
    "ch3 R3 front-right knee",
    "ch4 L2 back-left shoulder",
    "ch5 L4 back-left knee",
    "ch6 R2 back-right shoulder",
    "ch7 R4 back-right knee",
};

/* Per channel: which channel is the matching knee that lifts this leg's foot
 * off the ground before the shoulder sweeps? -1 = this channel is itself a
 * knee, no lift needed. Pairings come straight from the channel map above:
 * leg 0 = ch0+ch1, leg 1 = ch2+ch3, leg 2 = ch4+ch5, leg 3 = ch6+ch7. */
static const int s_partner_knee[NUM_SERVOS] = {
    1,   /* ch0 shoulder → ch1 knee */
    -1,  /* ch1 is a knee */
    3,   /* ch2 shoulder → ch3 knee */
    -1,  /* ch3 is a knee */
    5,   /* ch4 shoulder → ch5 knee */
    -1,  /* ch5 is a knee */
    7,   /* ch6 shoulder → ch7 knee */
    -1,  /* ch7 is a knee */
};

static i2c_master_dev_handle_t s_pca;

static esp_err_t pca_write8(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = { reg, val };
    return i2c_master_transmit(s_pca, buf, sizeof(buf), 1000);
}

static esp_err_t pca_set_pwm(uint8_t ch, uint16_t on, uint16_t off)
{
    uint8_t buf[5] = {
        (uint8_t)(PCA9685_LED0_ON_L + 4 * ch),
        (uint8_t)(on & 0xFF),
        (uint8_t)(on >> 8),
        (uint8_t)(off & 0xFF),
        (uint8_t)(off >> 8),
    };
    return i2c_master_transmit(s_pca, buf, sizeof(buf), 1000);
}

static esp_err_t pca_init(void)
{
    i2c_master_bus_handle_t bus = bsp_i2c_get_handle();
    if (!bus) {
        ESP_LOGE(TAG, "no I2C bus handle");
        return ESP_FAIL;
    }

    i2c_device_config_t devcfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = PCA9685_ADDR,
        .scl_speed_hz    = 400000,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &devcfg, &s_pca));

    /* Sleep the chip so we can set the prescaler. */
    ESP_ERROR_CHECK(pca_write8(PCA9685_MODE1, 0x10));

    /* prescale = round(25MHz / (4096 * freq)) - 1 */
    uint8_t prescale = (uint8_t)lroundf(25000000.0f / (4096.0f * (float)SERVO_FREQ_HZ)) - 1;
    ESP_LOGI(TAG, "PCA9685 prescale = %u (for %d Hz)", prescale, SERVO_FREQ_HZ);
    ESP_ERROR_CHECK(pca_write8(PCA9685_PRESCALE, prescale));

    /* wake + auto-increment */
    ESP_ERROR_CHECK(pca_write8(PCA9685_MODE1, 0x20));
    vTaskDelay(pdMS_TO_TICKS(5));
    return ESP_OK;
}

static void servo_write_ticks(uint8_t ch, uint16_t ticks)
{
    /* on-edge at 0, off-edge at `ticks` within the 4096-tick period */
    ESP_ERROR_CHECK(pca_set_pwm(ch, 0, ticks));
}

static void servo_all_centre(void)
{
    for (int ch = 0; ch < NUM_SERVOS; ch++) {
        servo_write_ticks(ch, SERVO_CENTRE_TICKS);
    }
}

/* ---- Speaker ----------------------------------------------------------- */

#define SAMPLE_RATE_HZ      24000
#define BEEP_MS             180
#define BEEP_AMPLITUDE      6000
#define SPK_VOLUME          25
#define FRAME_SAMPLES       512

static esp_codec_dev_handle_t s_spk;
static esp_io_expander_handle_t s_ioe;

/* Rising scale across the 8 servos: a two-octave sweep so successive
 * channels are audibly distinct. C4 (261.6) up to C6 (1046.5) ish. */
static const int s_beep_hz[NUM_SERVOS] = {
    262, 330, 392, 494, 587, 698, 831, 1047,
};

static void play_sine_ms(int freq_hz, int ms)
{
    const int total_frames = (SAMPLE_RATE_HZ * ms) / 1000;
    int16_t buf[FRAME_SAMPLES * 2];
    double phase = 0.0;
    const double step = 2.0 * M_PI * (double)freq_hz / (double)SAMPLE_RATE_HZ;

    int frames_left = total_frames;
    while (frames_left > 0) {
        int n = frames_left < FRAME_SAMPLES ? frames_left : FRAME_SAMPLES;
        for (int i = 0; i < n; i++) {
            int16_t s = (int16_t)(sin(phase) * BEEP_AMPLITUDE);
            buf[2 * i + 0] = s;
            buf[2 * i + 1] = s;
            phase += step;
            if (phase > 2.0 * M_PI) phase -= 2.0 * M_PI;
        }
        esp_codec_dev_write(s_spk, buf, n * 2 * sizeof(int16_t));
        frames_left -= n;
    }
}

static void beep(int freq_hz, int ms)
{
    /* PA on → 30 ms pre-roll → tone → 50 ms tail → PA off.
     * (Lesson from NS4150B amp settle-timing memory.) */
    esp_io_expander_set_level(s_ioe, IO_EXPANDER_PIN_NUM_4, 1);
    vTaskDelay(pdMS_TO_TICKS(30));
    play_sine_ms(freq_hz, ms);
    vTaskDelay(pdMS_TO_TICKS(50));
    esp_io_expander_set_level(s_ioe, IO_EXPANDER_PIN_NUM_4, 0);
}

/* ---- Main -------------------------------------------------------------- */

static void sweep_servo(int ch)
{
    const uint16_t c = SERVO_CENTRE_TICKS;
    const uint16_t lo = c - SERVO_SWEEP_TICKS;
    const uint16_t hi = c + SERVO_SWEEP_TICKS;

    servo_write_ticks(ch, c);   vTaskDelay(pdMS_TO_TICKS(300));
    servo_write_ticks(ch, hi);  vTaskDelay(pdMS_TO_TICKS(400));
    servo_write_ticks(ch, c);   vTaskDelay(pdMS_TO_TICKS(300));
    servo_write_ticks(ch, lo);  vTaskDelay(pdMS_TO_TICKS(400));
    servo_write_ticks(ch, c);   vTaskDelay(pdMS_TO_TICKS(300));
}

void app_main(void)
{
    ESP_LOGI(TAG, "isolation servo test: starting");

    /* IO expander + speaker init (same order as iso_spk). */
    ESP_ERROR_CHECK(bsp_io_expander_init());
    vTaskDelay(pdMS_TO_TICKS(100));
    s_ioe = bsp_get_io_expander_handle();
    if (!s_ioe) { ESP_LOGE(TAG, "no io expander"); return; }

    s_spk = bsp_audio_codec_speaker_init();
    if (!s_spk) { ESP_LOGE(TAG, "no speaker codec"); return; }

    esp_codec_dev_sample_info_t fs = {
        .bits_per_sample = 16,
        .channel         = 2,
        .sample_rate     = SAMPLE_RATE_HZ,
    };
    ESP_ERROR_CHECK(esp_codec_dev_open(s_spk, &fs));
    ESP_ERROR_CHECK(esp_codec_dev_set_out_vol(s_spk, SPK_VOLUME));

    /* PCA9685 init + zero every channel. */
    ESP_ERROR_CHECK(pca_init());
    ESP_LOGI(TAG, "centring all %d servos (ticks=%d)", NUM_SERVOS, SERVO_CENTRE_TICKS);
    servo_all_centre();

    /* Safety pause: three descending beeps counting down, 1 s each.
     * Gives you time to kill power if a leg just lurched. */
    ESP_LOGI(TAG, "3-second safety pause — pull power if anything looks wrong");
    beep(880, 120); vTaskDelay(pdMS_TO_TICKS(880));
    beep(660, 120); vTaskDelay(pdMS_TO_TICKS(880));
    beep(440, 120); vTaskDelay(pdMS_TO_TICKS(880));

    /* One beep per servo, then gentle sweep. Tone rises channel 0 → 7.
     * For shoulders, lift that leg's foot first by bending its partner knee. */
    for (int ch = 0; ch < NUM_SERVOS; ch++) {
        ESP_LOGI(TAG, "testing %s (beep %d Hz)", s_servo_label[ch], s_beep_hz[ch]);
        beep(s_beep_hz[ch], BEEP_MS);
        vTaskDelay(pdMS_TO_TICKS(250));

        int knee = s_partner_knee[ch];
        if (knee >= 0) {
            uint16_t lifted = SERVO_CENTRE_TICKS + KNEE_LIFT_SIGN * KNEE_LIFT_TICKS;
            ESP_LOGI(TAG, "  lifting foot: ch%d knee → %u ticks", knee, lifted);
            servo_write_ticks(knee, lifted);
            vTaskDelay(pdMS_TO_TICKS(500));   /* let the knee reach position */
        }

        sweep_servo(ch);

        if (knee >= 0) {
            ESP_LOGI(TAG, "  lowering foot: ch%d knee → centre", knee);
            servo_write_ticks(knee, SERVO_CENTRE_TICKS);
            vTaskDelay(pdMS_TO_TICKS(500));
        }

        vTaskDelay(pdMS_TO_TICKS(400));
    }

    ESP_LOGI(TAG, "done; holding all servos at centre");
    servo_all_centre();
    while (1) vTaskDelay(pdMS_TO_TICKS(1000));
}
