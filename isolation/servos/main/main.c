/* Sesame-pet servo isolation test.
 *
 * Goals (from Mike, 2026-12-23):
 *   - zero every servo to REST (all 90°) first
 *   - wait a safety beat so the user can kill power if a leg lurches
 *   - then move each servo one by one: beep → gentle sweep around centre → return
 *   - beep tone rises from low (first servo tested, L1) to high (last, R4)
 *   - when testing a SHOULDER, first lift that leg's foot off the surface by
 *     bending its own knee the correct way for that leg. Lower the knee after.
 *
 * Channel map (docs/wiring.md § Servo channels):
 *   15 L1 front-left shoulder
 *   14 L3 front-left knee
 *   13 R1 front-right shoulder
 *   12 R3 front-right knee
 *   11 L2 back-left shoulder
 *   10 L4 back-left knee
 *    9 R2 back-right shoulder
 *    8 R4 back-right knee
 * Servos are plugged in from the far end of the PCA9685, counting down.
 * Channels 0–7 are free.
 *
 * Geometry lifted from the original Sesame firmware
 * (https://github.com/dorianborian/sesame-robot/blob/main/firmware/):
 *   - REST pose = all 8 servos at 90°.
 *   - Pulse range: 0°=732µs, 180°=2929µs (wider than the hobby "1-2ms" default);
 *     at 50Hz/12-bit, 1µs ≈ 0.2048 ticks, so 90° ≈ 375 ticks (not 307).
 *   - Knee lift direction (from WAVE/BOW/STAND analysis):
 *       L3 (FL knee), R4 (BR knee)  → STAND=0,   so lifting foot = angle >90°
 *       R3 (FR knee), L4 (BL knee)  → STAND=180, so lifting foot = angle <90°
 *   - Movements are step-limited to 5° per 25ms and a 20ms stagger between servos
 *     (original's "motorCurrentDelay") to avoid brownout on inductive spikes.
 *
 * Sweep is intentionally conservative: ±15° around 90° (75°..105°), well inside
 * the 0..180 envelope.
 */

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

#define SERVO_FREQ_HZ       50
#define PERIOD_US           20000      /* 1 / 50 Hz */
#define PWM_RESOLUTION      4096

/* Match the original firmware's pulse mapping. */
#define PULSE_MIN_US        732        /* 0°   */
#define PULSE_MAX_US        2929       /* 180° */

/* Step-limit to match the original's behaviour. */
#define STEP_DEG_PER_WRITE  5
#define STEP_INTERVAL_MS    25
#define INTER_SERVO_STAG_MS 20

/* Test motion. Centre is 90°, sweep ±15° either side. Lift knee by 40°. */
#define CENTRE_DEG          90
#define SWEEP_DEG           15
#define KNEE_LIFT_DEG       40

#define NUM_SERVOS          8
#define NUM_PCA_CHANNELS    16

/* Physical PCA9685 channel per servo, in the order we want to test them
 * (shoulder-then-knee per leg). Servos are plugged in from the far end of
 * the board, counting down: L1=15, L3=14, R1=13, R3=12, L2=11, L4=10, R2=9, R4=8. */
static const uint8_t s_servo_ch[NUM_SERVOS] = {
    15,  /* L1 front-left shoulder  */
    14,  /* L3 front-left knee      */
    13,  /* R1 front-right shoulder */
    12,  /* R3 front-right knee     */
    11,  /* L2 back-left shoulder   */
    10,  /* L4 back-left knee       */
     9,  /* R2 back-right shoulder  */
     8,  /* R4 back-right knee      */
};

static const char *s_servo_label[NUM_SERVOS] = {
    "ch15 L1 front-left shoulder",
    "ch14 L3 front-left knee",
    "ch13 R1 front-right shoulder",
    "ch12 R3 front-right knee",
    "ch11 L2 back-left shoulder",
    "ch10 L4 back-left knee",
    "ch9 R2 back-right shoulder",
    "ch8 R4 back-right knee",
};

/* For each servo (by test-order index), the physical channel of its leg's
 * knee partner (-1 if that servo IS a knee). */
static const int s_partner_knee_ch[NUM_SERVOS] = {
    14, -1,   /* FL: L1 shoulder ↔ L3 knee */
    12, -1,   /* FR: R1 shoulder ↔ R3 knee */
    10, -1,   /* BL: L2 shoulder ↔ L4 knee */
     8, -1,   /* BR: R2 shoulder ↔ R4 knee */
};

/* For each physical PCA channel, the angle that lifts that knee's foot off
 * the ground. Derived from the original STAND pose (knees away from 90° in
 * opposite directions per side/front-back): L3/R4 stand at 0, so lift =
 * toward 180; R3/L4 stand at 180, so lift = toward 0. Non-knee entries
 * (and unused channels) are -1. */
static int s_knee_lift_deg[NUM_PCA_CHANNELS];

static void init_knee_lift_table(void)
{
    for (int i = 0; i < NUM_PCA_CHANNELS; i++) s_knee_lift_deg[i] = -1;
    s_knee_lift_deg[14] = CENTRE_DEG + KNEE_LIFT_DEG;  /* L3: lift = 130° */
    s_knee_lift_deg[12] = CENTRE_DEG - KNEE_LIFT_DEG;  /* R3: lift =  50° */
    s_knee_lift_deg[10] = CENTRE_DEG - KNEE_LIFT_DEG;  /* L4: lift =  50° */
    s_knee_lift_deg[ 8] = CENTRE_DEG + KNEE_LIFT_DEG;  /* R4: lift = 130° */
}

static i2c_master_dev_handle_t s_pca;
static int s_position_deg[NUM_PCA_CHANNELS];  /* last commanded angle per channel */

static uint16_t deg_to_ticks(int deg)
{
    if (deg < 0) deg = 0;
    if (deg > 180) deg = 180;
    int us = PULSE_MIN_US + (deg * (PULSE_MAX_US - PULSE_MIN_US)) / 180;
    /* ticks = us * 4096 / 20000  (period at 50Hz) */
    return (uint16_t)((us * PWM_RESOLUTION) / PERIOD_US);
}

static esp_err_t pca_write8(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = { reg, val };
    return i2c_master_transmit(s_pca, buf, sizeof(buf), 1000);
}

static esp_err_t pca_read8(uint8_t reg, uint8_t *val)
{
    return i2c_master_transmit_receive(s_pca, &reg, 1, val, 1, 1000);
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

static void servo_write_raw(uint8_t ch, int deg)
{
    ESP_ERROR_CHECK(pca_set_pwm(ch, 0, deg_to_ticks(deg)));
    s_position_deg[ch] = deg;
}

/* Ease one servo from its last commanded angle to `target_deg` at
 * STEP_DEG_PER_WRITE per STEP_INTERVAL_MS. Blocks until arrived. */
static void servo_ease_to(uint8_t ch, int target_deg)
{
    int pos = s_position_deg[ch];
    while (pos != target_deg) {
        int delta = target_deg - pos;
        int step = delta;
        if (step >  STEP_DEG_PER_WRITE) step =  STEP_DEG_PER_WRITE;
        if (step < -STEP_DEG_PER_WRITE) step = -STEP_DEG_PER_WRITE;
        pos += step;
        servo_write_raw(ch, pos);
        vTaskDelay(pdMS_TO_TICKS(STEP_INTERVAL_MS));
    }
}

/* Centre all servos with the original's inter-servo stagger. Called at boot
 * from an unknown physical state — so each one eases from 90° (assumed start
 * point; the first write still snaps the servo if it's elsewhere, but after
 * that all moves are eased). */
static void servo_all_centre_initial(void)
{
    for (int i = 0; i < NUM_SERVOS; i++) {
        uint8_t ch = s_servo_ch[i];
        s_position_deg[ch] = CENTRE_DEG;      /* seed easing model */
        servo_write_raw(ch, CENTRE_DEG);      /* single write to centre */
        vTaskDelay(pdMS_TO_TICKS(INTER_SERVO_STAG_MS));
    }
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

    /* Probe: scan all 7-bit I2C addresses so we can see whether 0x40 ACKs,
     * and surface any surprise device. Log the full list. */
    ESP_LOGI(TAG, "I2C scan:");
    bool found_pca = false;
    for (uint8_t addr = 0x08; addr < 0x78; addr++) {
        if (i2c_master_probe(bus, addr, 50) == ESP_OK) {
            ESP_LOGI(TAG, "  0x%02X ACK%s", addr, addr == PCA9685_ADDR ? " (PCA9685)" : "");
            if (addr == PCA9685_ADDR) found_pca = true;
        }
    }
    if (!found_pca) {
        ESP_LOGE(TAG, "PCA9685 NOT found at 0x%02X — check wiring/power/address jumpers",
                 PCA9685_ADDR);
        return ESP_ERR_NOT_FOUND;
    }

    /* Sleep the chip so we can set the prescaler. */
    ESP_ERROR_CHECK(pca_write8(PCA9685_MODE1, 0x10));

    /* Read back MODE1 — if write didn't stick we're talking to the wrong thing. */
    uint8_t mode1 = 0xFF;
    esp_err_t rr = pca_read8(PCA9685_MODE1, &mode1);
    ESP_LOGI(TAG, "MODE1 readback after sleep: 0x%02X (err=%d, expect 0x11: SLEEP+restart-latched)",
             mode1, rr);

    /* prescale = round(25MHz / (4096 * freq)) - 1 */
    uint8_t prescale = (uint8_t)lroundf(25000000.0f / (4096.0f * (float)SERVO_FREQ_HZ)) - 1;
    ESP_LOGI(TAG, "PCA9685 prescale=%u (for %d Hz); 90°=%u ticks (match original 732-2929µs)",
             prescale, SERVO_FREQ_HZ, deg_to_ticks(CENTRE_DEG));
    ESP_ERROR_CHECK(pca_write8(PCA9685_PRESCALE, prescale));

    /* wake + auto-increment */
    ESP_ERROR_CHECK(pca_write8(PCA9685_MODE1, 0x20));
    vTaskDelay(pdMS_TO_TICKS(5));
    return ESP_OK;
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

static void test_one_servo(int i)
{
    uint8_t ch = s_servo_ch[i];
    ESP_LOGI(TAG, "testing %s (beep %d Hz)", s_servo_label[i], s_beep_hz[i]);
    beep(s_beep_hz[i], BEEP_MS);
    vTaskDelay(pdMS_TO_TICKS(250));

    int knee_ch = s_partner_knee_ch[i];
    if (knee_ch >= 0) {
        int lift = s_knee_lift_deg[knee_ch];
        ESP_LOGI(TAG, "  lifting foot: ch%d knee → %d°", knee_ch, lift);
        servo_ease_to((uint8_t)knee_ch, lift);
        vTaskDelay(pdMS_TO_TICKS(300));
    }

    servo_ease_to(ch, CENTRE_DEG + SWEEP_DEG);
    vTaskDelay(pdMS_TO_TICKS(200));
    servo_ease_to(ch, CENTRE_DEG - SWEEP_DEG);
    vTaskDelay(pdMS_TO_TICKS(200));
    servo_ease_to(ch, CENTRE_DEG);
    vTaskDelay(pdMS_TO_TICKS(200));

    if (knee_ch >= 0) {
        ESP_LOGI(TAG, "  lowering foot: ch%d knee → %d°", knee_ch, CENTRE_DEG);
        servo_ease_to((uint8_t)knee_ch, CENTRE_DEG);
        vTaskDelay(pdMS_TO_TICKS(300));
    }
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

    /* PCA9685 init + REST pose (all 90°). */
    ESP_ERROR_CHECK(pca_init());
    init_knee_lift_table();
    ESP_LOGI(TAG, "REST pose: all servos → %d° (20ms stagger)", CENTRE_DEG);
    servo_all_centre_initial();

    /* Safety pause: three descending beeps counting down, ~1 s each. */
    ESP_LOGI(TAG, "3-second safety pause — pull power if anything looks wrong");
    beep(880, 120); vTaskDelay(pdMS_TO_TICKS(880));
    beep(660, 120); vTaskDelay(pdMS_TO_TICKS(880));
    beep(440, 120); vTaskDelay(pdMS_TO_TICKS(880));

    /* One servo at a time, in test-order (L1, L3, R1, R3, L2, L4, R2, R4).
     * Shoulders lift their own leg first. */
    for (int i = 0; i < NUM_SERVOS; i++) {
        test_one_servo(i);
        vTaskDelay(pdMS_TO_TICKS(400));
    }

    ESP_LOGI(TAG, "done; holding REST pose");
    while (1) vTaskDelay(pdMS_TO_TICKS(1000));
}
