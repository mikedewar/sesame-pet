/* Sesame-pet servo REPL.
 *
 * Interactive serial control for the 8 leg servos — type commands at the
 * USB-serial console to drive any servo to any angle, so horn offsets can
 * be measured one leg at a time.
 *
 * Wiring: identical to isolation/servos — PCA9685 at 0x40 on the BSP I²C bus,
 * servos on physical channels 15..8 (L1 L3 R1 R3 L2 L4 R2 R4). OE must be
 * tied to GND externally. Channels 0..7 are untouched.
 *
 * Commands (one per line, LF-terminated; echoed back):
 *   ?                help
 *   l                list current commanded angles for all 8 servos
 *   s <ch> <deg>     set physical channel <ch> (8..15) to <deg> (0..180)
 *   n <name> <deg>   set by name (L1 L3 R1 R3 L2 L4 R2 R4) to <deg>
 *   a <deg>          set ALL 8 servos to <deg> (with 20ms stagger)
 *   rest             shorthand for `a 90`
 *   off              put chip to sleep (OE still matters, but servos go limp)
 *   on               wake chip (applies the last commanded positions)
 *
 * Geometry: 0°=732µs, 180°=2929µs, 50Hz (from the original Sesame firmware).
 */

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_err.h"
#include "driver/i2c_master.h"
#include "driver/usb_serial_jtag.h"

#include "bsp/esp-bsp.h"

static const char *TAG = "servo_repl";

/* ---- PCA9685 ----------------------------------------------------------- */

#define PCA9685_ADDR        0x40
#define PCA9685_MODE1       0x00
#define PCA9685_PRESCALE    0xFE
#define PCA9685_LED0_ON_L   0x06

#define SERVO_FREQ_HZ       50
#define PERIOD_US           20000
#define PWM_RESOLUTION      4096

#define PULSE_MIN_US        732
#define PULSE_MAX_US        2929

#define NUM_PCA_CHANNELS    16
#define FIRST_SERVO_CH      8
#define LAST_SERVO_CH       15
#define INTER_SERVO_STAG_MS 20

static i2c_master_dev_handle_t s_pca;
static int s_position_deg[NUM_PCA_CHANNELS];

/* Named servo → physical channel. Index with the enum below so lookups
 * are self-documenting. */
static const struct {
    const char *name;
    uint8_t ch;
    const char *joint;
} s_servo_map[] = {
    { "L1", 15, "front-left shoulder"  },
    { "L3", 14, "front-left knee"      },
    { "R1", 13, "front-right shoulder" },
    { "R3", 12, "front-right knee"     },
    { "L2", 11, "back-left shoulder"   },
    { "L4", 10, "back-left knee"       },
    { "R2",  9, "back-right shoulder"  },
    { "R4",  8, "back-right knee"      },
};
#define NUM_SERVOS (sizeof(s_servo_map) / sizeof(s_servo_map[0]))

static uint16_t deg_to_ticks(int deg)
{
    if (deg < 0) deg = 0;
    if (deg > 180) deg = 180;
    int us = PULSE_MIN_US + (deg * (PULSE_MAX_US - PULSE_MIN_US)) / 180;
    return (uint16_t)((us * PWM_RESOLUTION) / PERIOD_US);
}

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

static void servo_write(uint8_t ch, int deg)
{
    ESP_ERROR_CHECK(pca_set_pwm(ch, 0, deg_to_ticks(deg)));
    s_position_deg[ch] = deg;
}

static esp_err_t pca_init(void)
{
    i2c_master_bus_handle_t bus = bsp_i2c_get_handle();
    if (!bus) { ESP_LOGE(TAG, "no I2C bus handle"); return ESP_FAIL; }

    i2c_device_config_t devcfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = PCA9685_ADDR,
        .scl_speed_hz    = 400000,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &devcfg, &s_pca));

    if (i2c_master_probe(bus, PCA9685_ADDR, 100) != ESP_OK) {
        ESP_LOGE(TAG, "PCA9685 not ACKing at 0x%02X", PCA9685_ADDR);
        return ESP_ERR_NOT_FOUND;
    }

    ESP_ERROR_CHECK(pca_write8(PCA9685_MODE1, 0x10));  /* sleep */
    uint8_t prescale = (uint8_t)lroundf(25000000.0f / (4096.0f * (float)SERVO_FREQ_HZ)) - 1;
    ESP_ERROR_CHECK(pca_write8(PCA9685_PRESCALE, prescale));
    ESP_ERROR_CHECK(pca_write8(PCA9685_MODE1, 0x20));  /* wake + auto-inc */
    vTaskDelay(pdMS_TO_TICKS(5));
    return ESP_OK;
}

static void pca_sleep(bool sleep)
{
    pca_write8(PCA9685_MODE1, sleep ? 0x10 : 0x20);
    vTaskDelay(pdMS_TO_TICKS(5));
    if (!sleep) {
        /* Re-apply last commanded positions on wake. */
        for (int ch = FIRST_SERVO_CH; ch <= LAST_SERVO_CH; ch++) {
            pca_set_pwm(ch, 0, deg_to_ticks(s_position_deg[ch]));
            vTaskDelay(pdMS_TO_TICKS(INTER_SERVO_STAG_MS));
        }
    }
}

/* ---- REPL -------------------------------------------------------------- */

static int lookup_name(const char *name)
{
    for (size_t i = 0; i < NUM_SERVOS; i++) {
        if (strcasecmp(s_servo_map[i].name, name) == 0) {
            return s_servo_map[i].ch;
        }
    }
    return -1;
}

static const char *channel_joint(uint8_t ch)
{
    for (size_t i = 0; i < NUM_SERVOS; i++) {
        if (s_servo_map[i].ch == ch) return s_servo_map[i].joint;
    }
    return "?";
}

static const char *channel_name(uint8_t ch)
{
    for (size_t i = 0; i < NUM_SERVOS; i++) {
        if (s_servo_map[i].ch == ch) return s_servo_map[i].name;
    }
    return "?";
}

static void cmd_help(void)
{
    printf(
      "commands:\n"
      "  ?                     this help\n"
      "  l                     list commanded angles for every servo\n"
      "  s <ch> <deg>          set physical channel 8..15 to 0..180 deg\n"
      "  n <name> <deg>        set by name: L1 L3 R1 R3 L2 L4 R2 R4\n"
      "  a <deg>               set ALL 8 servos (20ms stagger)\n"
      "  rest                  shorthand for `a 90`\n"
      "  off                   sleep the PCA9685 (servos go limp)\n"
      "  on                    wake + reapply last positions\n"
      "named channels:\n");
    for (size_t i = 0; i < NUM_SERVOS; i++) {
        printf("  %s = ch%2u  %s\n",
               s_servo_map[i].name, s_servo_map[i].ch, s_servo_map[i].joint);
    }
}

static void cmd_list(void)
{
    for (size_t i = 0; i < NUM_SERVOS; i++) {
        uint8_t ch = s_servo_map[i].ch;
        printf("  %s ch%2u  %-24s %3d deg\n",
               s_servo_map[i].name, ch, s_servo_map[i].joint, s_position_deg[ch]);
    }
}

static bool parse_int(const char *tok, int *out)
{
    if (!tok || !*tok) return false;
    char *end = NULL;
    long v = strtol(tok, &end, 10);
    if (end == tok) return false;
    *out = (int)v;
    return true;
}

static void handle_line(char *line)
{
    while (*line && isspace((unsigned char)*line)) line++;
    if (!*line) return;

    char *tok = strtok(line, " \t");
    if (!tok) return;

    if (strcmp(tok, "?") == 0 || strcasecmp(tok, "help") == 0) {
        cmd_help(); return;
    }
    if (strcmp(tok, "l") == 0 || strcasecmp(tok, "list") == 0) {
        cmd_list(); return;
    }
    if (strcasecmp(tok, "rest") == 0) {
        for (size_t i = 0; i < NUM_SERVOS; i++) {
            servo_write(s_servo_map[i].ch, 90);
            vTaskDelay(pdMS_TO_TICKS(INTER_SERVO_STAG_MS));
        }
        printf("rest: all 8 servos -> 90 deg\n");
        return;
    }
    if (strcasecmp(tok, "off") == 0) { pca_sleep(true);  printf("chip asleep\n"); return; }
    if (strcasecmp(tok, "on")  == 0) { pca_sleep(false); printf("chip awake, positions reapplied\n"); return; }

    if (strcmp(tok, "a") == 0) {
        char *dtok = strtok(NULL, " \t");
        int deg;
        if (!parse_int(dtok, &deg)) { printf("usage: a <deg>\n"); return; }
        for (size_t i = 0; i < NUM_SERVOS; i++) {
            servo_write(s_servo_map[i].ch, deg);
            vTaskDelay(pdMS_TO_TICKS(INTER_SERVO_STAG_MS));
        }
        printf("all -> %d deg\n", deg);
        return;
    }

    if (strcmp(tok, "s") == 0) {
        char *ctok = strtok(NULL, " \t");
        char *dtok = strtok(NULL, " \t");
        int ch, deg;
        if (!parse_int(ctok, &ch) || !parse_int(dtok, &deg)) {
            printf("usage: s <ch> <deg>\n"); return;
        }
        if (ch < FIRST_SERVO_CH || ch > LAST_SERVO_CH) {
            printf("channel %d out of range (%d..%d)\n", ch, FIRST_SERVO_CH, LAST_SERVO_CH);
            return;
        }
        servo_write((uint8_t)ch, deg);
        printf("ch%d (%s %s) -> %d deg\n", ch, channel_name(ch), channel_joint(ch), deg);
        return;
    }

    if (strcmp(tok, "n") == 0) {
        char *ntok = strtok(NULL, " \t");
        char *dtok = strtok(NULL, " \t");
        int deg;
        if (!ntok || !parse_int(dtok, &deg)) { printf("usage: n <name> <deg>\n"); return; }
        int ch = lookup_name(ntok);
        if (ch < 0) { printf("unknown name %s (try L1 L3 R1 R3 L2 L4 R2 R4)\n", ntok); return; }
        servo_write((uint8_t)ch, deg);
        printf("%s (ch%d %s) -> %d deg\n", ntok, ch, channel_joint(ch), deg);
        return;
    }

    printf("unknown command: %s   (type ? for help)\n", tok);
}

static void repl_task(void *arg)
{
    (void)arg;
    char line[128];
    size_t len = 0;
    uint8_t rx[32];

    vTaskDelay(pdMS_TO_TICKS(500));
    printf("\nsesame servo REPL ready. type ? for help.\n> ");
    fflush(stdout);

    while (1) {
        int n = usb_serial_jtag_read_bytes(rx, sizeof(rx), pdMS_TO_TICKS(100));
        if (n <= 0) continue;
        for (int i = 0; i < n; i++) {
            char c = (char)rx[i];
            if (c == '\r') continue;
            if (c == '\n') {
                line[len] = '\0';
                putchar('\n');
                fflush(stdout);
                handle_line(line);
                len = 0;
                printf("> ");
                fflush(stdout);
                continue;
            }
            if (c == 0x7f || c == '\b') {
                if (len > 0) {
                    len--;
                    printf("\b \b");
                    fflush(stdout);
                }
                continue;
            }
            if (len < sizeof(line) - 1 && (unsigned char)c >= 0x20 && (unsigned char)c < 0x7f) {
                line[len++] = c;
                putchar(c);
                fflush(stdout);
            }
        }
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "servo REPL: starting");
    ESP_ERROR_CHECK(bsp_i2c_init());
    ESP_ERROR_CHECK(pca_init());

    /* Seed last-position cache to 90°; do NOT drive the servos. On startup
     * the chip wakes up but we leave PWM alone — Mike will drive them
     * manually one at a time. */
    for (int ch = 0; ch < NUM_PCA_CHANNELS; ch++) s_position_deg[ch] = 90;

    /* Install USB-serial-JTAG driver so we can read bytes synchronously. */
    usb_serial_jtag_driver_config_t cfg = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&cfg));

    setvbuf(stdout, NULL, _IONBF, 0);

    xTaskCreate(repl_task, "repl", 4096, NULL, 5, NULL);
}
