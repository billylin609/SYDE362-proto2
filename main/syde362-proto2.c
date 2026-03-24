/**
 * @file main.c
 * @brief Potentiometer clinometer — continuous ADC background task
 *
 * Architecture:
 *   - adc_task: runs at 50 Hz, continuously reads ADC through the
 *     full filter pipeline (oversample → median → EMA → deadband).
 *     Publishes the latest angle to a shared variable (atomic read).
 *   - ui_task:  handles button presses, calibration, angle capture,
 *     user input, and distance computation.  Reads the current angle
 *     from the shared variable whenever it needs a snapshot — no
 *     filter lag or convergence delay.
 *
 * Hardware:
 *   - 500kΩ potentiometer on GPIO36 (ADC1_CH0 / A0)
 *   - Momentary push button on GPIO15 (active-low, internal pull-up)
 *
 * ESP-IDF v5.5
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"

/* ───────────────────────── Configuration ───────────────────────── */

#define POT_ADC_UNIT        ADC_UNIT_1
#define POT_ADC_CHANNEL     ADC_CHANNEL_0
#define POT_ADC_ATTEN       ADC_ATTEN_DB_12
#define POT_ADC_BITWIDTH    ADC_BITWIDTH_12
#define POT_ANGLE_RANGE     270.0f

/**
 * 0 = normal (CW increases), 1 = inverted (CCW increases)
 */
#define ANGLE_INVERT        0

#define BUTTON_GPIO         GPIO_NUM_15
#define DEBOUNCE_MASK       0xFF

#define OVERSAMPLE_COUNT    64
#define MEDIAN_WINDOW       5
#define EMA_ALPHA           0.4f
#define DEADBAND_DEG        0.15f

#define ZERO_STABLE_COUNT   25
#define ZERO_STABLE_THRESH  0.5f

#define NUM_ANGLE_ATTEMPTS  2
#define NUM_POS_ATTEMPTS    3           /* positive angle attempts for height */
#define DISTANCE_TOLERANCE_M 0.5f

#define SAMPLE_PERIOD_MS    20

#define UART_NUM            UART_NUM_0
#define UART_BUF_SIZE       256

static const char *TAG = "clinometer";

/* ═══════════════════════════════════════════════════════════════════
 * SHARED STATE (written by adc_task, read by ui_task)
 * ═══════════════════════════════════════════════════════════════════ */

static volatile float g_raw_angle      = 0.0f;  /* before zero offset */
static volatile float g_filtered_angle = 0.0f;  /* after offset + filters */
static volatile float g_zero_offset    = 0.0f;  /* set by ui_task */
static volatile int   g_raw_adc        = 0;     /* raw oversampled ADC value */
static volatile bool  g_adc_print      = true;  /* ui_task can disable 1Hz print */

#define ADC_SATURATION_THRESH  3100     /* above this = saturated / invalid */

/* ═══════════════════════════════════════════════════════════════════
 * ADC + FILTER (owned by adc_task only)
 * ═══════════════════════════════════════════════════════════════════ */

static adc_oneshot_unit_handle_t adc_handle;
static adc_cali_handle_t         cali_handle;
static bool                      cali_enabled = false;

static int   median_buf[MEDIAN_WINDOW];
static int   median_idx  = 0;
static bool  median_full = false;

static float ema_value = -1.0f;
static float last_reported_angle = -1.0f;

/* ───────────────── ADC init ───────────────────────────────────── */

static void adc_init(void)
{
    adc_oneshot_unit_init_cfg_t unit_cfg = { .unit_id = POT_ADC_UNIT };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_cfg, &adc_handle));

    adc_oneshot_chan_cfg_t chan_cfg = {
        .atten   = POT_ADC_ATTEN,
        .bitwidth = POT_ADC_BITWIDTH,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc_handle, POT_ADC_CHANNEL, &chan_cfg));

#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    adc_cali_curve_fitting_config_t cali_cfg = {
        .unit_id = POT_ADC_UNIT, .atten = POT_ADC_ATTEN, .bitwidth = POT_ADC_BITWIDTH,
    };
    if (adc_cali_create_scheme_curve_fitting(&cali_cfg, &cali_handle) == ESP_OK)
        cali_enabled = true;
#elif ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
    adc_cali_line_fitting_config_t cali_cfg = {
        .unit_id = POT_ADC_UNIT, .atten = POT_ADC_ATTEN, .bitwidth = POT_ADC_BITWIDTH,
    };
    if (adc_cali_create_scheme_line_fitting(&cali_cfg, &cali_handle) == ESP_OK)
        cali_enabled = true;
#endif
}

/* ───────────────── Filter functions ───────────────────────────── */

static int adc_read_oversampled(void)
{
    int64_t accum = 0;
    for (int i = 0; i < OVERSAMPLE_COUNT; i++) {
        int raw = 0;
        ESP_ERROR_CHECK(adc_oneshot_read(adc_handle, POT_ADC_CHANNEL, &raw));
        if (cali_enabled) {
            int mv = 0;
            adc_cali_raw_to_voltage(cali_handle, raw, &mv);
            accum += mv;
        } else {
            accum += raw;
        }
    }
    return (int)(accum / OVERSAMPLE_COUNT);
}

static int compare_int(const void *a, const void *b)
{
    return (*(const int *)a) - (*(const int *)b);
}

static int median_filter(int new_val)
{
    median_buf[median_idx] = new_val;
    median_idx = (median_idx + 1) % MEDIAN_WINDOW;
    if (median_idx == 0) median_full = true;

    int count = median_full ? MEDIAN_WINDOW : median_idx;
    int sorted[MEDIAN_WINDOW];
    memcpy(sorted, median_buf, count * sizeof(int));
    qsort(sorted, count, sizeof(int), compare_int);
    return sorted[count / 2];
}

static float ema_filter(float new_val)
{
    if (ema_value < 0.0f) {
        ema_value = new_val;
    } else {
        ema_value += EMA_ALPHA * (new_val - ema_value);
    }
    return ema_value;
}

static float deadband_filter(float angle)
{
    if (last_reported_angle < 0.0f ||
        fabsf(angle - last_reported_angle) >= DEADBAND_DEG) {
        last_reported_angle = angle;
    }
    return last_reported_angle;
}

static float value_to_angle(int value)
{
    float ratio;
    if (cali_enabled) {
        /* ESP32 ADC at 12dB attenuation saturates at ~3100 mV,
         * not the theoretical 3300 mV.  Use the actual max so
         * full pot rotation maps to the full angle range. */
        ratio = (float)value / 3100.0f;
    } else {
        ratio = (float)value / 4095.0f;
    }
    if (ratio < 0.0f) ratio = 0.0f;
    if (ratio > 1.0f) ratio = 1.0f;

    float angle = ratio * POT_ANGLE_RANGE;
#if ANGLE_INVERT
    angle = POT_ANGLE_RANGE - angle;
#endif
    return angle;
}

/* ═══════════════════════════════════════════════════════════════════
 * ADC BACKGROUND TASK
 * Runs continuously at 50 Hz. Never blocks on anything except
 * its own timing delay. Publishes g_raw_angle and g_filtered_angle.
 * ═══════════════════════════════════════════════════════════════════ */

static void adc_task(void *arg)
{
    TickType_t last_wake = xTaskGetTickCount();
    int print_counter = 0;

    while (1) {
        int   oversampled = adc_read_oversampled();
        int   med_val     = median_filter(oversampled);
        float raw_angle   = value_to_angle(med_val);

        /* Apply zero offset (set by ui_task) */
        float zeroed = raw_angle - g_zero_offset;

        float smooth = ema_filter(zeroed);
        float angle  = deadband_filter(smooth);

        /* Publish to shared state */
        g_raw_angle      = raw_angle;
        g_filtered_angle = angle;
        g_raw_adc        = oversampled;

        /* Print at 1 Hz (every 50 ticks at 50 Hz) — only if enabled */
        if (++print_counter >= 50) {
            print_counter = 0;
            if (g_adc_print) {
                if (oversampled >= ADC_SATURATION_THRESH) {
                    printf("[ADC] raw=%d  angle=%.2f° — SATURATED, move farther from the object\n",
                           oversampled, angle);
                } else {
                    printf("[ADC] raw=%d  angle=%.2f°\n", oversampled, angle);
                }
            }
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(SAMPLE_PERIOD_MS));
    }
}

/* ═══════════════════════════════════════════════════════════════════
 * BUTTON (owned by ui_task)
 * ═══════════════════════════════════════════════════════════════════ */

static uint8_t btn_shift_reg  = 0xFF;
static bool    btn_state      = false;
static bool    btn_prev_state = false;

static void button_init(void)
{
    gpio_config_t btn_cfg = {
        .pin_bit_mask = (1ULL << BUTTON_GPIO),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&btn_cfg));
}

static bool button_debounce_tick(void)
{
    int level = gpio_get_level(BUTTON_GPIO);
    btn_shift_reg = (btn_shift_reg << 1) | (level & 0x01);

    if ((btn_shift_reg & DEBOUNCE_MASK) == 0x00)
        btn_state = true;
    else if ((btn_shift_reg & DEBOUNCE_MASK) == DEBOUNCE_MASK)
        btn_state = false;

    bool pressed_event = (btn_state && !btn_prev_state);
    btn_prev_state = btn_state;
    return pressed_event;
}

/**
 * Block until a button press is detected.
 * Only ticks the debouncer — ADC runs independently in adc_task.
 */
static void wait_for_button_press(void)
{
    TickType_t last_wake = xTaskGetTickCount();
    while (1) {
        if (button_debounce_tick()) return;
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(SAMPLE_PERIOD_MS));
    }
}

/* ═══════════════════════════════════════════════════════════════════
 * UART INPUT
 * ═══════════════════════════════════════════════════════════════════ */

static void uart_input_init(void)
{
    uart_config_t uart_cfg = {
        .baud_rate  = 115200,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM, UART_BUF_SIZE * 2, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(UART_NUM, &uart_cfg));
}

static float read_height_from_serial(void)
{
    uint8_t buf[64];

    while (1) {
        printf("\n>> Enter your height to the ground (metres): ");
        fflush(stdout);

        int len = 0;
        memset(buf, 0, sizeof(buf));

        while (len < (int)(sizeof(buf) - 1)) {
            uint8_t c;
            int n = uart_read_bytes(UART_NUM, &c, 1, pdMS_TO_TICKS(100));
            if (n <= 0) continue;

            uart_write_bytes(UART_NUM, (const char *)&c, 1);

            if (c == '\r' || c == '\n') {
                printf("\n");
                break;
            }
            if (c == 0x7F || c == '\b') {
                if (len > 0) len--;
                continue;
            }
            buf[len++] = c;
        }
        buf[len] = '\0';

        if (len == 0) continue;

        char *endptr;
        float height = strtof((char *)buf, &endptr);
        if (endptr != (char *)buf && height > 0.0f) return height;

        printf("   Invalid input. Please enter a positive number (e.g. 1.65)\n");
    }
}

/* ═══════════════════════════════════════════════════════════════════
 * UI TASK — calibration, measurement, distance computation
 *
 * Reads g_filtered_angle (always fresh from adc_task) whenever
 * it needs a snapshot. No filter convergence wait needed.
 * ═══════════════════════════════════════════════════════════════════ */

static void ui_task(void *arg)
{
    float attempt_angles[NUM_ANGLE_ATTEMPTS];
    float attempt_distances[NUM_ANGLE_ATTEMPTS];

    /* ── PHASE 1: CALIBRATION ── */

    printf("\n");
    printf("============================================\n");
    printf("  Potentiometer Clinometer — Distance Tool\n");
    printf("============================================\n");
    printf("  Direction : %s\n", ANGLE_INVERT ? "INVERTED (CCW)" : "NORMAL (CW)");
    printf("  Attempts  : %d\n", NUM_ANGLE_ATTEMPTS);
    printf("  Tolerance : %.1f m\n", DISTANCE_TOLERANCE_M);
    printf("============================================\n");
    printf("\n");
    printf("Hold the device level (horizontal).\n");
    printf("Press the button to zero-calibrate.\n\n");

    wait_for_button_press();

    /* Set the zero offset — adc_task picks this up immediately */
    g_zero_offset = g_raw_angle;

    printf("Calibrating...\n");

    /* Wait for the filtered angle to stabilize at 0° */
    {
        int stable = 0;
        TickType_t last_wake = xTaskGetTickCount();
        while (stable < ZERO_STABLE_COUNT) {
            if (fabsf(g_filtered_angle) < ZERO_STABLE_THRESH)
                stable++;
            else
                stable = 0;
            vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(SAMPLE_PERIOD_MS));
        }
    }

    printf("\n>> Calibration done. Zero point locked.\n\n");

    /* ── PHASE 2+3: ANGLE MEASUREMENT + DISTANCE ── */

measure_retry:

    g_adc_print = true;    /* re-enable live ADC output for aiming */

    for (int i = 0; i < NUM_ANGLE_ATTEMPTS; i++) {
        printf("--------------------------------------------\n");
        printf("Aim at the target (depression angle).\n");
        printf("Press the button to capture attempt %d/%d.\n",
               i + 1, NUM_ANGLE_ATTEMPTS);
        printf("--------------------------------------------\n");

        wait_for_button_press();

        /* Check for ADC saturation — reading is invalid */
        if (g_raw_adc >= ADC_SATURATION_THRESH) {
            printf("\n");
            printf("!! ERROR: ADC saturated (raw=%d >= %d).\n",
                   g_raw_adc, ADC_SATURATION_THRESH);
            printf("   Reading is invalid. Move farther from the object.\n");
            printf("   Retrying attempt %d...\n\n", i + 1);
            i--;
            continue;
        }

        float angle = g_filtered_angle;

        /* Enforce negative angle */
        if (angle > 0.0f) {
            printf("\n");
            printf("!! ERROR: Angle is positive (%.2f°).\n", angle);
            printf("   The angle must be negative (looking downward).\n");
            printf("   Retrying attempt %d...\n\n", i + 1);
            i--;
            continue;
        }

        attempt_angles[i] = angle;

        printf("\n>> Attempt %d done: angle = %.2f°\n\n", i + 1, angle);
    }

    /* ── Get height — stop ADC print so it doesn't clobber the prompt ── */
    g_adc_print = false;

    float height = read_height_from_serial();
    printf("\n   Height entered: %.2f m\n\n", height);

    /* ── PHASE 4: COMPUTE ── */

    printf("============================================\n");
    printf("  RESULTS\n");
    printf("============================================\n");

    for (int i = 0; i < NUM_ANGLE_ATTEMPTS; i++) {
        float angle_rad = fabsf(attempt_angles[i]) * (M_PI / 180.0f);

        if (angle_rad < 0.001f) {
            printf("  Attempt %d: angle = %.2f° — too shallow!\n",
                   i + 1, attempt_angles[i]);
            printf("\n!! Angle too close to 0°. Please retry.\n\n");
            goto measure_retry;
        }

        attempt_distances[i] = height / tanf(angle_rad);

        printf("  Attempt %d: angle = %.2f°  ->  distance = %.2f m\n",
               i + 1, attempt_angles[i], attempt_distances[i]);
    }

    /* ── Check agreement ── */
    float d_min = attempt_distances[0];
    float d_max = attempt_distances[0];
    float d_sum = attempt_distances[0];

    for (int i = 1; i < NUM_ANGLE_ATTEMPTS; i++) {
        if (attempt_distances[i] < d_min) d_min = attempt_distances[i];
        if (attempt_distances[i] > d_max) d_max = attempt_distances[i];
        d_sum += attempt_distances[i];
    }

    float spread = d_max - d_min;
    float mean_distance = d_sum / (float)NUM_ANGLE_ATTEMPTS;

    printf("--------------------------------------------\n");
    printf("  Spread: %.2f m  (tolerance: %.1f m)\n", spread, DISTANCE_TOLERANCE_M);

    if (spread <= DISTANCE_TOLERANCE_M) {
        printf("\n");
        printf("  >> Distance measurement SUCCESS\n");
        printf("  >> Horizontal distance: %.2f m\n", mean_distance);
        printf("\n");
        printf("============================================\n");
    } else {
        printf("\n");
        printf("  >> FAIL — measurements differ by %.2f m\n", spread);
        printf("  Please retry the angle measurements.\n");
        printf("\n");
        printf("============================================\n\n");
        goto measure_retry;
    }

    /* ════════════════════════════════════════════════════════════════
     * PHASE 5: POSITIVE ANGLE MEASUREMENT (for object height)
     *
     * Geometry:
     *   height_above_eye = distance × tan(positive_angle)
     *   total_height     = height_above_eye + user_height
     *
     *   user_height is the height entered earlier (eye to ground).
     *   The negative angle gave us horizontal distance.
     *   The positive angle gives height above eye level.
     *   Total = both added together.
     * ════════════════════════════════════════════════════════════════ */

    printf("\n");
    printf("============================================\n");
    printf("  PHASE 5: HEIGHT MEASUREMENT\n");
    printf("============================================\n");
    printf("  Horizontal distance: %.2f m (from phase 4)\n", mean_distance);
    printf("  Your height (eye):   %.2f m\n", height);
    printf("============================================\n\n");

    float pos_angles[NUM_POS_ATTEMPTS];
    float pos_heights[NUM_POS_ATTEMPTS];

    g_adc_print = true;

height_retry:

    for (int i = 0; i < NUM_POS_ATTEMPTS; i++) {
        printf("--------------------------------------------\n");
        printf("Aim UP at the top of the object.\n");
        printf("Press the button to capture positive angle %d/%d.\n",
               i + 1, NUM_POS_ATTEMPTS);
        printf("--------------------------------------------\n");

        wait_for_button_press();

        /* Check for ADC saturation */
        if (g_raw_adc >= ADC_SATURATION_THRESH) {
            printf("\n");
            printf("!! ERROR: ADC saturated (raw=%d >= %d).\n",
                   g_raw_adc, ADC_SATURATION_THRESH);
            printf("   Reading is invalid. Move farther from the object.\n");
            printf("   Retrying attempt %d...\n\n", i + 1);
            i--;
            continue;
        }

        float angle = g_filtered_angle;

        /* Enforce positive angle */
        if (angle < 0.0f) {
            printf("\n");
            printf("!! ERROR: Angle is negative (%.2f°).\n", angle);
            printf("   The angle must be positive (looking upward).\n");
            printf("   Retrying attempt %d...\n\n", i + 1);
            i--;
            continue;
        }

        if (angle < 0.06f) {
            printf("\n");
            printf("!! ERROR: Angle too close to 0°.\n");
            printf("   Retrying attempt %d...\n\n", i + 1);
            i--;
            continue;
        }

        pos_angles[i] = angle;

        /* Compute height for this attempt */
        float angle_rad = angle * (M_PI / 180.0f);
        pos_heights[i] = mean_distance * tanf(angle_rad) + height;

        printf("\n>> Positive attempt %d done: angle = %.2f°  ->  height = %.2f m\n\n",
               i + 1, angle, pos_heights[i]);
    }

    g_adc_print = false;

    /* ── Check height agreement across all positive attempts ── */
    float h_min = pos_heights[0];
    float h_max = pos_heights[0];
    float h_sum = pos_heights[0];

    for (int i = 1; i < NUM_POS_ATTEMPTS; i++) {
        if (pos_heights[i] < h_min) h_min = pos_heights[i];
        if (pos_heights[i] > h_max) h_max = pos_heights[i];
        h_sum += pos_heights[i];
    }

    float h_spread = h_max - h_min;
    float mean_height = h_sum / (float)NUM_POS_ATTEMPTS;

    printf("--------------------------------------------\n");
    printf("  Height spread: %.2f m  (tolerance: %.1f m)\n",
           h_spread, DISTANCE_TOLERANCE_M);

    if (h_spread > DISTANCE_TOLERANCE_M) {
        printf("\n");
        printf("  >> FAIL — height measurements differ by %.2f m\n", h_spread);
        printf("  Please retry the positive angle measurements.\n");
        printf("\n");
        printf("============================================\n\n");
        g_adc_print = true;
        goto height_retry;
    }

    /* ── Compute averages for display ── */
    float pos_angle_sum = 0.0f;
    float neg_angle_sum = 0.0f;
    for (int i = 0; i < NUM_POS_ATTEMPTS; i++) pos_angle_sum += pos_angles[i];
    for (int i = 0; i < NUM_ANGLE_ATTEMPTS; i++) neg_angle_sum += attempt_angles[i];

    float mean_pos_angle = pos_angle_sum / (float)NUM_POS_ATTEMPTS;
    float mean_neg_angle = neg_angle_sum / (float)NUM_ANGLE_ATTEMPTS;

    printf("\n");
    printf("============================================\n");
    printf("  FINAL RESULTS\n");
    printf("============================================\n");
    printf("\n");
    printf("  Negative angle (avg):   %.2f°\n", mean_neg_angle);
    printf("  Horizontal distance:    %.2f m\n", mean_distance);
    printf("\n");
    for (int i = 0; i < NUM_POS_ATTEMPTS; i++) {
        printf("  Positive attempt %d:     %.2f°  ->  height = %.2f m\n",
               i + 1, pos_angles[i], pos_heights[i]);
    }
    printf("  Positive angle (avg):   %.2f°\n", mean_pos_angle);
    printf("  Height spread:          %.2f m\n", h_spread);
    printf("\n");
    printf("  Height above eye level: %.2f m\n", mean_height - height);
    printf("  Your height (eye):      %.2f m\n", height);
    printf("\n");
    printf("  >> TOTAL HEIGHT: %.2f m\n", mean_height);
    printf("\n");
    printf("============================================\n");

    printf("\nMeasurement complete. Reset the board to start over.\n");

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

/* ────────────────────────── Entry ─────────────────────────────── */

void app_main(void)
{
    adc_init();
    button_init();
    uart_input_init();

    /* ADC background task — runs on core 0, never stops */
    xTaskCreatePinnedToCore(adc_task, "adc_task", 4096, NULL, 6, NULL, 0);

    /* UI task — runs on core 1, handles user interaction */
    xTaskCreatePinnedToCore(ui_task, "ui_task", 8192, NULL, 5, NULL, 1);
}