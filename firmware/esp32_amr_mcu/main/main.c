#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "can_protocol.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/pulse_cnt.h"
#include "driver/twai.h"
#include "esp_log.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "amr_mcu";

// ---- Hardware Pin Mapping (adjust to your ESP32 carrier board) -------------
#define TWAI_TX_GPIO        GPIO_NUM_21
#define TWAI_RX_GPIO        GPIO_NUM_22

#define LEFT_ENC_A_GPIO     GPIO_NUM_32
#define LEFT_ENC_B_GPIO     GPIO_NUM_33
#define RIGHT_ENC_A_GPIO    GPIO_NUM_25
#define RIGHT_ENC_B_GPIO    GPIO_NUM_26

#define LEFT_PWM_GPIO       GPIO_NUM_18
#define LEFT_DIR_GPIO       GPIO_NUM_19
#define RIGHT_PWM_GPIO      GPIO_NUM_16
#define RIGHT_DIR_GPIO      GPIO_NUM_17

// ---- Robot / Encoder / PID Constants ---------------------------------------
#define ENCODER_TICKS_PER_REV   2048.0f
#define RAD_PER_TICK            ((2.0f * (float)M_PI) / ENCODER_TICKS_PER_REV)
#define PID_LOOP_HZ             200
#define PID_DT_SEC              (1.0f / (float)PID_LOOP_HZ)
#define CAN_TX_HZ               100
#define CAN_CMD_TIMEOUT_US      150000LL  // 150 ms watchdog timeout
#define WDT_TIMEOUT_MS          500

#define PID_KP                  0.12f
#define PID_KI                  0.80f
#define PID_KD                  0.002f
#define PWM_MAX_DUTY            1023

// ---- Shared State (protected by spinlock) ----------------------------------
static portMUX_TYPE g_state_mux = portMUX_INITIALIZER_UNLOCKED;

static float g_target_left_rad_s = 0.0f;
static float g_target_right_rad_s = 0.0f;
static uint8_t g_cmd_flags = 0;
static int64_t g_last_cmd_us = 0;

static float g_meas_left_rad_s = 0.0f;
static float g_meas_right_rad_s = 0.0f;
static float g_pos_left_rad = 0.0f;
static float g_pos_right_rad = 0.0f;
static mcu_state_t g_mcu_state = MCU_STATE_IDLE;

typedef struct {
    float integral;
    float prev_err;
} pid_state_t;

static pcnt_unit_handle_t g_left_pcnt = NULL;
static pcnt_unit_handle_t g_right_pcnt = NULL;

static float clampf(float v, float lo, float hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static pcnt_unit_handle_t init_quad_encoder(gpio_num_t gpio_a, gpio_num_t gpio_b)
{
    pcnt_unit_config_t unit_cfg = {
        .high_limit = 32767,
        .low_limit = -32768,
    };
    pcnt_unit_handle_t unit = NULL;
    ESP_ERROR_CHECK(pcnt_new_unit(&unit_cfg, &unit));

    pcnt_glitch_filter_config_t filter_cfg = { .max_glitch_ns = 1000 };
    ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(unit, &filter_cfg));

    pcnt_chan_config_t chan_a_cfg = { .edge_gpio_num = gpio_a, .level_gpio_num = gpio_b };
    pcnt_channel_handle_t chan_a = NULL;
    ESP_ERROR_CHECK(pcnt_new_channel(unit, &chan_a_cfg, &chan_a));
    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(chan_a, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(chan_a, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE));

    pcnt_chan_config_t chan_b_cfg = { .edge_gpio_num = gpio_b, .level_gpio_num = gpio_a };
    pcnt_channel_handle_t chan_b = NULL;
    ESP_ERROR_CHECK(pcnt_new_channel(unit, &chan_b_cfg, &chan_b));
    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(chan_b, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(chan_b, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE));

    ESP_ERROR_CHECK(pcnt_unit_enable(unit));
    ESP_ERROR_CHECK(pcnt_unit_clear_count(unit));
    ESP_ERROR_CHECK(pcnt_unit_start(unit));
    return unit;
}

static void init_motors(void)
{
    gpio_config_t dir_cfg = {
        .pin_bit_mask = (1ULL << LEFT_DIR_GPIO) | (1ULL << RIGHT_DIR_GPIO),
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&dir_cfg));

    ledc_timer_config_t timer_cfg = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = 20000,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer_cfg));

    ledc_channel_config_t ch_left = {
        .gpio_num = LEFT_PWM_GPIO,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0,
        .timer_sel = LEDC_TIMER_0,
        .duty = 0,
    };
    ledc_channel_config_t ch_right = {
        .gpio_num = RIGHT_PWM_GPIO,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_1,
        .timer_sel = LEDC_TIMER_0,
        .duty = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ch_left));
    ESP_ERROR_CHECK(ledc_channel_config(&ch_right));
}

static void set_motor_output(ledc_channel_t ch, gpio_num_t dir_gpio, float norm_cmd)
{
    norm_cmd = clampf(norm_cmd, -1.0f, 1.0f);
    gpio_set_level(dir_gpio, norm_cmd >= 0.0f ? 1 : 0);
    uint32_t duty = (uint32_t)(fabsf(norm_cmd) * (float)PWM_MAX_DUTY);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, ch, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, ch);
}

static float pid_step(pid_state_t *pid, float target, float meas, float dt)
{
    float err = target - meas;
    pid->integral = clampf(pid->integral + err * dt, -2.0f, 2.0f);
    float deriv = (err - pid->prev_err) / dt;
    pid->prev_err = err;
    return clampf(PID_KP * err + PID_KI * pid->integral + PID_KD * deriv, -1.0f, 1.0f);
}

static void pid_control_task(void *arg)
{
    (void)arg;
    ESP_ERROR_CHECK(esp_task_wdt_add(NULL));

    pid_state_t pid_left = {0};
    pid_state_t pid_right = {0};
    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period_ticks = pdMS_TO_TICKS(1000 / PID_LOOP_HZ);

    while (1) {
        vTaskDelayUntil(&last_wake, period_ticks);
        esp_task_wdt_reset();

        int left_cnt = 0;
        int right_cnt = 0;
        pcnt_unit_get_count(g_left_pcnt, &left_cnt);
        pcnt_unit_clear_count(g_left_pcnt);
        pcnt_unit_get_count(g_right_pcnt, &right_cnt);
        pcnt_unit_clear_count(g_right_pcnt);

        float d_left = (float)left_cnt * RAD_PER_TICK;
        float d_right = (float)right_cnt * RAD_PER_TICK;
        float meas_left = d_left / PID_DT_SEC;
        float meas_right = d_right / PID_DT_SEC;

        float tgt_left, tgt_right;
        uint8_t flags;
        int64_t last_cmd;
        portENTER_CRITICAL(&g_state_mux);
        tgt_left = g_target_left_rad_s;
        tgt_right = g_target_right_rad_s;
        flags = g_cmd_flags;
        last_cmd = g_last_cmd_us;
        portEXIT_CRITICAL(&g_state_mux);

        int64_t now_us = esp_timer_get_time();
        mcu_state_t state = MCU_STATE_ACTIVE;
        float out_left = 0.0f;
        float out_right = 0.0f;

        if (flags & CMD_FLAG_ESTOP) {
            state = MCU_STATE_ESTOP;
            pid_left.integral = 0.0f;
            pid_right.integral = 0.0f;
        } else if ((now_us - last_cmd) > CAN_CMD_TIMEOUT_US) {
            state = MCU_STATE_FAULT_CAN_TIMEOUT;
            pid_left.integral = 0.0f;
            pid_right.integral = 0.0f;
        } else if (!(flags & CMD_FLAG_ENABLE)) {
            state = MCU_STATE_IDLE;
            pid_left.integral = 0.0f;
            pid_right.integral = 0.0f;
        } else {
            out_left = pid_step(&pid_left, tgt_left, meas_left, PID_DT_SEC);
            out_right = pid_step(&pid_right, tgt_right, meas_right, PID_DT_SEC);
        }

        set_motor_output(LEDC_CHANNEL_0, LEFT_DIR_GPIO, out_left);
        set_motor_output(LEDC_CHANNEL_1, RIGHT_DIR_GPIO, out_right);

        portENTER_CRITICAL(&g_state_mux);
        g_meas_left_rad_s = meas_left;
        g_meas_right_rad_s = meas_right;
        g_pos_left_rad += d_left;
        g_pos_right_rad += d_right;
        g_mcu_state = state;
        portEXIT_CRITICAL(&g_state_mux);
    }
}

static void can_comm_task(void *arg)
{
    (void)arg;
    ESP_ERROR_CHECK(esp_task_wdt_add(NULL));

    uint8_t hb_seq = 0;
    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period_ticks = pdMS_TO_TICKS(1000 / CAN_TX_HZ);

    while (1) {
        vTaskDelayUntil(&last_wake, period_ticks);
        esp_task_wdt_reset();

        // Drain RX queue
        twai_message_t rx_msg;
        while (twai_receive(&rx_msg, 0) == ESP_OK) {
            if (!rx_msg.extd && rx_msg.identifier == CAN_ID_CMD_WHEEL_VEL && rx_msg.data_length_code >= 8) {
                cmd_wheel_vel_t cmd;
                decode_cmd_wheel_vel(rx_msg.data, &cmd);
                portENTER_CRITICAL(&g_state_mux);
                g_target_left_rad_s = (float)cmd.left_vel_mrad_s / 1000.0f;
                g_target_right_rad_s = (float)cmd.right_vel_mrad_s / 1000.0f;
                g_cmd_flags = cmd.flags;
                g_last_cmd_us = esp_timer_get_time();
                portEXIT_CRITICAL(&g_state_mux);
            }
        }

        float meas_l, meas_r, pos_l, pos_r;
        mcu_state_t state;
        portENTER_CRITICAL(&g_state_mux);
        meas_l = g_meas_left_rad_s;
        meas_r = g_meas_right_rad_s;
        pos_l = g_pos_left_rad;
        pos_r = g_pos_right_rad;
        state = g_mcu_state;
        portEXIT_CRITICAL(&g_state_mux);

        twai_message_t tx_fb = {
            .identifier = CAN_ID_FB_WHEEL_VEL_STATUS,
            .data_length_code = 8,
        };
        encode_fb_wheel_vel_status(
            (int16_t)lroundf(meas_l * 1000.0f),
            (int16_t)lroundf(meas_r * 1000.0f),
            (uint8_t)state,
            0,
            hb_seq++,
            10,
            tx_fb.data);
        twai_transmit(&tx_fb, 0);

        twai_message_t tx_pos = {
            .identifier = CAN_ID_FB_WHEEL_POS,
            .data_length_code = 8,
        };
        encode_fb_wheel_pos(
            (int32_t)lroundf(pos_l * 1000.0f),
            (int32_t)lroundf(pos_r * 1000.0f),
            tx_pos.data);
        twai_transmit(&tx_pos, 0);
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "Starting ESP32 AMR MCU (FreeRTOS + TWAI + PCNT + WDT)");

    esp_task_wdt_config_t wdt_cfg = {
        .timeout_ms = WDT_TIMEOUT_MS,
        .idle_core_mask = 0,
        .trigger_panic = true,
    };
    esp_task_wdt_reconfigure(&wdt_cfg);

    g_left_pcnt = init_quad_encoder(LEFT_ENC_A_GPIO, LEFT_ENC_B_GPIO);
    g_right_pcnt = init_quad_encoder(RIGHT_ENC_A_GPIO, RIGHT_ENC_B_GPIO);
    init_motors();

    twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(TWAI_TX_GPIO, TWAI_RX_GPIO, TWAI_MODE_NORMAL);
    twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
    twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();
    ESP_ERROR_CHECK(twai_driver_install(&g_config, &t_config, &f_config));
    ESP_ERROR_CHECK(twai_start());

    g_last_cmd_us = esp_timer_get_time();

    xTaskCreatePinnedToCore(pid_control_task, "pid_200hz", 4096, NULL, 10, NULL, 1);
    xTaskCreatePinnedToCore(can_comm_task, "can_100hz", 4096, NULL, 8, NULL, 0);
}
