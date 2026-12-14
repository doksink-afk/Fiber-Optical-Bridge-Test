#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <stdlib.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "driver/rmt_tx.h"
#include "driver/rmt_rx.h"
#include "driver/rmt_encoder.h"
#include "esp_timer.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_rom_sys.h"
#include "sdkconfig.h"

#define TAG "FIBER_AUTO_TEST"
#define UART_PORT UART_NUM_1
#define UART_RX_BUFFER_SIZE 4096
#define RX_BUFFER_SIZE 256

#define FRAME_SIZE 24
#define FRAME_MAGIC_0 0xA5
#define FRAME_MAGIC_1 0x5A
#define FRAME_VERSION 2
#define FRAME_TYPE_CONTROL 1
#define FRAME_TYPE_PULSE_BLOCK 2
#define FRAME_TYPE_END 3

#define PIN_STEP_OUT GPIO_NUM_1
#define PIN_DIR_OUT  GPIO_NUM_2
#define PIN_EN_OUT   GPIO_NUM_4
#define PIN_STEP_IN  GPIO_NUM_7
#define PIN_DIR_IN   GPIO_NUM_8
#define PIN_EN_IN    GPIO_NUM_9

#define STAGE_COUNT 7
#define STAGE_DURATION_S 12
#define MAX_PULSES_PER_BLOCK 250
#define RMT_QUEUE_DEPTH 4
#define RX_PACKET_QUEUE_LENGTH 32
#define RMT_RESOLUTION_HZ 1000000U
#define RMT_RX_BUFFER_SYMBOLS 1024U
#define RMT_RX_IDLE_NS 30000000U
#define RMT_RX_VALID_MAX_US 20000U
#define STAGE_GAP_MS 300U

#if CONFIG_FIBER_NODE_ID == 1
static const uint32_t test_frequencies[STAGE_COUNT] = {
    50, 100, 250, 500, 1000, 2000, 5000
};
static const char *test_stage_names[STAGE_COUNT] = {
    "50Hz", "100Hz", "250Hz", "500Hz", "1kHz", "2kHz", "5kHz"
};
static const uint8_t tx_node_id = 1;
#endif
#if CONFIG_FIBER_NODE_ID == 2
static uint8_t rx_buffer[RX_BUFFER_SIZE];
static size_t rx_used;
static volatile uint32_t rx_valid;
static volatile uint32_t rx_bad_crc;
static volatile uint32_t rx_bad_frame;
static volatile uint32_t rx_seq_gaps;
static volatile uint32_t rx_queue_overflow;
static volatile uint32_t rx_last_seq;
static bool rx_have_seq;
#endif

#if CONFIG_FIBER_NODE_ID == 2

typedef struct {
    uint8_t type;
    uint8_t stage;
    uint8_t dir;
    uint8_t en;
    uint32_t seq;
    uint16_t high_us;
    uint16_t low_us;
    uint16_t pulse_count;
} rx_packet_t;

static QueueHandle_t packet_queue;
static rmt_channel_handle_t step_rmt_channel;
static rmt_encoder_handle_t copy_encoder;
static TaskHandle_t rmt_task_handle;
static TaskHandle_t rmt_rx_task_handle;
static rmt_channel_handle_t step_rmt_rx_channel;
static volatile bool measurement_active;
static volatile uint32_t rmt_rx_symbol_errors;
static DRAM_ATTR rmt_symbol_word_t rx_capture_symbols[RMT_RX_BUFFER_SYMBOLS] __attribute__((aligned(16)));
static uint32_t expected_stage_pulses;
static uint32_t measured_total_pulses;
static uint32_t dir_mismatch_count;
static uint32_t en_mismatch_count;
static uint32_t rmt_submit_errors;
static uint32_t step_mismatch_count;
static uint32_t timing_fail_count;
static uint32_t active_stage = UINT32_MAX;
static uint32_t active_period_us;

static DRAM_ATTR rmt_symbol_word_t rmt_symbols[RMT_QUEUE_DEPTH][MAX_PULSES_PER_BLOCK]
    __attribute__((aligned(4)));

static portMUX_TYPE metrics_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile uint32_t measured_stage_pulses;
static volatile uint32_t expected_period_us;
static volatile uint32_t period_min_us;
static volatile uint32_t period_max_us;
static volatile uint32_t period_max_jitter_us;
static volatile uint64_t period_sum_us;
static volatile uint32_t period_samples;

#endif

static uint16_t crc16_ccitt(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (int bit = 0; bit < 8; ++bit) {
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

#if CONFIG_FIBER_NODE_ID == 1
static void put_u16_le(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

static void put_u32_le(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
    p[3] = (uint8_t)(v >> 24);
}
#else
static uint16_t get_u16_le(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static uint32_t get_u32_le(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
#endif

#if CONFIG_FIBER_NODE_ID == 1
static void make_frame(uint8_t frame[FRAME_SIZE], uint8_t type, uint8_t stage,
                       uint8_t dir, uint8_t en, uint32_t seq,
                       uint16_t high_us, uint16_t low_us, uint16_t pulse_count)
{
    memset(frame, 0, FRAME_SIZE);
    frame[0] = FRAME_MAGIC_0;
    frame[1] = FRAME_MAGIC_1;
    frame[2] = FRAME_VERSION;
    frame[3] = type;
    frame[4] = tx_node_id;
    frame[5] = stage;
    frame[6] = dir;
    frame[7] = en;
    put_u32_le(&frame[8], seq);
    put_u16_le(&frame[12], high_us);
    put_u16_le(&frame[14], low_us);
    put_u16_le(&frame[16], pulse_count);
    uint16_t crc = crc16_ccitt(frame, 22);
    put_u16_le(&frame[22], crc);
}

static TaskHandle_t source_task_handle;
static esp_timer_handle_t source_wait_timer;

static void source_timer_callback(void *arg)
{
    (void)arg;
    if (source_task_handle) {
        xTaskNotifyGive(source_task_handle);
    }
}

static void wait_until_us(int64_t deadline_us)
{
    int64_t remaining = deadline_us - esp_timer_get_time();
    if (remaining <= 0) return;
    ESP_ERROR_CHECK(esp_timer_start_once(source_wait_timer, remaining));
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
}

static void send_frame(uint8_t type, uint8_t stage, uint8_t dir, uint8_t en,
                       uint32_t seq, uint16_t high_us, uint16_t low_us,
                       uint16_t pulse_count)
{
    uint8_t frame[FRAME_SIZE];
    make_frame(frame, type, stage, dir, en, seq, high_us, low_us, pulse_count);
    int written = uart_write_bytes(UART_PORT, (const char *)frame, FRAME_SIZE);
    if (written != FRAME_SIZE) {
        ESP_LOGE(TAG, "UART TX short write: %d/%d", written, FRAME_SIZE);
    }
}

static void source_test_task(void *arg)
{
    (void)arg;
    source_task_handle = xTaskGetCurrentTaskHandle();

    const esp_timer_create_args_t timer_args = {
        .callback = source_timer_callback,
        .arg = NULL,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "src_wait"
    };
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &source_wait_timer));

    uint32_t seq = 0;
    ESP_LOGI(TAG, "ROLE=SOURCE; optical block-stream test; stages=%u; duration=%us each",
             STAGE_COUNT, STAGE_DURATION_S);

    for (uint8_t stage = 0; stage < STAGE_COUNT; ++stage) {
        const uint32_t frequency = test_frequencies[stage];
        const uint16_t half_period_us = (uint16_t)(500000U / frequency);
        const uint16_t pulses_per_block = (uint16_t)(frequency / 20U);
        const uint32_t block_period_us = (uint32_t)pulses_per_block * 1000000U / frequency;
        const uint32_t total_pulses = frequency * STAGE_DURATION_S;
        const uint32_t block_count = total_pulses / pulses_per_block;
        const uint8_t dir = stage & 1U;
        const uint8_t en = (stage & 1U) ? 0U : 1U; // ENN active LOW; no driver attached

        ESP_LOGI(TAG, "STAGE_START %u/%u %s pulses=%lu block=%u period=%luus DIR=%u ENN=%u",
                 (unsigned)(stage + 1), STAGE_COUNT, test_stage_names[stage],
                 (unsigned long)total_pulses, (unsigned)pulses_per_block,
                 (unsigned long)block_period_us, (unsigned)dir, (unsigned)en);

        send_frame(FRAME_TYPE_CONTROL, stage, dir, en, seq++,
                   half_period_us, half_period_us, 0);

        int64_t stage_start_us = esp_timer_get_time();
        for (uint32_t block = 0; block < block_count; ++block) {
            // Four blocks are sent ahead to keep the receiver's RMT queue filled.
            if (block >= RMT_QUEUE_DEPTH) {
                int64_t deadline = stage_start_us + (int64_t)(block - (RMT_QUEUE_DEPTH - 1U)) * block_period_us;
                wait_until_us(deadline);
            }
            send_frame(FRAME_TYPE_PULSE_BLOCK, stage, dir, en, seq++,
                       half_period_us, half_period_us, pulses_per_block);
        }
        // Leave a 60 ms quiet interval. RMT RX uses a 30 ms idle threshold
        // to close the capture transaction and re-arm before the next stage.
        vTaskDelay(pdMS_TO_TICKS(STAGE_GAP_MS));
    }

    send_frame(FRAME_TYPE_END, 0, 0, 1, seq++, 0, 0, 0);
    ESP_LOGI(TAG, "SOURCE_STREAM_SENT frames=%lu; test waveform stream complete", (unsigned long)seq);
    vTaskDelete(NULL);
}

#else // CONFIG_FIBER_NODE_ID == 2

static void reset_stage_metrics(uint32_t period_us)
{
    portENTER_CRITICAL(&metrics_mux);
    measured_stage_pulses = 0;
    expected_period_us = period_us;
    period_min_us = 0;
    period_max_us = 0;
    period_max_jitter_us = 0;
    period_sum_us = 0;
    period_samples = 0;
    portEXIT_CRITICAL(&metrics_mux);
}

static void log_stage_result(void)
{
    esp_rom_delay_us(250);
    uint32_t measured, min_us, max_us, jitter_us, samples;
    uint64_t sum_us;
    portENTER_CRITICAL(&metrics_mux);
    measured = measured_stage_pulses;
    min_us = period_min_us;
    max_us = period_max_us;
    jitter_us = period_max_jitter_us;
    samples = period_samples;
    sum_us = period_sum_us;
    portEXIT_CRITICAL(&metrics_mux);

    const uint32_t mismatch = (expected_stage_pulses > measured)
        ? expected_stage_pulses - measured : measured - expected_stage_pulses;
    const uint32_t avg_us = samples ? (uint32_t)(sum_us / samples) : 0;
    const uint32_t jitter_limit_us = (active_period_us / 10U) > 5U ? (active_period_us / 10U) : 5U;
    const bool timing_ok = (samples > 0 && jitter_us <= jitter_limit_us);
    if (mismatch != 0) step_mismatch_count++;
    if (!timing_ok) timing_fail_count++;
    const bool pass = (mismatch == 0 && timing_ok && rx_bad_crc == 0 && rx_bad_frame == 0 &&
                       rx_seq_gaps == 0 && rx_queue_overflow == 0 &&
                       dir_mismatch_count == 0 && en_mismatch_count == 0 &&
                       rmt_submit_errors == 0 && rmt_rx_symbol_errors == 0);

    ESP_LOGI(TAG,
        "STAGE_RESULT stage=%lu freq=%luHz EXPECT=%lu MEASURED=%lu STEP_DIFF=%lu "
        "PERIOD_TARGET=%luus PERIOD_AVG=%luus PERIOD_MIN=%luus PERIOD_MAX=%luus "
        "JITTER_MAX=%luus JITTER_LIMIT=%luus DIR_ERR=%lu ENN_ERR=%lu RX_OK=%lu CRC_ERR=%lu FRAME_ERR=%lu "
        "SEQ_GAPS=%lu Q_OVF=%lu RMT_ERR=%lu RMT_SYMBOL_ERR=%lu RESULT=%s",
        (unsigned long)(active_stage + 1U),
        (unsigned long)(active_period_us ? 1000000U / active_period_us : 0),
        (unsigned long)expected_stage_pulses, (unsigned long)measured,
        (unsigned long)mismatch, (unsigned long)active_period_us,
        (unsigned long)avg_us, (unsigned long)min_us, (unsigned long)max_us,
        (unsigned long)jitter_us, (unsigned long)jitter_limit_us,
        (unsigned long)dir_mismatch_count, (unsigned long)en_mismatch_count, (unsigned long)rx_valid,
        (unsigned long)rx_bad_crc, (unsigned long)rx_bad_frame,
        (unsigned long)rx_seq_gaps, (unsigned long)rx_queue_overflow,
        (unsigned long)rmt_submit_errors, (unsigned long)rmt_rx_symbol_errors,
        pass ? "PASS" : "FAIL");
}

static bool IRAM_ATTR rmt_tx_done_callback(rmt_channel_handle_t channel,
                                           const rmt_tx_done_event_data_t *event_data,
                                           void *user_ctx)
{
    (void)channel;
    (void)event_data;
    (void)user_ctx;
    BaseType_t high_task_wakeup = pdFALSE;
    if (rmt_task_handle) {
        vTaskNotifyGiveFromISR(rmt_task_handle, &high_task_wakeup);
    }
    return high_task_wakeup == pdTRUE;
}

static bool IRAM_ATTR rmt_rx_done_callback(rmt_channel_handle_t channel,
                                           const rmt_rx_done_event_data_t *event_data,
                                           void *user_ctx)
{
    (void)channel;
    (void)user_ctx;
    BaseType_t high_task_wakeup = pdFALSE;

    portENTER_CRITICAL_ISR(&metrics_mux);
    for (size_t i = 0; i < event_data->num_symbols; ++i) {
        const rmt_symbol_word_t *sym = &event_data->received_symbols[i];
        const uint32_t high_us = sym->duration0;
        const uint32_t low_us = sym->duration1;

        // One transmitted RMT symbol is one STEP high+low period.
        // Long idle terminators are intentionally excluded.
        if (sym->level0 != 1 || sym->level1 != 0 ||
            high_us == 0 || low_us == 0 ||
            high_us > RMT_RX_VALID_MAX_US || low_us > RMT_RX_VALID_MAX_US) {
            if (measurement_active && high_us <= RMT_RX_VALID_MAX_US &&
                low_us <= RMT_RX_VALID_MAX_US) {
                rmt_rx_symbol_errors++;
            }
            continue;
        }

        if (measurement_active) {
            const uint32_t period = high_us + low_us;
            measured_stage_pulses++;
            measured_total_pulses++;
            if (period_min_us == 0 || period < period_min_us) period_min_us = period;
            if (period > period_max_us) period_max_us = period;
            const uint32_t target = expected_period_us;
            const uint32_t jitter = (period > target) ? (period - target) : (target - period);
            if (jitter > period_max_jitter_us) period_max_jitter_us = jitter;
            period_sum_us += period;
            period_samples++;
        }
    }
    portEXIT_CRITICAL_ISR(&metrics_mux);

    if (event_data->flags.is_last && rmt_rx_task_handle) {
        vTaskNotifyGiveFromISR(rmt_rx_task_handle, &high_task_wakeup);
    }
    return high_task_wakeup == pdTRUE;
}

static void rmt_rx_rearm_task(void *arg)
{
    (void)arg;
    const rmt_receive_config_t rx_config = {
        .signal_range_min_ns = 1000,
        .signal_range_max_ns = RMT_RX_IDLE_NS,
        .flags = {
            .en_partial_rx = true,
        },
    };

    while (1) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        esp_err_t err;
        do {
            err = rmt_receive(step_rmt_rx_channel, rx_capture_symbols,
                              sizeof(rx_capture_symbols), &rx_config);
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "RMT RX re-arm failed: %s", esp_err_to_name(err));
                vTaskDelay(pdMS_TO_TICKS(10));
            }
        } while (err != ESP_OK);
    }
}

static void wait_for_rmt_completions(uint32_t *outstanding, uint32_t *head, uint32_t wanted)
{
    while (*outstanding > wanted) {
        uint32_t completed = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (completed > *outstanding) completed = *outstanding;
        *outstanding -= completed;
        *head = (*head + completed) % RMT_QUEUE_DEPTH;
    }
}

static void configure_receiver_gpio(void)
{
    const gpio_config_t outputs = {
        .pin_bit_mask = (1ULL << PIN_STEP_OUT) | (1ULL << PIN_DIR_OUT) | (1ULL << PIN_EN_OUT),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&outputs));
    gpio_set_level(PIN_STEP_OUT, 0);
    gpio_set_level(PIN_DIR_OUT, 0);
    gpio_set_level(PIN_EN_OUT, 1); // ENN HIGH = disabled

    const gpio_config_t inputs = {
        .pin_bit_mask = (1ULL << PIN_STEP_IN) | (1ULL << PIN_DIR_IN) | (1ULL << PIN_EN_IN),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&inputs));
}

static void configure_rmt(void)
{
    const rmt_tx_channel_config_t tx_config = {
        .gpio_num = PIN_STEP_OUT,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = RMT_RESOLUTION_HZ,
        .mem_block_symbols = 256,
        .trans_queue_depth = RMT_QUEUE_DEPTH,
        .flags.with_dma = true,
    };
    ESP_ERROR_CHECK(rmt_new_tx_channel(&tx_config, &step_rmt_channel));

    const rmt_copy_encoder_config_t encoder_config = {};
    ESP_ERROR_CHECK(rmt_new_copy_encoder(&encoder_config, &copy_encoder));

    const rmt_tx_event_callbacks_t callbacks = {
        .on_trans_done = rmt_tx_done_callback,
    };
    ESP_ERROR_CHECK(rmt_tx_register_event_callbacks(step_rmt_channel, &callbacks, NULL));
    ESP_ERROR_CHECK(rmt_enable(step_rmt_channel));

    // ESP32-S3 RMT RX DMA channel captures STEP timing in hardware.
    const rmt_rx_channel_config_t rx_config = {
        .gpio_num = PIN_STEP_IN,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = RMT_RESOLUTION_HZ,
        .mem_block_symbols = RMT_RX_BUFFER_SYMBOLS,
        .flags.with_dma = true,
    };
    ESP_ERROR_CHECK(rmt_new_rx_channel(&rx_config, &step_rmt_rx_channel));
    const rmt_rx_event_callbacks_t rx_callbacks = {
        .on_recv_done = rmt_rx_done_callback,
    };
    ESP_ERROR_CHECK(rmt_rx_register_event_callbacks(step_rmt_rx_channel, &rx_callbacks, NULL));
    ESP_ERROR_CHECK(rmt_enable(step_rmt_rx_channel));
}

static void rmt_output_task(void *arg)
{
    (void)arg;
    uint32_t outstanding = 0;
    uint32_t head = 0;
    bool stage_active = false;
    rmt_transmit_config_t tx_config = {.loop_count = 0};

    while (1) {
        rx_packet_t packet;
        if (xQueueReceive(packet_queue, &packet, portMAX_DELAY) != pdTRUE) continue;

        if (packet.type == FRAME_TYPE_CONTROL) {
            wait_for_rmt_completions(&outstanding, &head, 0);
            if (stage_active) {
                portENTER_CRITICAL(&metrics_mux);
                measurement_active = false;
                portEXIT_CRITICAL(&metrics_mux);
                log_stage_result();
            }

            active_stage = packet.stage;
            active_period_us = (uint32_t)packet.high_us + packet.low_us;
            expected_stage_pulses = 0;
            reset_stage_metrics(active_period_us);
            portENTER_CRITICAL(&metrics_mux);
            measurement_active = true;
            portEXIT_CRITICAL(&metrics_mux);

            gpio_set_level(PIN_DIR_OUT, packet.dir);
            gpio_set_level(PIN_EN_OUT, packet.en);
            esp_rom_delay_us(50);
            if (gpio_get_level(PIN_DIR_IN) != packet.dir) dir_mismatch_count++;
            if (gpio_get_level(PIN_EN_IN) != packet.en) en_mismatch_count++;

            stage_active = true;
            ESP_LOGI(TAG, "STAGE_BEGIN stage=%u freq=%luHz period=%luus DIR=%u ENN=%u",
                     (unsigned)packet.stage,
                     (unsigned long)(1000000U / active_period_us),
                     (unsigned long)active_period_us,
                     (unsigned)packet.dir, (unsigned)packet.en);
            continue;
        }

        if (packet.type == FRAME_TYPE_PULSE_BLOCK) {
            if (!stage_active || packet.stage != active_stage ||
                packet.pulse_count == 0 || packet.pulse_count > MAX_PULSES_PER_BLOCK ||
                packet.high_us == 0 || packet.low_us == 0) {
                rx_bad_frame++;
                continue;
            }

            if (outstanding == RMT_QUEUE_DEPTH) {
                wait_for_rmt_completions(&outstanding, &head, RMT_QUEUE_DEPTH - 1U);
            }

            const uint32_t slot = (head + outstanding) % RMT_QUEUE_DEPTH;
            for (uint16_t i = 0; i < packet.pulse_count; ++i) {
                rmt_symbols[slot][i].level0 = 1;
                rmt_symbols[slot][i].duration0 = packet.high_us;
                rmt_symbols[slot][i].level1 = 0;
                rmt_symbols[slot][i].duration1 = packet.low_us;
            }

            esp_err_t err = rmt_transmit(step_rmt_channel, copy_encoder,
                                        rmt_symbols[slot],
                                        packet.pulse_count * sizeof(rmt_symbol_word_t),
                                        &tx_config);
            if (err != ESP_OK) {
                rmt_submit_errors++;
                ESP_LOGE(TAG, "RMT submit failed: %s", esp_err_to_name(err));
            } else {
                outstanding++;
                expected_stage_pulses += packet.pulse_count;
            }
            continue;
        }

        if (packet.type == FRAME_TYPE_END) {
            wait_for_rmt_completions(&outstanding, &head, 0);
            if (stage_active) {
                portENTER_CRITICAL(&metrics_mux);
                measurement_active = false;
                portEXIT_CRITICAL(&metrics_mux);
                log_stage_result();
            }
            gpio_set_level(PIN_STEP_OUT, 0);
            gpio_set_level(PIN_EN_OUT, 1);
            ESP_LOGI(TAG,
                "TEST_FINAL RX_OK=%lu CRC_ERR=%lu FRAME_ERR=%lu SEQ_GAPS=%lu Q_OVF=%lu "
                "STEP_TOTAL=%lu STEP_FAILS=%lu TIMING_FAILS=%lu DIR_ERR=%lu ENN_ERR=%lu RMT_ERR=%lu RMT_SYMBOL_ERR=%lu RESULT=%s",
                (unsigned long)rx_valid, (unsigned long)rx_bad_crc,
                (unsigned long)rx_bad_frame, (unsigned long)rx_seq_gaps,
                (unsigned long)rx_queue_overflow, (unsigned long)measured_total_pulses,
                (unsigned long)step_mismatch_count, (unsigned long)timing_fail_count,
                (unsigned long)dir_mismatch_count, (unsigned long)en_mismatch_count,
                (unsigned long)rmt_submit_errors, (unsigned long)rmt_rx_symbol_errors,
                (rx_bad_crc == 0 && rx_bad_frame == 0 && rx_seq_gaps == 0 &&
                 rx_queue_overflow == 0 && dir_mismatch_count == 0 &&
                 en_mismatch_count == 0 && rmt_submit_errors == 0 &&
                 rmt_rx_symbol_errors == 0 && step_mismatch_count == 0 &&
                 timing_fail_count == 0) ? "PASS" : "FAIL");
            vTaskDelete(NULL);
        }
    }
}

static void handle_rx_frame(const uint8_t *frame)
{
    if (frame[2] != FRAME_VERSION || frame[4] != 1 ||
        frame[3] < FRAME_TYPE_CONTROL || frame[3] > FRAME_TYPE_END) {
        rx_bad_frame++;
        return;
    }

    const uint16_t received_crc = get_u16_le(&frame[22]);
    if (received_crc != crc16_ccitt(frame, 22)) {
        rx_bad_crc++;
        return;
    }

    rx_packet_t packet = {
        .type = frame[3],
        .stage = frame[5],
        .dir = frame[6],
        .en = frame[7],
        .seq = get_u32_le(&frame[8]),
        .high_us = get_u16_le(&frame[12]),
        .low_us = get_u16_le(&frame[14]),
        .pulse_count = get_u16_le(&frame[16]),
    };

    if (packet.dir > 1 || packet.en > 1 ||
        (packet.type != FRAME_TYPE_END && packet.stage >= STAGE_COUNT) ||
        (packet.type == FRAME_TYPE_CONTROL && (packet.high_us == 0 || packet.low_us == 0)) ||
        (packet.type == FRAME_TYPE_PULSE_BLOCK &&
         (packet.high_us == 0 || packet.low_us == 0 || packet.pulse_count == 0 ||
          packet.pulse_count > MAX_PULSES_PER_BLOCK))) {
        rx_bad_frame++;
        return;
    }

    if (rx_have_seq) {
        const uint32_t delta = packet.seq - rx_last_seq;
        if (delta > 1U && delta < 0x80000000U) rx_seq_gaps += delta - 1U;
        else if (delta == 0U) rx_bad_frame++;
    }
    rx_last_seq = packet.seq;
    rx_have_seq = true;

    if (xQueueSend(packet_queue, &packet, pdMS_TO_TICKS(100)) != pdTRUE) {
        rx_queue_overflow++;
        return;
    }
    rx_valid++;
}

static void parse_rx_bytes(const uint8_t *data, size_t len)
{
    for (size_t i = 0; i < len; ++i) {
        if (rx_used >= RX_BUFFER_SIZE) {
            rx_used = 0;
            rx_bad_frame++;
        }
        rx_buffer[rx_used++] = data[i];

        while (rx_used >= 2 &&
               !(rx_buffer[0] == FRAME_MAGIC_0 && rx_buffer[1] == FRAME_MAGIC_1)) {
            memmove(rx_buffer, rx_buffer + 1, --rx_used);
        }

        if (rx_used >= FRAME_SIZE) {
            handle_rx_frame(rx_buffer);
            const size_t remain = rx_used - FRAME_SIZE;
            memmove(rx_buffer, rx_buffer + FRAME_SIZE, remain);
            rx_used = remain;
        }
    }
}

static void uart_rx_task(void *arg)
{
    (void)arg;
    uint8_t data[256];
    while (1) {
        int n = uart_read_bytes(UART_PORT, data, sizeof(data), pdMS_TO_TICKS(20));
        if (n > 0) parse_rx_bytes(data, (size_t)n);
    }
}

#endif

void app_main(void)
{
    ESP_LOGI(TAG, "Fiber optical automatic STEP timing test v1.1 (RMT RX hardware capture)");
    ESP_LOGI(TAG, "Node ID=%d UART1 TX=GPIO%d RX=GPIO%d baud=%d",
             CONFIG_FIBER_NODE_ID, CONFIG_FIBER_UART_TX_GPIO,
             CONFIG_FIBER_UART_RX_GPIO, CONFIG_FIBER_UART_BAUD);

    const uart_config_t uart_config = {
        .baud_rate = CONFIG_FIBER_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(UART_PORT, UART_RX_BUFFER_SIZE, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(UART_PORT, &uart_config));
    ESP_ERROR_CHECK(uart_set_pin(UART_PORT,
                                 CONFIG_FIBER_UART_TX_GPIO,
                                 CONFIG_FIBER_UART_RX_GPIO,
                                 UART_PIN_NO_CHANGE,
                                 UART_PIN_NO_CHANGE));

#if CONFIG_FIBER_NODE_ID == 1
    ESP_LOGI(TAG, "ROLE=SOURCE. No STEP/DIR/ENN loopback wires needed on ID=1.");
    xTaskCreate(source_test_task, "fiber_source", 4096, NULL, 10, NULL);
#else
    ESP_LOGI(TAG, "ROLE=RMT_RECEIVER. Hardware RMT RX on GPIO7; loopbacks GPIO1->7, GPIO2->8, GPIO4->9");
    configure_receiver_gpio();
    configure_rmt();
    packet_queue = xQueueCreate(RX_PACKET_QUEUE_LENGTH, sizeof(rx_packet_t));
    if (!packet_queue) {
        ESP_LOGE(TAG, "Cannot create RX packet queue");
        return;
    }
    if (xTaskCreate(rmt_output_task, "rmt_output", 4096, NULL, 11, &rmt_task_handle) != pdPASS) {
        ESP_LOGE(TAG, "Cannot create RMT output task");
        return;
    }
    if (xTaskCreate(rmt_rx_rearm_task, "rmt_rx_rearm", 3072, NULL, 10, &rmt_rx_task_handle) != pdPASS) {
        ESP_LOGE(TAG, "Cannot create RMT RX re-arm task");
        return;
    }
    const rmt_receive_config_t initial_rx_config = {
        .signal_range_min_ns = 1000,
        .signal_range_max_ns = RMT_RX_IDLE_NS,
        .flags = {
            .en_partial_rx = true,
        },
    };
    ESP_ERROR_CHECK(rmt_receive(step_rmt_rx_channel, rx_capture_symbols,
                                sizeof(rx_capture_symbols), &initial_rx_config));
    xTaskCreate(uart_rx_task, "uart_rx", 4096, NULL, 12, NULL);
#endif
}

