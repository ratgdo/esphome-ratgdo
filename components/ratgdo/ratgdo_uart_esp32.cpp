#include "ratgdo_uart.h"

#ifdef USE_ESP32

#include "common.h"
#include "esphome/core/application.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"
#include <driver/uart.h>

#ifdef PROTOCOL_SECPLUSV2
#include <driver/rmt_tx.h>
#include <esp_private/rmt.h> // for rmt_get_channel_id (used once during init)
#endif

#include <driver/gpio.h>
#include <esp_rom_gpio.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <soc/gpio_sig_map.h>

namespace esphome::ratgdo {

ESPHOME_LOG_TAG(TAG, "ratgdo_uart");

static constexpr size_t UART_RX_BUFFER_SIZE = 512;

// Security+ 2.0 preamble timing (microseconds, at 1MHz RMT resolution = ticks)
static constexpr uint16_t PREAMBLE_DURATION_US = 1300;
static constexpr uint16_t PREAMBLE_MARK_US = 130;
static constexpr uint8_t SIGNAL_SETTLE_US = 5;

// RMT channel configuration
static constexpr uint32_t RMT_RESOLUTION_HZ = 1000000; // 1MHz = 1us per tick
static constexpr size_t RMT_MEM_BLOCK_SYMBOLS = 64;
static constexpr size_t RMT_TRANS_QUEUE_DEPTH = 4;

// UART port and signal index — must stay in sync
static constexpr uart_port_t UART_PORT = UART_NUM_1;
static constexpr int UART_TX_SIGNAL_IDX = U1TXD_OUT_IDX;

RatgdoUART::RatgdoUART() { }

RatgdoUART::~RatgdoUART()
{
    if (this->is_initialized_) {
        uart_driver_delete(UART_PORT);
#ifdef PROTOCOL_SECPLUSV2
        if (this->rmt_copy_encoder_) {
            rmt_del_encoder(this->rmt_copy_encoder_);
            this->rmt_copy_encoder_ = nullptr;
        }
        if (this->rmt_chan_handle_) {
            rmt_disable(this->rmt_chan_handle_);
            rmt_del_channel(this->rmt_chan_handle_);
            this->rmt_chan_handle_ = nullptr;
        }
#endif
    }
}

void RatgdoUART::begin(int baud, RatgdoUARTConfig config, int rx_pin,
    int tx_pin, bool invert)
{
    this->tx_pin_ = tx_pin;
    this->rx_pin_ = rx_pin;

#ifdef PROTOCOL_SECPLUSV1
    // Keep the bus pull-down transistor off until inverted UART TX takes over.
    // Security+ 2.0 needs no preload: setup() leaves the pin a low output and
    // the RMT channel created below holds it low until the UART takes it.
    ESP_ERROR_CHECK(gpio_set_level(static_cast<gpio_num_t>(tx_pin), 0));
    ESP_ERROR_CHECK(gpio_set_direction(static_cast<gpio_num_t>(tx_pin), GPIO_MODE_OUTPUT));
    // Some pins start with another function than GPIO, which the matrix does not reach
    esp_rom_gpio_pad_select_gpio(tx_pin);
#endif

    uart_config_t uart_config = { };
    uart_config.baud_rate = baud;
    uart_config.data_bits = UART_DATA_8_BITS;
    uart_config.parity = (config == RATGDO_UART_8E1) ? UART_PARITY_EVEN : UART_PARITY_DISABLE;
    uart_config.stop_bits = UART_STOP_BITS_1;
    uart_config.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    uart_config.source_clk = UART_SCLK_DEFAULT;

    ESP_ERROR_CHECK(
        uart_driver_install(UART_PORT, UART_RX_BUFFER_SIZE, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(UART_PORT, &uart_config));

    if (config == RATGDO_UART_8E1) {
        // Security+ 1.0 uses 1- and 2-byte messages at 1200 baud (9.17ms/byte).
        // The default 10-frame RX timeout delays 1-byte commands (like 0x37) by
        // ~92ms, causing injected 0x38 queries to miss their window and collide
        // with the wall panel. Wake on every byte instead.
        ESP_ERROR_CHECK(uart_set_rx_full_threshold(UART_PORT, 1));
    }

    // Wake the main loop from the UART rx ISR so bytes are consumed on the
    // next tick instead of waiting for the scheduler.
    uart_set_select_notif_callback(UART_PORT,
        &RatgdoUART::uart_rx_isr_callback);

#ifdef PROTOCOL_SECPLUSV2
    rmt_tx_channel_config_t tx_chan_config = { };
    tx_chan_config.gpio_num = (gpio_num_t)tx_pin;
    tx_chan_config.clk_src = RMT_CLK_SRC_DEFAULT;
    tx_chan_config.resolution_hz = RMT_RESOLUTION_HZ;
    tx_chan_config.mem_block_symbols = RMT_MEM_BLOCK_SYMBOLS;
    tx_chan_config.trans_queue_depth = RMT_TRANS_QUEUE_DEPTH;
    tx_chan_config.flags.invert_out = 0;
    ESP_ERROR_CHECK(rmt_new_tx_channel(&tx_chan_config, &this->rmt_chan_handle_));

    rmt_copy_encoder_config_t copy_encoder_config = { };
    ESP_ERROR_CHECK(
        rmt_new_copy_encoder(&copy_encoder_config, &this->rmt_copy_encoder_));

    ESP_ERROR_CHECK(rmt_enable(this->rmt_chan_handle_));

    // Cache the channel ID for GPIO matrix switching during preamble.
    // The RMT driver allocates channels dynamically, so we query it once
    // here rather than relying on the private esp_private/rmt.h API at runtime.
    ESP_ERROR_CHECK(rmt_get_channel_id(this->rmt_chan_handle_, &this->rmt_channel_id_));
#endif

    if (invert) {
        ESP_ERROR_CHECK(uart_set_line_inverse(UART_PORT, UART_SIGNAL_RXD_INV));
    }

    ESP_ERROR_CHECK(uart_set_pin(UART_PORT, UART_PIN_NO_CHANGE, rx_pin,
        UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    // TX is inverted in the GPIO matrix, not in the UART: a crash or a watchdog resets the UART but not
    // the matrix, and without the inversion the idle UART would hold the opener's line low until begin()
    // runs again, about 0.8 s, which a Security+ 1.0 opener can take as a press of the wall button
    this->invert_tx_ = invert;
    this->connect_tx_();

    this->is_initialized_ = true;
    ESP_LOGD(TAG, "Hardware UART initialized on TX=%d RX=%d", tx_pin,
        rx_pin);
}

#ifdef PROTOCOL_SECPLUSV2
void RatgdoUART::transmit_secplus2_preamble()
{
    if (!this->is_initialized_)
        return;

    // Switch GPIO matrix from UART TX to RMT output
    esp_rom_gpio_connect_out_signal(this->tx_pin_, RMT_SIG_OUT0_IDX + this->rmt_channel_id_,
        false, false);

    esp_rom_delay_us(SIGNAL_SETTLE_US);

    // Indicate the start of a frame by pulling the 12V line low for at least
    // 1 byte followed by one STOP bit, which indicates to the receiving end
    // that the start of the message follows.
    // The output pin controls a transistor, so the logic is inverted:
    // RMT level 1 (HIGH) pulls the wire low, level 0 (LOW) lets it float high.
    rmt_symbol_word_t symbols[1];
    symbols[0].duration0 = PREAMBLE_DURATION_US;
    symbols[0].level0 = 1;
    symbols[0].duration1 = PREAMBLE_MARK_US;
    symbols[0].level1 = 0;

    rmt_transmit_config_t transmit_config = { };
    transmit_config.loop_count = 0;
    rmt_transmit(this->rmt_chan_handle_, this->rmt_copy_encoder_, symbols,
        sizeof(symbols), &transmit_config);
    rmt_tx_wait_all_done(this->rmt_chan_handle_, -1);

    // Switch GPIO matrix back to UART TX
    this->connect_tx_();
    esp_rom_delay_us(SIGNAL_SETTLE_US);
}
#endif

void RatgdoUART::write(const uint8_t* data, size_t len)
{
    if (this->is_initialized_) {
        uart_write_bytes(UART_PORT, (const char*)data, len);
        uart_wait_tx_done(UART_PORT, portMAX_DELAY);
    }
}

void RatgdoUART::write(uint8_t data) { write(&data, 1); }

int RatgdoUART::available()
{
    if (!this->is_initialized_)
        return 0;

    size_t length = 0;
    uart_get_buffered_data_len(UART_PORT, &length);

    // Warn at 3/4 full, before bytes are lost. Callers read a byte after each call, so warn once
    // and again only after the buffer has drained below 1/4.
    if (length >= UART_RX_BUFFER_SIZE * 3 / 4) {
        if (!this->rx_high_) {
            ESP_LOGW(TAG, "UART RX buffer high: %u/%u bytes", (unsigned)length, (unsigned)UART_RX_BUFFER_SIZE);
            this->rx_high_ = true;
        }
    } else if (length < UART_RX_BUFFER_SIZE / 4) {
        this->rx_high_ = false;
    }

    return length;
}

int RatgdoUART::read()
{
    if (!this->is_initialized_)
        return -1;
    uint8_t data = 0;
    int len = uart_read_bytes(UART_PORT, &data, 1, 0);
    if (len > 0) {
        return data;
    }
    return -1;
}

void IRAM_ATTR RatgdoUART::uart_rx_isr_callback(uart_port_t uart_num,
    uart_select_notif_t uart_select_notif, BaseType_t* task_woken)
{
    (void)uart_num;
    if (uart_select_notif == UART_SELECT_READ_NOTIF) {
        Application::wake_loop_isrsafe(task_woken);
    }
}

void RatgdoUART::connect_tx_()
{
    esp_rom_gpio_connect_out_signal(this->tx_pin_, UART_TX_SIGNAL_IDX, this->invert_tx_, false);
}

void RatgdoUART::on_shutdown()
{
    if (this->is_initialized_) {
        // Hold TX low through the restart: a released pin can float high, which holds the opener's
        // line low and shuts off the wall control. Unmap the matrix output signal so that UART
        // peripheral resets do not pull the line low either. No gpio_hold_en(): the hold outlives
        // the restart, and firmware that does not release it could not send.
        gpio_set_level((gpio_num_t)this->tx_pin_, 0);
        gpio_set_direction((gpio_num_t)this->tx_pin_, GPIO_MODE_OUTPUT);
        esp_rom_gpio_connect_out_signal(this->tx_pin_, SIG_GPIO_OUT_IDX, false, false);
        gpio_set_direction((gpio_num_t)this->rx_pin_, GPIO_MODE_INPUT);
    }
}

} // namespace esphome::ratgdo

#endif
