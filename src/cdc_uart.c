/*
 * The MIT License (MIT)
 *
 * Copyright (c) 2021 Raspberry Pi (Trading) Ltd.
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
 * THE SOFTWARE.
 *
 */

#include <pico/stdlib.h>
#include <hardware/dma.h>
#include <hardware/irq.h>
#include <hardware/uart.h>
#include "FreeRTOS.h"
#include "task.h"
#include "tusb.h"

#include "probe_config.h"

TaskHandle_t uart_taskhandle;
TickType_t last_wake, interval = 100;
volatile TickType_t break_expiry;
volatile bool timed_break;

/* DMA-based circular buffers for high-speed UART
 * 4KB buffers provide ~44ms of buffering at 921600 baud
 * This is more than enough to handle USB host delays
 */
#define UART_RX_DMA_SIZE 4096
#define UART_TX_DMA_SIZE 4096

static uint8_t uart_rx_dma_buf[UART_RX_DMA_SIZE] __attribute__((aligned(4)));
static uint8_t uart_tx_dma_buf[UART_TX_DMA_SIZE] __attribute__((aligned(4)));

/* DMA channels */
static int uart_rx_dma_chan = -1;
static int uart_tx_dma_chan = -1;

/* Ring buffer read/write indices for TX */
static volatile uint32_t tx_write_idx = 0;
static volatile uint32_t tx_read_idx = 0;
static volatile bool tx_dma_running = false;

/* Track RX position for circular buffer */
static volatile uint32_t rx_read_idx = 0;

/* Statistics and error tracking */
static volatile uint32_t rx_overflow_count = 0;
static volatile uint32_t tx_overflow_count = 0;
static volatile uint32_t rx_bytes_total = 0;
static volatile uint32_t tx_bytes_total = 0;

// LED debouncing
#define DEBOUNCE_MS 40
static uint debounce_ticks = 5;

#ifdef PROBE_UART_TX_LED
static volatile uint tx_led_debounce;
#endif

#ifdef PROBE_UART_RX_LED
static uint rx_led_debounce;
#endif

/* Get current DMA write position for RX (how much data DMA has received) */
static inline uint32_t get_rx_write_idx(void) {
    /* DMA transfer count decrements, so calculate position */
    uint32_t remaining = dma_channel_hw_addr(uart_rx_dma_chan)->transfer_count;
    return (UART_RX_DMA_SIZE - remaining) % UART_RX_DMA_SIZE;
}

/* Get available bytes in RX buffer */
static inline uint32_t rx_available(void) {
    uint32_t write_idx = get_rx_write_idx();
    if (write_idx >= rx_read_idx) {
        return write_idx - rx_read_idx;
    } else {
        return UART_RX_DMA_SIZE - rx_read_idx + write_idx;
    }
}

/* Get available space in TX buffer */
static inline uint32_t tx_space_available(void) {
    uint32_t used;
    if (tx_write_idx >= tx_read_idx) {
        used = tx_write_idx - tx_read_idx;
    } else {
        used = UART_TX_DMA_SIZE - tx_read_idx + tx_write_idx;
    }
    /* Reserve one byte to distinguish full from empty */
    return UART_TX_DMA_SIZE - used - 1;
}

/* DMA IRQ handler for TX completion */
static void uart_tx_dma_irq_handler(void) {
    if (dma_channel_get_irq0_status(uart_tx_dma_chan)) {
        dma_channel_acknowledge_irq0(uart_tx_dma_chan);
        tx_dma_running = false;

        /* Wake up the UART task to potentially start another DMA transfer */
        BaseType_t xHigherPriorityTaskWoken = pdFALSE;
        vTaskNotifyGiveFromISR(uart_taskhandle, &xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}

/* Start TX DMA transfer if data available and DMA not running */
static void tx_dma_start_if_needed(void) {
    if (tx_dma_running || tx_read_idx == tx_write_idx) {
        return; /* Already running or no data */
    }

    uint32_t count;
    if (tx_write_idx > tx_read_idx) {
        /* Contiguous data */
        count = tx_write_idx - tx_read_idx;
    } else {
        /* Wrapped around - transfer up to end of buffer */
        count = UART_TX_DMA_SIZE - tx_read_idx;
    }

    if (count > 0) {
        tx_dma_running = true;

        dma_channel_config c = dma_channel_get_default_config(uart_tx_dma_chan);
        channel_config_set_transfer_data_size(&c, DMA_SIZE_8);
        channel_config_set_read_increment(&c, true);
        channel_config_set_write_increment(&c, false);
        channel_config_set_dreq(&c, uart_get_dreq(PROBE_UART_INTERFACE, true));

        dma_channel_configure(
            uart_tx_dma_chan,
            &c,
            &uart_get_hw(PROBE_UART_INTERFACE)->dr,
            &uart_tx_dma_buf[tx_read_idx],
            count,
            true /* Start immediately */
        );

        tx_bytes_total += count;
    }
}

/* Update TX read index after DMA completes */
static void tx_dma_update_read_idx(void) {
    if (!tx_dma_running) {
        uint32_t prev_read = tx_read_idx;
        uint32_t count;

        if (tx_write_idx > prev_read) {
            count = tx_write_idx - prev_read;
        } else if (tx_write_idx < prev_read) {
            count = UART_TX_DMA_SIZE - prev_read;
        } else {
            return; /* Nothing was sent */
        }

        tx_read_idx = (prev_read + count) % UART_TX_DMA_SIZE;
    }
}

void cdc_uart_init(void) {
    gpio_set_function(PROBE_UART_TX, GPIO_FUNC_UART);
    gpio_set_function(PROBE_UART_RX, GPIO_FUNC_UART);
    gpio_set_pulls(PROBE_UART_TX, 1, 0);
    gpio_set_pulls(PROBE_UART_RX, 1, 0);
    uart_init(PROBE_UART_INTERFACE, PROBE_UART_BAUDRATE);

#ifdef PROBE_UART_TX_LED
    tx_led_debounce = 0;
    gpio_init(PROBE_UART_TX_LED);
    gpio_set_dir(PROBE_UART_TX_LED, GPIO_OUT);
#endif
#ifdef PROBE_UART_RX_LED
    rx_led_debounce = 0;
    gpio_init(PROBE_UART_RX_LED);
    gpio_set_dir(PROBE_UART_RX_LED, GPIO_OUT);
#endif

#ifdef PROBE_UART_HWFC
    /* HWFC implies that hardware flow control is implemented and the
     * UART operates in "full-duplex" mode (See USB CDC PSTN120 6.3.12).
     * Default to pulling in the active direction, so an unconnected CTS
     * behaves the same as if CTS were not enabled. */
    gpio_set_pulls(PROBE_UART_CTS, 0, 1);
    gpio_set_function(PROBE_UART_RTS, GPIO_FUNC_UART);
    gpio_set_function(PROBE_UART_CTS, GPIO_FUNC_UART);
    uart_set_hw_flow(PROBE_UART_INTERFACE, true, true);
#else
#ifdef PROBE_UART_RTS
    gpio_init(PROBE_UART_RTS);
    gpio_set_dir(PROBE_UART_RTS, GPIO_OUT);
    gpio_put(PROBE_UART_RTS, 1);
#endif
#endif

#ifdef PROBE_UART_DTR
    gpio_init(PROBE_UART_DTR);
    gpio_set_dir(PROBE_UART_DTR, GPIO_OUT);
    gpio_put(PROBE_UART_DTR, 1);
#endif

    /* Initialize DMA for RX - circular buffer mode */
    uart_rx_dma_chan = dma_claim_unused_channel(true);

    dma_channel_config rx_config = dma_channel_get_default_config(uart_rx_dma_chan);
    channel_config_set_transfer_data_size(&rx_config, DMA_SIZE_8);
    channel_config_set_read_increment(&rx_config, false);
    channel_config_set_write_increment(&rx_config, true);
    channel_config_set_ring(&rx_config, true, 12); /* 2^12 = 4096 byte ring buffer */
    channel_config_set_dreq(&rx_config, uart_get_dreq(PROBE_UART_INTERFACE, false));

    dma_channel_configure(
        uart_rx_dma_chan,
        &rx_config,
        uart_rx_dma_buf,
        &uart_get_hw(PROBE_UART_INTERFACE)->dr,
        UART_RX_DMA_SIZE,
        true /* Start immediately */
    );

    /* Initialize DMA for TX */
    uart_tx_dma_chan = dma_claim_unused_channel(true);

    /* Enable TX DMA completion interrupt */
    dma_channel_set_irq0_enabled(uart_tx_dma_chan, true);
    irq_set_exclusive_handler(DMA_IRQ_0, uart_tx_dma_irq_handler);
    irq_set_enabled(DMA_IRQ_0, true);

    probe_info("DMA UART initialized: RX chan=%d, TX chan=%d, buffers=%d bytes each\n",
               uart_rx_dma_chan, uart_tx_dma_chan, UART_RX_DMA_SIZE);
}

bool cdc_task(void)
{
    static int was_connected = 0;
    bool keep_alive = false;

    if (tud_cdc_connected()) {
        was_connected = 1;

        /* Process RX: UART (DMA) -> USB */
        uint32_t available = rx_available();
        if (available > 0) {
            uint32_t usb_space = tud_cdc_write_available();
            uint32_t to_send = MIN(available, usb_space);

            if (to_send > 0) {
                uint32_t write_idx = get_rx_write_idx();
                uint32_t sent = 0;

#ifdef PROBE_UART_RX_LED
                gpio_put(PROBE_UART_RX_LED, 1);
                rx_led_debounce = debounce_ticks;
#endif

                /* Handle wrap-around */
                if (rx_read_idx + to_send > UART_RX_DMA_SIZE) {
                    /* Send data up to end of buffer */
                    uint32_t first_chunk = UART_RX_DMA_SIZE - rx_read_idx;
                    sent = tud_cdc_write(&uart_rx_dma_buf[rx_read_idx], first_chunk);
                    rx_read_idx = 0;
                    to_send -= sent;

                    if (sent == first_chunk && to_send > 0) {
                        /* Send wrapped portion */
                        uint32_t second_sent = tud_cdc_write(&uart_rx_dma_buf[0], to_send);
                        rx_read_idx = second_sent;
                        sent += second_sent;
                    }
                } else {
                    /* Contiguous send */
                    sent = tud_cdc_write(&uart_rx_dma_buf[rx_read_idx], to_send);
                    rx_read_idx = (rx_read_idx + sent) % UART_RX_DMA_SIZE;
                }

                if (sent > 0) {
                    tud_cdc_write_flush();
                    rx_bytes_total += sent;
                }

                /* Check for overflow */
                if (to_send > usb_space) {
                    rx_overflow_count++;
                }
            }
        } else {
#ifdef PROBE_UART_RX_LED
            if (rx_led_debounce)
                rx_led_debounce--;
            else
                gpio_put(PROBE_UART_RX_LED, 0);
#endif
        }

        /* Process TX: USB -> UART (DMA) */
        uint32_t usb_available = tud_cdc_available();
        if (usb_available > 0) {
            uint32_t space = tx_space_available();
            uint32_t to_read = MIN(usb_available, space);

            if (to_read > 0) {
#ifdef PROBE_UART_TX_LED
                gpio_put(PROBE_UART_TX_LED, 1);
                tx_led_debounce = debounce_ticks;
#endif

                /* Handle wrap-around in TX buffer */
                if (tx_write_idx + to_read > UART_TX_DMA_SIZE) {
                    /* Read data up to end of buffer */
                    uint32_t first_chunk = UART_TX_DMA_SIZE - tx_write_idx;
                    uint32_t read_count = tud_cdc_read(&uart_tx_dma_buf[tx_write_idx], first_chunk);
                    tx_write_idx = 0;
                    to_read -= read_count;

                    if (read_count == first_chunk && to_read > 0) {
                        /* Read wrapped portion */
                        uint32_t second_read = tud_cdc_read(&uart_tx_dma_buf[0], to_read);
                        tx_write_idx = second_read;
                    }
                } else {
                    /* Contiguous read */
                    uint32_t read_count = tud_cdc_read(&uart_tx_dma_buf[tx_write_idx], to_read);
                    tx_write_idx = (tx_write_idx + read_count) % UART_TX_DMA_SIZE;
                }

                /* Start DMA transfer if not already running */
                tx_dma_start_if_needed();
            } else if (to_read == 0 && usb_available > 0) {
                /* Buffer full - overflow */
                tx_overflow_count++;
            }
        } else {
#ifdef PROBE_UART_TX_LED
            if (tx_led_debounce)
                tx_led_debounce--;
            else
                gpio_put(PROBE_UART_TX_LED, 0);
#endif
        }

        /* Check if DMA completed and start next transfer */
        if (!tx_dma_running) {
            tx_dma_update_read_idx();
            tx_dma_start_if_needed();
        }

        /* Pending break handling */
        if (timed_break) {
            if (((int)break_expiry - (int)xTaskGetTickCount()) < 0) {
                timed_break = false;
                uart_set_break(PROBE_UART_INTERFACE, false);
#ifdef PROBE_UART_TX_LED
                tx_led_debounce = 0;
#endif
            } else {
                keep_alive = true;
            }
        }
    } else if (was_connected) {
        tud_cdc_write_clear();
        uart_set_break(PROBE_UART_INTERFACE, false);
        timed_break = false;
        was_connected = 0;
#ifdef PROBE_UART_TX_LED
        tx_led_debounce = 0;
#endif

        /* Reset ring buffer indices */
        rx_read_idx = get_rx_write_idx();
        tx_write_idx = 0;
        tx_read_idx = 0;

        probe_info("UART stats: RX %lu bytes (%lu overflows), TX %lu bytes (%lu overflows)\n",
                   rx_bytes_total, rx_overflow_count, tx_bytes_total, tx_overflow_count);
    }
    return keep_alive;
}

void cdc_thread(void *ptr)
{
    last_wake = xTaskGetTickCount();
    bool keep_alive;
    /* With DMA, we can poll less frequently. Poll every 1ms (20 ticks) */
    while (1) {
        keep_alive = cdc_task();
        if (!keep_alive) {
            /* Wait for notification from DMA IRQ or timeout */
            ulTaskNotifyTake(pdTRUE, interval);
        }
    }
}

void tud_cdc_line_coding_cb(uint8_t itf, cdc_line_coding_t const* line_coding)
{
    uart_parity_t parity;
    uint data_bits, stop_bits;

    /* Calculate new polling interval based on baud rate
     * At high speeds with DMA, we can poll less frequently
     * Poll when ~1/4 of buffer should be full (generous safety margin)
     */
    uint32_t micros = (1000 * 1000 * 10) / MAX(line_coding->bit_rate, 1);
    uint32_t buffer_fill_time_us = micros * (UART_RX_DMA_SIZE / 4);
    uint32_t rtos_period_us = (1000 * 1000) / configTICK_RATE_HZ;
    interval = MAX(20, buffer_fill_time_us / rtos_period_us); /* Min 1ms polling */

    debounce_ticks = MAX(1, configTICK_RATE_HZ / (interval * DEBOUNCE_MS));
    probe_info("New baud rate %ld, poll interval %lu ticks (%.1f ms)\n",
               line_coding->bit_rate, interval, (float)interval * rtos_period_us / 1000.0f);

    /* Modifying state, so park the thread before changing it. */
    if (tud_cdc_connected())
        vTaskSuspend(uart_taskhandle);

    /* Stop DMA during reconfiguration */
    if (uart_rx_dma_chan >= 0) {
        dma_channel_abort(uart_rx_dma_chan);
    }
    if (uart_tx_dma_chan >= 0) {
        dma_channel_abort(uart_tx_dma_chan);
        while (tx_dma_running) {
            tight_loop_contents();
        }
    }

    uart_deinit(PROBE_UART_INTERFACE);
    tud_cdc_write_clear();
    tud_cdc_read_flush();
    uart_init(PROBE_UART_INTERFACE, line_coding->bit_rate);

    switch (line_coding->parity) {
    case CDC_LINE_CODING_PARITY_ODD:
        parity = UART_PARITY_ODD;
        break;
    case CDC_LINE_CODING_PARITY_EVEN:
        parity = UART_PARITY_EVEN;
        break;
    default:
        probe_info("invalid parity setting %u\n", line_coding->parity);
        /* fallthrough */
    case CDC_LINE_CODING_PARITY_NONE:
        parity = UART_PARITY_NONE;
        break;
    }

    switch (line_coding->data_bits) {
    case 5:
    case 6:
    case 7:
    case 8:
        data_bits = line_coding->data_bits;
        break;
    default:
        probe_info("invalid data bits setting: %u\n", line_coding->data_bits);
        data_bits = 8;
        break;
    }

    /* The PL011 only supports 1 or 2 stop bits. 1.5 stop bits is translated to 2,
     * which is safer than the alternative. */
    switch (line_coding->stop_bits) {
    case CDC_LINE_CONDING_STOP_BITS_1_5:
    case CDC_LINE_CONDING_STOP_BITS_2:
        stop_bits = 2;
        break;
    default:
        probe_info("invalid stop bits setting: %u\n", line_coding->stop_bits);
        /* fallthrough */
    case CDC_LINE_CONDING_STOP_BITS_1:
        stop_bits = 1;
        break;
    }

    uart_set_format(PROBE_UART_INTERFACE, data_bits, stop_bits, parity);

    /* Reset ring buffer indices */
    rx_read_idx = 0;
    tx_write_idx = 0;
    tx_read_idx = 0;
    tx_dma_running = false;

    /* Restart RX DMA in circular mode */
    dma_channel_config rx_config = dma_channel_get_default_config(uart_rx_dma_chan);
    channel_config_set_transfer_data_size(&rx_config, DMA_SIZE_8);
    channel_config_set_read_increment(&rx_config, false);
    channel_config_set_write_increment(&rx_config, true);
    channel_config_set_ring(&rx_config, true, 12); /* 2^12 = 4096 byte ring buffer */
    channel_config_set_dreq(&rx_config, uart_get_dreq(PROBE_UART_INTERFACE, false));

    dma_channel_configure(
        uart_rx_dma_chan,
        &rx_config,
        uart_rx_dma_buf,
        &uart_get_hw(PROBE_UART_INTERFACE)->dr,
        UART_RX_DMA_SIZE,
        true /* Start immediately */
    );

    /* Windows likes to arbitrarily set/get line coding after dtr/rts changes, so
     * don't resume if we shouldn't */
    if(tud_cdc_connected())
        vTaskResume(uart_taskhandle);
}

void tud_cdc_line_state_cb(uint8_t itf, bool dtr, bool rts)
{
#ifdef PROBE_UART_RTS
    gpio_put(PROBE_UART_RTS, !rts);
#endif
#ifdef PROBE_UART_DTR
    gpio_put(PROBE_UART_DTR, !dtr);
#endif

    /* CDC drivers use linestate as a bodge to activate/deactivate the interface.
     * Resume our UART polling on activate, stop on deactivate */
    if (!dtr) {
        vTaskSuspend(uart_taskhandle);
#ifdef PROBE_UART_RX_LED
        gpio_put(PROBE_UART_RX_LED, 0);
        rx_led_debounce = 0;
#endif
#ifdef PROBE_UART_TX_LED
        gpio_put(PROBE_UART_TX_LED, 0);
        tx_led_debounce = 0;
#endif
    } else
        vTaskResume(uart_taskhandle);
}

void tud_cdc_send_break_cb(uint8_t itf, uint16_t wValue) {
    switch(wValue) {
    case 0:
        uart_set_break(PROBE_UART_INTERFACE, false);
        timed_break = false;
#ifdef PROBE_UART_TX_LED
        tx_led_debounce = 0;
#endif
        break;
    case 0xffff:
        uart_set_break(PROBE_UART_INTERFACE, true);
        timed_break = false;
#ifdef PROBE_UART_TX_LED
        gpio_put(PROBE_UART_TX_LED, 1);
        tx_led_debounce = 1 << 30;
#endif
        break;
    default:
        uart_set_break(PROBE_UART_INTERFACE, true);
        timed_break = true;
#ifdef PROBE_UART_TX_LED
        gpio_put(PROBE_UART_TX_LED, 1);
        tx_led_debounce = 1 << 30;
#endif
        break_expiry = xTaskGetTickCount() + (wValue * (configTICK_RATE_HZ / 1000));
        break;
    }
}
