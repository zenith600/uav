#pragma once
#include <Arduino.h>
#include <driver/rmt.h>

/**
 * Minimal DShot300 driver for ESP32 using RMT peripheral.
 * DShot300: 3.33us bit period. T0H=1.25us, T1H=2.5us.
 * 80MHz RMT clock -> 12.5ns/tick.
 */
class DShot {
public:
    DShot() {}

    void begin(uint8_t pin, rmt_channel_t channel) {
        _channel = channel;
        _pin = pin;

        rmt_config_t config = {};
        config.rmt_mode = RMT_MODE_TX;
        config.channel = _channel;
        config.gpio_num = (gpio_num_t)_pin;
        config.clk_div = 1; // 80MHz
        config.mem_block_num = 1;
        config.tx_config.loop_en = false;
        config.tx_config.carrier_en = false;
        config.tx_config.idle_level = RMT_IDLE_LEVEL_LOW;
        config.tx_config.idle_output_en = true;

        rmt_config(&config);
        rmt_driver_install(_channel, 0, 0);
    }

    void write(uint16_t throttle) {
        rmt_wait_tx_done(_channel, pdMS_TO_TICKS(1)); // ensure previous frame finished before sending next
        if (throttle > 2047) throttle = 2047;
        
        uint16_t packet = (throttle << 1); // No telemetry request
        uint16_t checksum = 0;
        uint16_t tempPacket = packet;
        for (int i = 0; i < 3; i++) {
            checksum ^= (tempPacket & 0x0F);
            tempPacket >>= 4;
        }
        packet = (packet << 4) | (checksum & 0x0F);

        rmt_item32_t items[16];
        for (int i = 0; i < 16; i++) {
            bool bit = (packet << i) & 0x8000;
            if (bit) {
                // T1H = 2.5us (200 ticks), T1L = 0.83us (67 ticks)
                items[i] = {{{ 200, 1, 67, 0 }}};
            } else {
                // T0H = 1.25us (100 ticks), T0L = 2.08us (167 ticks)
                items[i] = {{{ 100, 1, 167, 0 }}};
            }
        }

        rmt_write_items(_channel, items, 16, false);
    }

private:
    rmt_channel_t _channel;
    uint8_t _pin;
};
