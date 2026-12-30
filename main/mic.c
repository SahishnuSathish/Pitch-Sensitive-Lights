#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2s_std.h"

#include "led_strip.h"
#include <stdbool.h>

#define MIC_SCK 14
#define MIC_WS 15
#define MIC_SD 32
#define STRIP_PIN 13
#define LED_COUNT 60

#define FLOOR 5 * 100 * 1000
#define CEIL 5 * 1000 * 1000

void app_main(void)
{
    //LED STRIP CONFIG
    led_strip_config_t strip_config = {
        .strip_gpio_num = STRIP_PIN,
        .max_leds = LED_COUNT,
        .led_model = LED_MODEL_WS2812,
        .color_component_format = LED_STRIP_COLOR_COMPONENT_FMT_GRB,
    };

    led_strip_rmt_config_t rmt_config = {
        .resolution_hz = 10 * 1000 * 1000,
    };

    led_strip_handle_t strip;

    ESP_ERROR_CHECK(led_strip_new_rmt_device(&strip_config, &rmt_config, &strip));

    //Audio channel config
    i2s_chan_handle_t rx;
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_AUTO, I2S_ROLE_MASTER); //free i2s unit, esp32 handles clock

    ESP_ERROR_CHECK(i2s_new_channel(&chan_cfg, NULL, &rx));

    i2s_std_config_t std_cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(16000),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_MONO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = MIC_SCK,
            .ws = MIC_WS,
            .dout = I2S_GPIO_UNUSED,
            .din = MIC_SD
        }
    };

    ESP_ERROR_CHECK(i2s_channel_init_std_mode(rx, &std_cfg));
    ESP_ERROR_CHECK(i2s_channel_enable(rx));

    static int32_t samples[256];

    while (true) {
        size_t bytes_read = 0;
        ESP_ERROR_CHECK(i2s_channel_read(rx, samples, sizeof(samples), &bytes_read, 1000));
        
        int32_t peak = 0;
        for (int i = 0; i < 256; i++) {
            int32_t v = samples[i] >> 8; //get top 24 bits
            if (v < 0) v = -1 * v;
            if (v > peak) peak = v; 
        }
        //printf("%ld\n", (long)peak);

        int lit = (peak-FLOOR) * LED_COUNT / (CEIL - FLOOR); //portion of range * led count converted to integer
        if (lit < 0) lit = 0;
        if (lit > LED_COUNT) lit = LED_COUNT;
        vTaskDelay(pdMS_TO_TICKS(10));

        //turn that many blue, turn the rest off
        for (int i = 0; i < LED_COUNT; i++) {
            if (i < lit) {
                led_strip_set_pixel(strip, i, 0, 0, 20);
            }
            else {
                led_strip_set_pixel(strip, i, 0, 0, 0);
            }
        }

        led_strip_refresh(strip);
        
    }

        
    

}
