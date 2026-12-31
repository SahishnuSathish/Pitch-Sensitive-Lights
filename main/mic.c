#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2s_std.h"

#include "led_strip.h"
#include <stdbool.h>
#include <math.h>

#include "esp_dsp.h" //math library

#define MIC_SCK 14
#define MIC_WS 15
#define MIC_SD 32
#define STRIP_PIN 13
#define LED_COUNT 60
#define N 2048
#define BRIGHTNESS 20

#define FLOOR 100 * 1000
#define CEIL 6 * 100 * 1000
    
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

    static int32_t samples[N];
    static float window[N]; //volume multiplier
    static float fft_data[N*2];

    ESP_ERROR_CHECK(dsps_fft2r_init_fc32(NULL, CONFIG_DSP_MAX_FFT_SIZE)); //fft lookup table
    dsps_wind_hann_f32(window, N); //curve for fading out edges and sampling middle of wave

    while (true) {
        size_t bytes_read = 0;
        ESP_ERROR_CHECK(i2s_channel_read(rx, samples, sizeof(samples), &bytes_read, 1000));
        
        for (int i = 0; i < N; i++) {
            fft_data[2*i] = (samples[i] >> 8) * window[i];
            fft_data[(2*i) + 1] = 0;
        }
        dsps_fft2r_fc32(fft_data, N); //run FFT
        dsps_bit_rev_fc32(fft_data, N); //put bins back at right indexes (bits are swapped for each position's bin after FFT even/odd splits)

        float best = 0;
        float best_k = 0;

        for (int k = 1; k < (N/2); k++) {
            float power = (fft_data[2*k] * fft_data[2*k]) + (fft_data[2 * k + 1] * fft_data[2 * k + 1]);
            if (power > best) {
                best = power;
                best_k = k;
            }

        }

        float best_freq = best_k * 16000 / N;
        //printf("%.1f Hz\n", best_freq);

        //how many octaves above C (hue method)
        // float octaves = log2f(best_freq / 261.63f);
        // float octave_position = octaves - floorf(octaves);

        // int hue = octave_position * (360); //color wheel

        //convert to light wavelength
        float light = best_freq;
        while (light < 400e12f) { //visible light frequency
            light *= 2;
        }

        float nm = 299792458.0f / light * 1e9f;   // speed of light / frequency -> wavelength in nanometers

        //if else block for RGB conversion with Dan Bruton approx
        float r = 0;
        float g = 0;
        float b = 0;
        if (nm < 440) {
            r = (440-nm) / 60;
            b = 1;
        }
        else if (nm >= 440 && nm < 490) {
            g = (nm-440)/50;
            b = 1;
        }
        else if (nm >= 490 && nm < 510) {
            g = 1;
            b = (510-nm) / 20;
        }
        else if (nm >= 510 && nm < 580) {
            r = (nm-510) / 70;
            g = 1;
        }
        else if (nm >= 580 && nm < 645) {
            r = 1;
            g = (645-nm) / 65;
        }
        else {
            r = 1;
        }

        if (r > 1) r = 1; //r can go over 1 below 380nm according to approx?

        r *= BRIGHTNESS;
        g *= BRIGHTNESS;
        b *= BRIGHTNESS;
        

        //FORMER PEAK -> LIGHTS CLAP TEST CODE (now used for light amount)
        int32_t peak = 0;
        for (int i = 0; i < N; i++) {
            int32_t v = samples[i] >> 8; //get top 24 bits
            if (v < 0) v = -1 * v;
            if (v > peak) peak = v; 
        }
        printf("%ld\n", (long)peak);

        int lit = (peak-FLOOR) * LED_COUNT / (CEIL - FLOOR); //portion of range * led count converted to integer
        if (lit < 0) lit = 0;
        if (lit > LED_COUNT) lit = LED_COUNT;
        //vTaskDelay(pdMS_TO_TICKS(10)); //no  longer needed after switching to 2048-sample blocks instead of 256

        

        //turn that many blue, turn the rest off
        for (int i = 0; i < LED_COUNT; i++) {
            if (i < lit) {
                led_strip_set_pixel(strip, i, r, g, b);
            }
            else {
                led_strip_set_pixel(strip, i, 0, 0, 0);
            }
        }

        led_strip_refresh(strip);
        
    }

        
    

}
