#pragma once
#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"

class Mq135Sensor {
public:
    Mq135Sensor(gpio_num_t pin);
    ~Mq135Sensor();
    
    // Trả về giá trị thô từ 0 đến 4095 (MQ-135)
    int ReadRaw();

    // Khởi tạo và đọc điện áp Pin 2S (GPIO 8)
    bool InitBatteryChannel(gpio_num_t bat_pin);
    bool ReadBatteryDetails(int* out_raw, float* out_v_gpio, float* out_v_bat, int* out_level_5step);

private:
    adc_oneshot_unit_handle_t adc_handle_ = nullptr;
    adc_channel_t adc_channel_;

    adc_oneshot_unit_handle_t bat_adc_handle_ = nullptr;
    adc_channel_t bat_channel_;
    adc_cali_handle_t bat_cali_handle_ = nullptr;
    bool bat_cali_enabled_ = false;
    bool bat_initialized_ = false;
    int last_quantized_level_ = -1;
};