/*
#include "mp135.h"
#include <esp_log.h>
#include <esp_err.h>

static const char* TAG = "MQ135";

Mq135Sensor::Mq135Sensor(gpio_num_t pin) {
    // 1. Ánh xạ GPIO sang ADC Unit và Channel
    adc_unit_t unit;
    if (adc_oneshot_io_to_channel(pin, &unit, &adc_channel_) != ESP_OK) {
        ESP_LOGE(TAG, "Chân GPIO %d không hỗ trợ ADC!", pin);
        return;
    }

    // 2. Khởi tạo khối ADC
    adc_oneshot_unit_init_cfg_t init_config = {};
    init_config.unit_id = unit;
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&init_config, &adc_handle_));

    // 3. Cấu hình độ nhạy và dải đo
    adc_oneshot_chan_cfg_t config = {};
    // ADC_ATTEN_DB_12 giúp ESP32 đọc được dải điện áp tối đa (~0 - 3.3V)
    config.atten = ADC_ATTEN_DB_12; 
    config.bitwidth = ADC_BITWIDTH_DEFAULT; // Độ phân giải 12-bit (0 -> 4095)
    
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc_handle_, adc_channel_, &config));
    
    ESP_LOGI(TAG, "MQ135 khởi tạo thành công: Unit %d, Channel %d, GPIO %d", unit, adc_channel_, pin);
}

Mq135Sensor::~Mq135Sensor() {
    if (adc_handle_) {
        adc_oneshot_del_unit(adc_handle_);
    }
    if (bat_adc_handle_) {
        adc_oneshot_del_unit(bat_adc_handle_);
    }
}


int Mq135Sensor::ReadRaw() {
    if (!adc_handle_) return -1;
    
    int val = 0;
    if (adc_oneshot_read(adc_handle_, adc_channel_, &val) == ESP_OK) {
        return val; // Trả về con số từ 0 đến 4095
    }
    return -1;
}

int Mq135Sensor::ReadRaw() {
    if (!adc_handle_) return -1;
    
    int val = 0;
    if (adc_oneshot_read(adc_handle_, adc_channel_, &val) == ESP_OK) {
        // Bù vùng mù ADC (+120) và khuếch đại thang đo (x3) cho module RL = 1kOhm
        int calibrated = 120 + (val * 3);
        if (calibrated > 4095) calibrated = 4095;
        return calibrated;
    }
    return -1;
}

bool Mq135Sensor::InitBatteryChannel(gpio_num_t bat_pin) {
    adc_unit_t bat_unit;
    if (adc_oneshot_io_to_channel(bat_pin, &bat_unit, &bat_channel_) != ESP_OK) {
        ESP_LOGE(TAG, "Chân GPIO %d đo Pin không hỗ trợ ADC!", bat_pin);
        return false;
    }

    adc_oneshot_unit_init_cfg_t init_config = {};
    init_config.unit_id = bat_unit;
    if (adc_oneshot_new_unit(&init_config, &bat_adc_handle_) != ESP_OK) {
        ESP_LOGE(TAG, "Không thể khởi tạo ADC Unit %d cho chân đo Pin!", bat_unit);
        return false;
    }

    adc_oneshot_chan_cfg_t config = {};
    config.atten = ADC_ATTEN_DB_12;
    config.bitwidth = ADC_BITWIDTH_DEFAULT;
    if (adc_oneshot_config_channel(bat_adc_handle_, bat_channel_, &config) != ESP_OK) {
        return false;
    }

    bat_initialized_ = true;
    ESP_LOGI(TAG, "Khởi tạo đo Pin 2S thành công: Unit %d, Channel %d, GPIO %d",
             bat_unit, bat_channel_, bat_pin);
    return true;
}

bool Mq135Sensor::ReadBattery(float* out_voltage, int* out_percent) {
    if (!bat_adc_handle_ || !bat_initialized_) return false;

    long sum_raw = 0;
    int valid_cnt = 0;
    for (int i = 0; i < 16; i++) {
        int val = 0;
        if (adc_oneshot_read(bat_adc_handle_, bat_channel_, &val) == ESP_OK) {
            sum_raw += val;
            valid_cnt++;
        }
    }
    if (valid_cnt == 0) return false;

    float avg_raw = static_cast<float>(sum_raw) / valid_cnt;

    // CHỌN HỆ SỐ CHIA ÁP THEO CẶP ĐIỆN TRỞ BẠN HÀN:
    // - Nếu hàn 1 trở 100k (trên) + 1 trở 10k (dưới) -> để là 11.0f
    // - Nếu hàn 2 trở 10k nối tiếp (trên) + 1 trở 10k (dưới) -> đổi thành 3.0f
    constexpr float kDividerRatio = 11.0f;
    constexpr float kDiodeDropVolt = 0.30f; // Bù sụt áp qua Diode SR560

    float v_gpio = (avg_raw / 4095.0f) * 3.10f;
    float v_bat = (v_gpio * kDividerRatio) + kDiodeDropVolt;

    if (avg_raw < 50) {
        v_bat = 0.0f; // Chưa cấp nguồn pin vào cầu phân áp
    }

    // Quy đổi phần trăm pin 2S (6.40V = 0%, 8.30V = 100%)
    int pct = static_cast<int>(((v_bat - 6.40f) / (8.30f - 6.40f)) * 100.0f + 0.5f);
    if (pct > 100) pct = 100;
    if (pct < 0) pct = 0;

    if (out_voltage) *out_voltage = v_bat;
    if (out_percent) *out_percent = pct;
    return true;
}
*/
#include "mp135.h"
#include <esp_log.h>
#include <esp_err.h>

static const char* TAG = "MQ135";

Mq135Sensor::Mq135Sensor(gpio_num_t pin) {
    adc_unit_t unit;
    if (adc_oneshot_io_to_channel(pin, &unit, &adc_channel_) != ESP_OK) {
        ESP_LOGE(TAG, "Chân GPIO %d không hỗ trợ ADC!", pin);
        return;
    }

    adc_oneshot_unit_init_cfg_t init_config = {};
    init_config.unit_id = unit;
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&init_config, &adc_handle_));

    adc_oneshot_chan_cfg_t config = {};
    config.atten = ADC_ATTEN_DB_12;
    config.bitwidth = ADC_BITWIDTH_DEFAULT;
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc_handle_, adc_channel_, &config));

    ESP_LOGI(TAG, "MQ135 khởi tạo thành công: Unit %d, Channel %d, GPIO %d", unit, adc_channel_, pin);
}

Mq135Sensor::~Mq135Sensor() {
    if (adc_handle_) {
        adc_oneshot_del_unit(adc_handle_);
    }
    if (bat_cali_handle_) {
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
        adc_cali_delete_scheme_curve_fitting(bat_cali_handle_);
#endif
    }
    if (bat_adc_handle_) {
        adc_oneshot_del_unit(bat_adc_handle_);
    }
}

int Mq135Sensor::ReadRaw() {
    if (!adc_handle_) return -1;

    int val = 0;
    if (adc_oneshot_read(adc_handle_, adc_channel_, &val) == ESP_OK) {
        int calibrated = 120 + (val * 3);
        if (calibrated > 4095) calibrated = 4095;
        return calibrated;
    }
    return -1;
}

bool Mq135Sensor::InitBatteryChannel(gpio_num_t bat_pin) {
    adc_unit_t bat_unit;
    if (adc_oneshot_io_to_channel(bat_pin, &bat_unit, &bat_channel_) != ESP_OK) {
        ESP_LOGE(TAG, "Chân GPIO %d đo Pin không hỗ trợ ADC!", bat_pin);
        return false;
    }

    adc_oneshot_unit_init_cfg_t init_config = {};
    init_config.unit_id = bat_unit;
    if (adc_oneshot_new_unit(&init_config, &bat_adc_handle_) != ESP_OK) {
        ESP_LOGE(TAG, "Không thể khởi tạo ADC Unit %d cho chân đo Pin!", bat_unit);
        return false;
    }

    adc_oneshot_chan_cfg_t config = {};
    config.atten = ADC_ATTEN_DB_12;
    config.bitwidth = ADC_BITWIDTH_DEFAULT;
    if (adc_oneshot_config_channel(bat_adc_handle_, bat_channel_, &config) != ESP_OK) {
        return false;
    }

    // Kích hoạt bộ hiệu chuẩn đường cong phần cứng của ESP32-S3 (khử sai số áp thấp)
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    adc_cali_curve_fitting_config_t cali_config = {};
    cali_config.unit_id = bat_unit;
    cali_config.chan = bat_channel_;
    cali_config.atten = ADC_ATTEN_DB_12;
    cali_config.bitwidth = ADC_BITWIDTH_DEFAULT;
    if (adc_cali_create_scheme_curve_fitting(&cali_config, &bat_cali_handle_) == ESP_OK) {
        bat_cali_enabled_ = true;
        ESP_LOGI(TAG, "Đã bật bộ hiệu chuẩn ADC Curve Fitting cho đo Pin 2S!");
    }
#endif

    bat_initialized_ = true;
    ESP_LOGI(TAG, "Khởi tạo đo Pin 2S thành công: Unit %d, Channel %d, GPIO %d",
             bat_unit, bat_channel_, bat_pin);
    return true;
}

bool Mq135Sensor::ReadBatteryDetails(int* out_raw, float* out_v_gpio, float* out_v_bat, int* out_level_5step) {
    if (!bat_adc_handle_ || !bat_initialized_) return false;

    // Lấy trung bình 32 mẫu để điện áp ổn định tuyệt đối
    long sum_raw = 0;
    int valid_cnt = 0;
    for (int i = 0; i < 32; i++) {
        int val = 0;
        if (adc_oneshot_read(bat_adc_handle_, bat_channel_, &val) == ESP_OK) {
            sum_raw += val;
            valid_cnt++;
        }
    }
    if (valid_cnt == 0) return false;

    int avg_raw = static_cast<int>(sum_raw / valid_cnt);
    float v_gpio = 0.0f;

    if (bat_cali_enabled_ && bat_cali_handle_ != nullptr) {
        int voltage_mv = 0;
        if (adc_cali_raw_to_voltage(bat_cali_handle_, avg_raw, &voltage_mv) == ESP_OK) {
            v_gpio = voltage_mv / 1000.0f;
        }
    } else {
        // Fallback nếu không có bộ hiệu chuẩn (bù thêm 0.12V offset của ESP32-S3)
        v_gpio = (avg_raw > 30) ? (((avg_raw / 4095.0f) * 3.10f) + 0.12f) : 0.0f;
    }

    // Hệ số cầu phân áp 100k (trên) + 10k (dưới) = (100 + 10) / 10 = 11.0
    // Nếu đo VOM thấy lệch nhẹ do sai số điện trở 5%, bạn có thể tinh chỉnh số 11.0f này
    constexpr float kDividerRatio = 11.7f;
    constexpr float kDiodeDropVolt = 0.25f; // Sụt áp qua Diode Schottky SR560 ở tải thực tế

    float v_bat = 0.0f;
    if (avg_raw >= 50) {
        v_bat = (v_gpio * kDividerRatio) + kDiodeDropVolt;
    }

    // Chia 5 mốc cố định: 100 / 80 / 60 / 40 / 20 (kèm độ trễ 0.05V chống nhảy vạch qua lại)
    int level = 20;
    if (v_bat >= 8.05f) {
        level = 100;
    } else if (v_bat >= 7.75f) {
        level = (last_quantized_level_ == 100 && v_bat >= 8.00f) ? 100 : 80;
    } else if (v_bat >= 7.45f) {
        level = (last_quantized_level_ == 80 && v_bat >= 7.70f) ? 80 : 60;
    } else if (v_bat >= 7.10f) {
        level = (last_quantized_level_ == 60 && v_bat >= 7.40f) ? 60 : 40;
    } else {
        level = (last_quantized_level_ == 40 && v_bat >= 7.05f) ? 40 : 20;
    }
    last_quantized_level_ = level;

    if (out_raw) *out_raw = avg_raw;
    if (out_v_gpio) *out_v_gpio = v_gpio;
    if (out_v_bat) *out_v_bat = v_bat;
    if (out_level_5step) *out_level_5step = level;
    return true;
}