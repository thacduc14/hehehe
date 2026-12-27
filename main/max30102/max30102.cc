#include "max30102.h"
#include "spo2_heartrate.h"

#include <cstring>

#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <cmath>

#define TAG "Max30102Sensor"

namespace {
constexpr uint8_t REG_INTR_ENABLE_1 = 0x02;
constexpr uint8_t REG_INTR_ENABLE_2 = 0x03;
constexpr uint8_t REG_FIFO_WR_PTR = 0x04;
constexpr uint8_t REG_OVF_COUNTER = 0x05;
constexpr uint8_t REG_FIFO_RD_PTR = 0x06;
constexpr uint8_t REG_FIFO_DATA = 0x07;
constexpr uint8_t REG_FIFO_CONFIG = 0x08;
constexpr uint8_t REG_MODE_CONFIG = 0x09;
constexpr uint8_t REG_SPO2_CONFIG = 0x0A;
constexpr uint8_t REG_LED1_PA = 0x0C;  // RED
constexpr uint8_t REG_LED2_PA = 0x0D;  // IR
constexpr uint8_t REG_PART_ID = 0xFF;

static_assert(BUFFER_SIZE == 100, "MAX30102 buffer must match the Maxim algorithm");
static_assert(FreqS == 25, "FIFO averaging must produce 25 samples/second");

constexpr int kTimeoutMs = 100;
constexpr uint8_t kExpectedPartId = 0x15;

// The Maxim algorithm supplied in the ZIP uses FreqS=25 and BUFFER_SIZE=100.
// FIFO sample averaging must therefore be 4 at the configured 100 Hz rate.
constexpr uint8_t kFifoConfigSampleAverage4Rollover = 0x5F;
constexpr uint8_t kModeRedAndIr = 0x03;
constexpr uint8_t kSpo2Config4096nA100Hz411us = 0x27;

/*
// Plausibility gates only; these do not alter the Maxim calculation.
constexpr int32_t kMinValidHeartRateBpm = 40;
constexpr int32_t kMaxValidHeartRateBpm = 180;
constexpr int32_t kMinValidSpO2Percent = 70;
constexpr int32_t kMaxValidSpO2Percent = 100;
*/

// Chặn ngay các mẫu đếm nhầm sóng phụ (> 120) hoặc mất nhịp (< 55)
constexpr int32_t kMinValidHeartRateBpm = 55;
constexpr int32_t kMaxValidHeartRateBpm = 120;
constexpr int32_t kMinValidSpO2Percent = 90;
constexpr int32_t kMaxValidSpO2Percent = 100;

// Biến trạng thái cho bộ lọc Median + Kalman 1D
int g_warmup_skip = 0;
float g_kalman_hr = 0.0f;
float g_kalman_err = 10.0f;
}  // namespace

/*
Max30102Sensor::Max30102Sensor(
    i2c_master_dev_handle_t max30102_handle,
    uint8_t led_current
)
    : dev_handle_(max30102_handle) {
    if (dev_handle_ == nullptr) {
        ESP_LOGE(TAG, "MAX30102 device handle is NULL");
        return;
    }

    uint8_t part_id = 0;
    const esp_err_t part_err = ReadReg(REG_PART_ID, &part_id);
    if (part_err != ESP_OK || part_id != kExpectedPartId) {
        ESP_LOGW(TAG,
                 "PART_ID read=%s, value=0x%02X (expected 0x%02X); attempting initialization",
                 esp_err_to_name(part_err), part_id, kExpectedPartId);
    }

    // Reset the sensor, then clear FIFO pointers.
    if (WriteReg(REG_MODE_CONFIG, 0x40) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to request MAX30102 reset");
        return;
    }
    vTaskDelay(pdMS_TO_TICKS(10));

    const esp_err_t init_errors[] = {
        WriteReg(REG_INTR_ENABLE_1, 0x00),
        WriteReg(REG_INTR_ENABLE_2, 0x00),
        WriteReg(REG_FIFO_WR_PTR, 0x00),
        WriteReg(REG_OVF_COUNTER, 0x00),
        WriteReg(REG_FIFO_RD_PTR, 0x00),
        // Sample average = 4, FIFO rollover enabled.
        // 100 Hz raw rate / 4 = 25 FIFO samples per second.
        WriteReg(REG_FIFO_CONFIG, kFifoConfigSampleAverage4Rollover),
        WriteReg(REG_MODE_CONFIG, kModeRedAndIr),
        // ADC range 4096 nA, sample rate 100 Hz, pulse width 411 us (18-bit).
        WriteReg(REG_SPO2_CONFIG, kSpo2Config4096nA100Hz411us),
        WriteReg(REG_LED1_PA, led_current),
        WriteReg(REG_LED2_PA, led_current),
    };

    for (esp_err_t err : init_errors) {
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "MAX30102 register initialization failed: %s",
                     esp_err_to_name(err));
            return;
        }
    }

    ResetMeasurementWindow();
    ready_ = true;
    ESP_LOGI(TAG,
             "MAX30102 initialized (address=0x%02X, FIFO output=%d samples/s)",
             static_cast<unsigned int>(kDefaultAddress), FreqS);
}

Max30102Sensor::~Max30102Sensor() {
    // dev_handle_ belongs to CompactWifiBoardLCD; do not delete it here.
}
*/

Max30102Sensor::Max30102Sensor(
    i2c_master_dev_handle_t max30102_handle,
    uint8_t led_current
)
    : dev_handle_(max30102_handle),
      led_current_(led_current) {
    if (dev_handle_ == nullptr) {
        ESP_LOGE(TAG, "MAX30102 device handle is NULL");
        return;
    }

    uint8_t part_id = 0;
    const esp_err_t part_err = ReadReg(REG_PART_ID, &part_id);
    if (part_err != ESP_OK || part_id != kExpectedPartId) {
        ESP_LOGW(TAG,
                 "PART_ID read=%s, value=0x%02X (expected 0x%02X); attempting initialization",
                 esp_err_to_name(part_err), part_id, kExpectedPartId);
    }

    if (!ConfigureRegisters()) {
        ESP_LOGE(TAG, "MAX30102 initial register configuration failed");
        return;
    }

    ResetMeasurementWindow();
    ready_ = true;
    ESP_LOGI(TAG,
             "MAX30102 initialized (address=0x%02X, FIFO output=%d samples/s)",
             static_cast<unsigned int>(kDefaultAddress), FreqS);
}

Max30102Sensor::~Max30102Sensor() {
    // dev_handle_ belongs to CompactWifiBoardLCD; do not delete it here.
}

bool Max30102Sensor::ConfigureRegisters() {
    if (WriteReg(REG_MODE_CONFIG, 0x40) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to request MAX30102 reset");
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(10));

    const esp_err_t init_errors[] = {
        WriteReg(REG_INTR_ENABLE_1, 0x00),
        WriteReg(REG_INTR_ENABLE_2, 0x00),
        WriteReg(REG_FIFO_WR_PTR, 0x00),
        WriteReg(REG_OVF_COUNTER, 0x00),
        WriteReg(REG_FIFO_RD_PTR, 0x00),
        WriteReg(REG_FIFO_CONFIG, kFifoConfigSampleAverage4Rollover),
        WriteReg(REG_MODE_CONFIG, kModeRedAndIr),
        WriteReg(REG_SPO2_CONFIG, kSpo2Config4096nA100Hz411us),
        WriteReg(REG_LED1_PA, led_current_),
        WriteReg(REG_LED2_PA, led_current_),
    };

    for (esp_err_t err : init_errors) {
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "MAX30102 register initialization failed: %s",
                     esp_err_to_name(err));
            return false;
        }
    }
    return true;
}

esp_err_t Max30102Sensor::WriteReg(uint8_t reg, uint8_t value) {
    if (dev_handle_ == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }

    const uint8_t data[2] = {reg, value};
    return i2c_master_transmit(dev_handle_, data, sizeof(data), kTimeoutMs);
}

esp_err_t Max30102Sensor::ReadReg(uint8_t reg, uint8_t* value) {
    if (dev_handle_ == nullptr || value == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }

    return i2c_master_transmit_receive(
        dev_handle_, &reg, 1, value, 1, kTimeoutMs);
}

bool Max30102Sensor::Update() {
    if (!ready_) {
        return false;
    }
/*
    uint8_t wr_ptr = 0;
    uint8_t rd_ptr = 0;
    const esp_err_t wr_err = ReadReg(REG_FIFO_WR_PTR, &wr_ptr);
    const esp_err_t rd_err = ReadReg(REG_FIFO_RD_PTR, &rd_ptr);
    if (wr_err != ESP_OK || rd_err != ESP_OK) {
        ESP_LOGW(TAG, "FIFO pointer read failed: WR=%s RD=%s",
                 esp_err_to_name(wr_err), esp_err_to_name(rd_err));
        return false;
    }

    // FIFO pointers are 5-bit counters (32 entries).
    int available = (static_cast<int>(wr_ptr) - static_cast<int>(rd_ptr)) & 0x1F;
    if (available <= 0) {
        return true;  // No new sample is not an I2C error.
    }
    if (available > 32) {
        available = 32;
    }
*/

    uint8_t wr_ptr = 0;
    uint8_t rd_ptr = 0;
    const esp_err_t wr_err = ReadReg(REG_FIFO_WR_PTR, &wr_ptr);
    const esp_err_t rd_err = ReadReg(REG_FIFO_RD_PTR, &rd_ptr);
    if (wr_err != ESP_OK || rd_err != ESP_OK) {
        i2c_error_streak_++;
        ESP_LOGW(TAG, "FIFO pointer read failed: WR=%s RD=%s",
                 esp_err_to_name(wr_err), esp_err_to_name(rd_err));
        if (i2c_error_streak_ >= 3) {
            if (ConfigureRegisters()) {
                i2c_error_streak_ = 0;
                empty_fifo_streak_ = 0;
            }
        }
        return false;
    }
    i2c_error_streak_ = 0;

    int available = (static_cast<int>(wr_ptr) - static_cast<int>(rd_ptr)) & 0x1F;
    if (available <= 0) {
        uint8_t ovf = 0;
        if (ReadReg(REG_OVF_COUNTER, &ovf) == ESP_OK && ovf > 0) {
            available = 32;
        } else {
            empty_fifo_streak_++;
            // Nếu 3 lần liên tiếp (300ms) không có mẫu mới -> Kiểm tra xem LED có bị tắt về 0 không
            if (empty_fifo_streak_ >= 3) {
                uint8_t mode = 0, led1 = 0;
                ReadReg(REG_MODE_CONFIG, &mode);
                ReadReg(REG_LED1_PA, &led1);

                if (mode != kModeRedAndIr || led1 != led_current_ || empty_fifo_streak_ >= 5) {
                    ESP_LOGW(TAG, "MAX30102 LED reset detected (MODE=0x%02X, LED1=0x%02X). Auto-recovering...",
                             mode, led1);
                    if (ConfigureRegisters()) {
                        finger_detected_ = false;
                        dc_initialized_ = false;
                        ResetMeasurementWindow();
                    }
                }
                empty_fifo_streak_ = 0;
            }
            return true;
        }
    }
    empty_fifo_streak_ = 0;
    if (available > 32) {
        available = 32;
    }

    // Each dual-channel FIFO sample is 3 bytes RED + 3 bytes IR.
    uint8_t reg = REG_FIFO_DATA;
    uint8_t rx[32 * 6];
    const size_t bytes_to_read = static_cast<size_t>(available) * 6;
    const esp_err_t err = i2c_master_transmit_receive(
        dev_handle_, &reg, 1, rx, bytes_to_read, kTimeoutMs);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "FIFO read failed: %s (available=%d)",
                 esp_err_to_name(err), available);
        return false;
    }

    for (int i = 0; i < available; ++i) {
        const uint8_t* sample = &rx[i * 6];
        
        // Ép kiểu an toàn sang uint32_t TRƯỚC khi dịch bit để chống tràn
        uint32_t red = (static_cast<uint32_t>(sample[0]) << 16) |
                       (static_cast<uint32_t>(sample[1]) << 8)  |
                        static_cast<uint32_t>(sample[2]);
                        
        uint32_t ir =  (static_cast<uint32_t>(sample[3]) << 16) |
                       (static_cast<uint32_t>(sample[4]) << 8)  |
                        static_cast<uint32_t>(sample[5]);

        // Mask chuẩn 18-bit (0x03FFFF) để loại bỏ các bit cảnh báo/bit rác ở đầu
        red &= 0x03FFFF;  
        ir  &= 0x03FFFF;
        
        ProcessSample(red, ir);
    }

    return true;
}

void Max30102Sensor::ResetMeasurementWindow() {
    algorithm_buffer_count_ = 0;
    algorithm_new_samples_ = 0;
    algorithm_spo2_ = 0;
    algorithm_heart_rate_ = 0;
    algorithm_spo2_valid_ = 0;
    algorithm_hr_valid_ = 0;
    hr_valid_ = false;
    spo2_valid_ = false;
    heart_rate_bpm_ = 0.0f;
    spo2_percent_ = 0.0f;
    history_index_ = 0;
    valid_history_count_ = 0;
    g_warmup_skip = 0;
    g_kalman_hr = 0.0f;
    g_kalman_err = 10.0f;
}

void Max30102Sensor::RunMaximAlgorithm() {
    vTaskDelay(pdMS_TO_TICKS(1));

    maxim_heart_rate_and_oxygen_saturation(
        ir_buffer_, kAlgorithmBufferSize,
        red_buffer_,
        &algorithm_spo2_, &algorithm_spo2_valid_,
        &algorithm_heart_rate_, &algorithm_hr_valid_);

    bool raw_hr_ok = (algorithm_hr_valid_ == 1 &&
                      algorithm_heart_rate_ >= kMinValidHeartRateBpm &&
                      algorithm_heart_rate_ <= kMaxValidHeartRateBpm);

    bool raw_spo2_ok = (algorithm_spo2_valid_ == 1 &&
                        algorithm_spo2_ >= kMinValidSpO2Percent &&
                        algorithm_spo2_ <= kMaxValidSpO2Percent);

    if (raw_hr_ok && raw_spo2_ok) {
        // 1. Bỏ qua 2 nhịp đầu tiên lúc mới đặt ngón tay (tín hiệu đang bị chói)
        if (g_warmup_skip < 2) {
            g_warmup_skip++;
            ESP_LOGI(TAG, "Maxim warmup skip (%d/2): raw HR=%ld",
                     g_warmup_skip, static_cast<long>(algorithm_heart_rate_));
            return;
        }

        // 2. Kẹp bớt độ vọt nếu 1 mẫu đơn lẻ nhảy cách quá 15 BPM so với nền hiện tại
        float in_hr = static_cast<float>(algorithm_heart_rate_);
        if (g_kalman_hr > 0.0f && std::fabs(in_hr - g_kalman_hr) > 15.0f) {
            in_hr = g_kalman_hr + ((in_hr > g_kalman_hr) ? 6.0f : -6.0f);
        }

        // 3. Lưu vào cửa sổ xoay vòng
        hr_history_[history_index_] = in_hr;
        spo2_history_[history_index_] = static_cast<float>(algorithm_spo2_);
        history_index_ = (history_index_ + 1) % kSmoothingWindowSize;
        if (valid_history_count_ < kSmoothingWindowSize) {
            valid_history_count_++;
        }

        // 4. Lọc Trung vị (Median Filter) để loại bỏ hoàn toàn các đỉnh nhọn
        float sorted_hr[kSmoothingWindowSize];
        float spo2_sum = 0.0f;
        for (int i = 0; i < valid_history_count_; i++) {
            sorted_hr[i] = hr_history_[i];
            spo2_sum += spo2_history_[i];
        }
        for (int i = 0; i < valid_history_count_ - 1; i++) {
            for (int j = i + 1; j < valid_history_count_; j++) {
                if (sorted_hr[i] > sorted_hr[j]) {
                    float tmp = sorted_hr[i];
                    sorted_hr[i] = sorted_hr[j];
                    sorted_hr[j] = tmp;
                }
            }
        }
        float median_hr = sorted_hr[valid_history_count_ / 2];

        // 5. Lọc Kalman 1D + Giới hạn bước nhảy tối đa ±2.0 BPM/giây
        if (g_kalman_hr == 0.0f) {
            g_kalman_hr = median_hr;
        } else {
            constexpr float kQ = 0.6f; // Độ biến thiên tự nhiên của nhịp tim
            constexpr float kR = 5.0f; // Nhiễu lượng tử hóa của thuật toán Maxim
            g_kalman_err += kQ;
            float k_gain = g_kalman_err / (g_kalman_err + kR);
            float next_hr = g_kalman_hr + k_gain * (median_hr - g_kalman_hr);
            g_kalman_err = (1.0f - k_gain) * g_kalman_err;

            float diff = next_hr - g_kalman_hr;
            if (diff > 2.0f) diff = 2.0f;
            if (diff < -2.0f) diff = -2.0f;
            g_kalman_hr += diff;
        }

        heart_rate_bpm_ = std::round(g_kalman_hr);
        spo2_percent_ = std::round(spo2_sum / valid_history_count_);
    }

    // Khi đã gom đủ từ 3 mẫu sạch trở lên, giữ trạng thái valid ổn định (không bị mất khi lỡ có 1 mẫu -999)
    hr_valid_ = (valid_history_count_ >= 3);
    spo2_valid_ = (valid_history_count_ >= 3);

    ESP_LOGI(TAG,
             "Maxim raw: HR=%ld, SpO2=%ld | Smoothed: HR=%.0f BPM, SpO2=%.0f%%",
             static_cast<long>(algorithm_heart_rate_),
             static_cast<long>(algorithm_spo2_),
             heart_rate_bpm_,
             spo2_percent_);
}

void Max30102Sensor::ProcessSample(uint32_t red, uint32_t ir) {
    const float ir_value = static_cast<float>(ir);
    if (!dc_initialized_) {
        ir_dc_ = ir_value;
        dc_initialized_ = true;
    } else {
        ir_dc_ += (ir_value - ir_dc_) * kDcAlpha;
    }

    finger_detected_ = ir_dc_ > kFingerPresentIrDcThreshold;
    if (!finger_detected_) {
        ResetMeasurementWindow();
        return;
    }

    if (algorithm_buffer_count_ < kAlgorithmBufferSize) {
        red_buffer_[algorithm_buffer_count_] = red;
        ir_buffer_[algorithm_buffer_count_] = ir;
        ++algorithm_buffer_count_;

        if (algorithm_buffer_count_ == kAlgorithmBufferSize) {
            RunMaximAlgorithm();
            algorithm_new_samples_ = 0;
        }
        return;
    }

    // Keep the newest 100 samples. Recalculate after every 25 new FIFO samples
    // (about one second), matching the integration example in the ZIP.
    std::memmove(red_buffer_, red_buffer_ + 1,
                 (kAlgorithmBufferSize - 1) * sizeof(red_buffer_[0]));
    std::memmove(ir_buffer_, ir_buffer_ + 1,
                 (kAlgorithmBufferSize - 1) * sizeof(ir_buffer_[0]));
    red_buffer_[kAlgorithmBufferSize - 1] = red;
    ir_buffer_[kAlgorithmBufferSize - 1] = ir;
    ++algorithm_new_samples_;

    if (algorithm_new_samples_ >= kAlgorithmRefreshSamples) {
        algorithm_new_samples_ = 0;
        RunMaximAlgorithm();
    }
}
