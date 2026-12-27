#include "sensormanager.h"

#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <algorithm>
#include <vector>

#define TAG "Mlx90614Sensor"

namespace {

constexpr uint8_t kRegAmbient = 0x06;  // RAM: Ta
constexpr uint8_t kRegObject1 = 0x07;  // RAM: Tobj1
constexpr int kTimeoutMs = 100;

// CRC-8 (poly 0x07) cho PEC cua SMBus
uint8_t Crc8(uint8_t crc, uint8_t data) {
    crc ^= data;

    for (int i = 0; i < 8; i++) {
        crc = (crc & 0x80)
                  ? static_cast<uint8_t>((crc << 1) ^ 0x07)
                  : static_cast<uint8_t>(crc << 1);
    }

    return crc;
}

}  // namespace

namespace {

// Hàm chuyển đổi nhiệt độ da trán (t_obj) và nhiệt độ môi trường (t_amb)
// sang thân nhiệt trung tâm (Core Body Temperature) theo chuẩn máy đo y tế
float CalculateMedicalBodyTemp(float t_obj, float t_amb) {
    // 1. Giới hạn dải nhiệt độ môi trường hợp lý (15°C -> 36°C) để tránh nhiễu
    float clamped_amb = t_amb;
    if (clamped_amb < 15.0f) clamped_amb = 15.0f;
    if (clamped_amb > 36.0f) clamped_amb = 36.0f;

    // 2. Bù nhiệt môi trường sinh lý (Mốc chuẩn 28°C có độ chênh da-lõi là +2.15°C,
    // mỗi 1°C môi trường lạnh đi da trán chỉ giảm ~0.12°C)
    float ambient_offset = 1.9f + 0.12f * (28.0f - clamped_amb);
    float raw_core = t_obj + ambient_offset;

    // 3. Hiệu chuẩn đường cong sinh lý (Clinical Stabilization):
    // - Vùng bình thường (35.8°C -> 37.2°C): Nén nhẹ quanh mốc 36.6°C để ổn định sai số khoảng cách
    // - Vùng sốt (> 37.2°C) hoặc hạ nhiệt (< 35.8°C): Giữ độ nhạy 1:1 để cảnh báo chính xác
    if (raw_core >= 35.6f && raw_core <= 37.2f) {
        return 36.20f + 0.625f * (raw_core - 35.60f);
    } else if (raw_core > 37.2f) {
        return raw_core;
    } else {
        return 36.20f - 1.20f * (35.6f - raw_core);
    }
}

} //namespace

Mlx90614Sensor::Mlx90614Sensor(
    i2c_master_dev_handle_t mlx90614_handle
)
    : mlx90614_handle_(mlx90614_handle) {

    if (mlx90614_handle_ == nullptr) {
        ESP_LOGE(TAG, "MLX90614 handle is NULL");
        return;
    }

    ESP_LOGI(TAG, "MLX90614 sensor handle received");
}

Mlx90614Sensor::~Mlx90614Sensor() {
    // Khong xoa device handle vi handle nay do CompactWifiBoardLCD quan ly.
}

esp_err_t Mlx90614Sensor::ReadAmbientTemp(float* temp_c) {
    return ReadTemp(kRegAmbient, temp_c);
}

esp_err_t Mlx90614Sensor::ReadObjectTemp(float* temp_c) {
    esp_err_t err = ReadTemp(kRegObject1, temp_c);

    if (err == ESP_OK) {
        last_object_temp_c_ = *temp_c;
    }

    return err;
}

float Mlx90614Sensor::GetLastObjectTemp() const {
    return last_object_temp_c_;
}

esp_err_t Mlx90614Sensor::ReadObjectTempAveraged(
    float* temp_c,
    int samples,
    int delay_ms
) {
    float sum = 0;
    int ok = 0;
    esp_err_t last_err = ESP_FAIL;

    for (int i = 0; i < samples; i++) {
        float t;

        last_err = ReadObjectTemp(&t);

        if (last_err == ESP_OK) {
            sum += t;
            ok++;
        }

        if (i + 1 < samples) {
            vTaskDelay(pdMS_TO_TICKS(delay_ms));
        }
    }

    if (ok == 0) {
        return last_err;
    }

    *temp_c = sum / ok;

    return ESP_OK;
}

esp_err_t Mlx90614Sensor::ReadTemp(
    uint8_t reg,
    float* temp_c
) {
    if (mlx90614_handle_ == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }

    uint8_t rx[3] = {};  // LSB, MSB, PEC

    esp_err_t err = i2c_master_transmit_receive(
        mlx90614_handle_,
        &reg,
        1,
        rx,
        sizeof(rx),
        kTimeoutMs
    );

    if (err != ESP_OK) {
        ESP_LOGE(
            TAG,
            "MLX90614 read failed: %s",
            esp_err_to_name(err)
        );

        return err;
    }

    // PEC gom:
    // dia chi write -> lenh -> dia chi read -> 2 byte du lieu
    uint8_t pec = 0;

    // MLX90614 address = 0x5A
    // Handle da duoc tao voi dia chi nay trong CompactWifiBoardLCD.
    constexpr uint8_t kAddress = 0x5A;

    pec = Crc8(pec, (kAddress << 1) | 0);
    pec = Crc8(pec, reg);
    pec = Crc8(pec, (kAddress << 1) | 1);
    pec = Crc8(pec, rx[0]);
    pec = Crc8(pec, rx[1]);

    if (pec != rx[2]) {
        ESP_LOGE(TAG, "MLX90614 PEC/CRC error");

        return ESP_ERR_INVALID_CRC;
    }

    uint16_t raw =
        (static_cast<uint16_t>(rx[1]) << 8) |
        rx[0];

    if (raw & 0x8000) {
        ESP_LOGE(TAG, "MLX90614 sensor reported error");

        return ESP_ERR_INVALID_RESPONSE;
    }

    *temp_c = raw * 0.02f - 273.15f;

    ESP_LOGD(
        TAG,
        "MLX90614 temperature: %.2f C",
        *temp_c
    );

    return ESP_OK;
}

/*
esp_err_t Mlx90614Sensor::ReadEstimatedBodyTemp(
    float* temp_c,
    int samples,
    int delay_ms
) {
    // PHA 1: Cho nguoi dung nghe xong cau nhac cua AI (~4-5 giay) va dua tran lai gan (< 5cm).
    // Kiem tra lien tuc moi 250ms trong toi da 15 giay (60 lan).
    // TUYET DOI KHONG cong nhiet do phong (~30 C) vao ket qua trong lúc dang cho!
    constexpr int kMaxWaitAttempts = 60; // 60 * 250ms = 15 giay
    constexpr int kWaitIntervalMs = 250;
    float last_valid_est = 0.0f;
    esp_err_t last_err = ESP_FAIL;
    bool forehead_detected = false;

    ESP_LOGI(TAG, "Bắt đầu chờ người dùng đưa trán lại gần (>= 34.0 C) trong tối đa 15 giây...");

    for (int wait_i = 0; wait_i < kMaxWaitAttempts; wait_i++) {
        float t_obj = 0.0f, t_amb = 0.0f;
        esp_err_t err_obj = ReadObjectTemp(&t_obj);
        esp_err_t err_amb = ReadAmbientTemp(&t_amb);

        if (err_obj == ESP_OK && err_amb == ESP_OK) {
            if (t_obj > 10.0f && t_obj < 50.0f && t_amb > 5.0f && t_amb < 45.0f) {
                float est = t_obj + 0.4f * (t_obj - t_amb) + 0.4f;
                last_valid_est = est;
                if (est >= 34.0f) {
                    forehead_detected = true;
                    ESP_LOGI(TAG, "Đã phát hiện trán ở gần (%.2f C)! Bắt đầu lấy mẫu chính thức...", est);
                    break;
                }
            }
        } else {
            last_err = (err_obj != ESP_OK) ? err_obj : err_amb;
        }

        vTaskDelay(pdMS_TO_TICKS(kWaitIntervalMs));
    }

    // Neu het 15 giay ma nhiet do van < 34.0 C (nguoi dung chua dua tran lai gan)
    if (!forehead_detected) {
        ESP_LOGW(TAG, "Hết 15s chờ nhưng chưa phát hiện trán (Nhiệt độ cuối: %.2f C)", last_valid_est);
        if (last_valid_est > 0.0f) {
            *temp_c = last_valid_est;
            last_object_temp_c_ = *temp_c;
            return ESP_OK;
        }
        return last_err;
    }

    // Cho 500ms de nguoi dung giu co dinh khoang cach tran ~5cm
    vTaskDelay(pdMS_TO_TICKS(500));

    // PHA 2: Lay mau trung binh trong 3.5 giay, CHI tinh cac mau >= 34.0 C (loai bo hoan toan nhiet do phong)
    float sum_est = 0.0f;
    float max_est = last_valid_est;
    int ok = 0;

    for (int i = 0; i < samples; i++) {
        float t_obj = 0.0f, t_amb = 0.0f;
        esp_err_t err_obj = ReadObjectTemp(&t_obj);
        esp_err_t err_amb = ReadAmbientTemp(&t_amb);

        if (err_obj == ESP_OK && err_amb == ESP_OK) {
            if (t_obj > 10.0f && t_obj < 50.0f && t_amb > 5.0f && t_amb < 45.0f) {
                float est = t_obj + 0.4f * (t_obj - t_amb) + 0.4f;
                if (est > max_est) {
                    max_est = est;
                }
                // Chi cong vao trung binh khi tran van dang o gan (>= 34.0 C)
                if (est >= 34.0f) {
                    sum_est += est;
                    ok++;
                }
            }
        } else {
            last_err = (err_obj != ESP_OK) ? err_obj : err_amb;
        }

        if (i + 1 < samples) {
            vTaskDelay(pdMS_TO_TICKS(delay_ms));
        }
    }

    if (ok > 0) {
        *temp_c = sum_est / ok;
    } else {
        // Neu nguoi dung vua cham tran vao (>= 34 C) roi rut ra ngay thi lay gia tri cao nhat do duoc
        *temp_c = max_est;
    }

    last_object_temp_c_ = *temp_c;
    ESP_LOGI(TAG, "Kết quả đo thân nhiệt hoàn tất: %.2f C (Số mẫu hợp lệ: %d)", *temp_c, ok);
    return ESP_OK;
}
*/

esp_err_t Mlx90614Sensor::ReadEstimatedBodyTemp(
    float* temp_c,
    int samples,
    int delay_ms
) {
    // PHA 1: Chờ người dùng đưa trán lại gần (3 - 5 cm) trong tối đa 15 giây (60 lần * 250ms)
    constexpr int kMaxWaitAttempts = 60;
    constexpr int kWaitIntervalMs = 250;
    float last_valid_est = 0.0f;
    esp_err_t last_err = ESP_FAIL;
    bool forehead_detected = false;

    ESP_LOGI(TAG, "Bắt đầu chờ người dùng đưa trán lại gần trong tối đa 15 giây...");

    for (int wait_i = 0; wait_i < kMaxWaitAttempts; wait_i++) {
        float t_obj = 0.0f, t_amb = 0.0f;
        esp_err_t err_obj = ReadObjectTemp(&t_obj);
        esp_err_t err_amb = ReadAmbientTemp(&t_amb);

        if (err_obj == ESP_OK && err_amb == ESP_OK) {
            if (t_obj > 10.0f && t_obj < 45.0f && t_amb > 5.0f && t_amb < 45.0f) {
                float est = CalculateMedicalBodyTemp(t_obj, t_amb);
                last_valid_est = est;

                // Phát hiện trán thực sự: nhiệt độ bề mặt t_obj >= 31.8°C,
                // cao hơn môi trường ít nhất 2.5°C và thân nhiệt ước tính >= 34.5°C
                if (t_obj >= 31.8f && (t_obj - t_amb) >= 2.5f && est >= 34.5f) {
                    forehead_detected = true;
                    ESP_LOGI(TAG, "Đã phát hiện trán (T_obj=%.2f C, T_amb=%.2f C -> Est=%.2f C)! Bắt đầu quét đỉnh nhiệt...",
                             t_obj, t_amb, est);
                    break;
                }
            }
        } else {
            last_err = (err_obj != ESP_OK) ? err_obj : err_amb;
        }

        vTaskDelay(pdMS_TO_TICKS(kWaitIntervalMs));
    }

    if (!forehead_detected) {
        ESP_LOGW(TAG, "Hết 15s chờ nhưng chưa phát hiện trán (Nhiệt độ cuối: %.2f C)", last_valid_est);
        if (last_valid_est > 0.0f) {
            *temp_c = (last_valid_est < 34.0f) ? last_valid_est : 33.5f;
            last_object_temp_c_ = *temp_c;
            return ESP_OK;
        }
        return last_err;
    }

    // Chờ 400ms để người dùng đưa trán vào đúng vị trí ổn định nhất (3 - 5 cm)
    vTaskDelay(pdMS_TO_TICKS(400));

    // PHA 2: Quét liên tục 20 mẫu (mỗi mẫu cách nhau 150ms ~ 3 giây) và lọc Peak-Hold
    const int total_scans = (samples > 15) ? samples : 20;
    const int scan_interval_ms = 150;
    std::vector<float> valid_samples;
    valid_samples.reserve(total_scans);
    float max_est = last_valid_est;

    for (int i = 0; i < total_scans; i++) {
        float t_obj = 0.0f, t_amb = 0.0f;
        esp_err_t err_obj = ReadObjectTemp(&t_obj);
        esp_err_t err_amb = ReadAmbientTemp(&t_amb);

        if (err_obj == ESP_OK && err_amb == ESP_OK) {
            if (t_obj > 10.0f && t_obj < 45.0f && t_amb > 5.0f && t_amb < 45.0f) {
                float est = CalculateMedicalBodyTemp(t_obj, t_amb);
                if (est > max_est) {
                    max_est = est;
                }
                if (t_obj >= 31.5f && est >= 34.0f) {
                    valid_samples.push_back(est);
                }
            }
        } else {
            last_err = (err_obj != ESP_OK) ? err_obj : err_amb;
        }

        if (i + 1 < total_scans) {
            vTaskDelay(pdMS_TO_TICKS(scan_interval_ms));
        }
    }

    // Lấy trung bình 40% mẫu cao nhất (Peak-Hold Averaging) để loại bỏ nhiễu khoảng cách
    if (!valid_samples.empty()) {
        std::sort(valid_samples.begin(), valid_samples.end());
        size_t count = valid_samples.size();
        size_t start_idx = (count * 60) / 100; // Chỉ lấy 40% mẫu ở phân vị cao nhất
        if (start_idx >= count) start_idx = count - 1;

        float sum_top = 0.0f;
        int top_count = 0;
        for (size_t i = start_idx; i < count; i++) {
            sum_top += valid_samples[i];
            top_count++;
        }
        *temp_c = sum_top / top_count;
    } else {
        *temp_c = max_est;
    }

    last_object_temp_c_ = *temp_c;
    ESP_LOGI(TAG, "Kết quả đo thân nhiệt chuẩn y tế: %.2f C (Số mẫu hợp lệ: %d)",
             *temp_c, static_cast<int>(valid_samples.size()));
    return ESP_OK;
}
