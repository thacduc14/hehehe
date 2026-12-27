#pragma once

#include "driver/i2c_master.h"
#include <esp_err.h>

class Aht20Bmp280Sensor {
public:
    // Khởi tạo cảm biến với I2C Bus Handle đã cấu hình
    Aht20Bmp280Sensor(i2c_master_bus_handle_t bus_handle);
    ~Aht20Bmp280Sensor();

    // Cập nhật dữ liệu từ 2 cảm biến (Sẽ được gọi mỗi giây trong Task)
    bool Update();

    // Lấy các thông số (đã cập nhật)
    float GetTemperature() const { return current_temp_; }
    float GetHumidity() const { return current_hum_; }
    float GetPressure() const { return current_press_; }

private:
    i2c_master_bus_handle_t bus_handle_;
    i2c_master_dev_handle_t aht20_handle_ = nullptr;
    i2c_master_dev_handle_t bmp280_handle_ = nullptr;

    float current_temp_ = 0.0f;
    float current_hum_ = 0.0f;
    float current_press_ = 0.0f;

    // Các biến lưu thông số bù trừ (Calibration) của BMP280
    uint16_t dig_T1;
    int16_t  dig_T2, dig_T3;
    uint16_t dig_P1;
    int16_t  dig_P2, dig_P3, dig_P4, dig_P5, dig_P6, dig_P7, dig_P8, dig_P9;
    int32_t  t_fine;

    // Các hàm phụ trợ
    void InitAHT20();
    void InitBMP280();
    bool ReadAHT20();
    bool ReadBMP280();
};