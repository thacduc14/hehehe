#ifndef SENSORMANAGER_H
#define SENSORMANAGER_H

#include <cstdint>

#include <driver/gpio.h>
#include <driver/i2c_master.h>
#include <esp_err.h>

/*
 * Driver cam bien nhiet do hong ngoai MLX90614.
 * Su dung I2C master bus da duoc khoi tao boi board.
 */

class Mlx90614Sensor {
public:
    static constexpr uint8_t kDefaultAddress = 0x5A;
    float GetLastObjectTemp() const;
    // Su dung I2C bus va device handle da duoc khoi tao ben ngoai.
    explicit Mlx90614Sensor(
        i2c_master_dev_handle_t mlx90614_handle
    );

    ~Mlx90614Sensor();

    Mlx90614Sensor(const Mlx90614Sensor&) = delete;
    Mlx90614Sensor& operator=(const Mlx90614Sensor&) = delete;

    // true neu handle cam bien hop le
    bool IsReady() const {
        return mlx90614_handle_ != nullptr;
    }

    // Nhiet do moi truong (do C)
    esp_err_t ReadAmbientTemp(float* temp_c);

    // Nhiet do vat the (do C)
    esp_err_t ReadObjectTemp(float* temp_c);

    // Nhiet do vat the, trung binh nhieu mau
    esp_err_t ReadObjectTempAveraged(float* temp_c,int samples = 5,int delay_ms = 30);

    // Thêm khai báo này vào class Mlx90614Sensor trong sensormanager.h
    esp_err_t ReadEstimatedBodyTemp(float* temp_c, int samples = 12, int delay_ms = 500);

private:
    esp_err_t ReadTemp(
        uint8_t reg,
        float* temp_c
    );

    i2c_master_dev_handle_t mlx90614_handle_ = nullptr;
    float last_object_temp_c_ = 0.0f;
};

#endif  // SENSORMANAGER_H