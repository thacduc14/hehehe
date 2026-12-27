#include "aht20_bmp280.h"

#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <cstring>

static const char* TAG = "EnvSensor";

// Địa chỉ I2C
#define AHT20_I2C_ADDR  0x38
#define BMP280_I2C_ADDR 0x77 // Module thường dùng 0x76 (có thể 0x77 nếu đấu nối khác)

Aht20Bmp280Sensor::Aht20Bmp280Sensor(i2c_master_bus_handle_t bus_handle) 
    : bus_handle_(bus_handle) {
    
    // 1. Thêm thiết bị AHT20 vào Bus I2C
    i2c_device_config_t aht20_cfg = {};
    aht20_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    aht20_cfg.device_address = AHT20_I2C_ADDR;
    aht20_cfg.scl_speed_hz = 100000; // 100kHz
    if (i2c_master_bus_add_device(bus_handle_, &aht20_cfg, &aht20_handle_) == ESP_OK) {
        InitAHT20();
    } else {
        ESP_LOGE(TAG, "Failed to add AHT20 to I2C bus");
    }

    // 2. Thêm thiết bị BMP280 vào Bus I2C
    i2c_device_config_t bmp280_cfg = {};
    bmp280_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    bmp280_cfg.device_address = BMP280_I2C_ADDR;
    bmp280_cfg.scl_speed_hz = 400000; // 400kHz
    if (i2c_master_bus_add_device(bus_handle_, &bmp280_cfg, &bmp280_handle_) == ESP_OK) {
        InitBMP280();
    } else {
        ESP_LOGE(TAG, "Failed to add BMP280 to I2C bus");
    }
}

Aht20Bmp280Sensor::~Aht20Bmp280Sensor() {
    if (aht20_handle_) i2c_master_bus_rm_device(aht20_handle_);
    if (bmp280_handle_) i2c_master_bus_rm_device(bmp280_handle_);
}

bool Aht20Bmp280Sensor::Update() {
    bool ok_aht = ReadAHT20();
    bool ok_bmp = ReadBMP280();
    return ok_aht || ok_bmp;
}

void Aht20Bmp280Sensor::InitAHT20() {
    vTaskDelay(pdMS_TO_TICKS(40)); // Đợi cảm biến khởi động
    
    // Lệnh kiểm tra trạng thái
    uint8_t status;
    uint8_t cmd_status = 0x71;
    i2c_master_transmit_receive(aht20_handle_, &cmd_status, 1, &status, 1, -1);

    if ((status & 0x08) == 0) {
        // Gửi lệnh hiệu chuẩn (Calibrate) nếu chưa hiệu chuẩn
        uint8_t cal_cmd[] = {0xBE, 0x08, 0x00};
        i2c_master_transmit(aht20_handle_, cal_cmd, sizeof(cal_cmd), -1);
        vTaskDelay(pdMS_TO_TICKS(10));
        ESP_LOGI(TAG, "AHT20 Calibrated");
    } else {
        ESP_LOGI(TAG, "AHT20 already calibrated");
    }
}

bool Aht20Bmp280Sensor::ReadAHT20() {
    if (!aht20_handle_) return false;

    // Kích hoạt đo lường
    uint8_t measure_cmd[] = {0xAC, 0x33, 0x00};
    if (i2c_master_transmit(aht20_handle_, measure_cmd, sizeof(measure_cmd), -1) != ESP_OK) {
        return false;
    }

    // Đợi AHT20 đo xong (~80ms)
    vTaskDelay(pdMS_TO_TICKS(80));

    // Đọc 6 byte dữ liệu
    uint8_t data[6];
    if (i2c_master_receive(aht20_handle_, data, 6, -1) != ESP_OK) {
        return false;
    }

    // === BỘ LỌC CHỐNG NHIỄU VÀ BẢO VỆ DỮ LIỆU ===
    // Nếu cảm biến bị đụng tín hiệu I2C và trả về toàn bộ là 0x00
    // Byte trạng thái (data[0]) chuẩn phải luôn có bit 3 được bật (tức là >= 0x08)
    if (data[0] == 0x00 || data[0] == 0xFF) {
        // Trả về false ngay lập tức để GIỮ NGUYÊN nhiệt độ cũ, không bị nhảy -50
        return false; 
    }

    // Kiểm tra bit bận (Bit 7 của byte 0)
    if ((data[0] & 0x80) != 0) return false;

    // Tính toán độ ẩm
    uint32_t hum_raw = ((uint32_t)data[1] << 12) | ((uint32_t)data[2] << 4) | (data[3] >> 4);
    current_hum_ = ((float)hum_raw / 1048576.0f) * 100.0f;

    // Tính toán nhiệt độ
    uint32_t temp_raw = (((uint32_t)(data[3] & 0x0F)) << 16) | ((uint32_t)data[4] << 8) | data[5];
    current_temp_ = ((float)temp_raw / 1048576.0f) * 200.0f - 50.0f;

    return true;
}

void Aht20Bmp280Sensor::InitBMP280() {
    // 0. Reset cảm biến để xóa các lỗi cũ (Soft Reset)
    uint8_t reset_cmd[] = {0xE0, 0xB6};
    i2c_master_transmit(bmp280_handle_, reset_cmd, 2, -1);
    vTaskDelay(pdMS_TO_TICKS(50)); // Chờ BMP280 khởi động lại

    // 1. Đọc dữ liệu Calibration (Từ thanh ghi 0x88 đến 0xA1)
    uint8_t calib_reg = 0x88;
    uint8_t calib_data[24];
    if (i2c_master_transmit_receive(bmp280_handle_, &calib_reg, 1, calib_data, 24, -1) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to read BMP280 calibration (Sai dia chi 0x77 hoac dut day)");
        return;
    }

    // Gán dữ liệu bù trừ
    dig_T1 = (calib_data[1] << 8) | calib_data[0];
    dig_T2 = (calib_data[3] << 8) | calib_data[2];
    dig_T3 = (calib_data[5] << 8) | calib_data[4];
    dig_P1 = (calib_data[7] << 8) | calib_data[6];
    dig_P2 = (calib_data[9] << 8) | calib_data[8];
    dig_P3 = (calib_data[11] << 8) | calib_data[10];
    dig_P4 = (calib_data[13] << 8) | calib_data[12];
    dig_P5 = (calib_data[15] << 8) | calib_data[14];
    dig_P6 = (calib_data[17] << 8) | calib_data[16];
    dig_P7 = (calib_data[19] << 8) | calib_data[18];
    dig_P8 = (calib_data[21] << 8) | calib_data[20];
    dig_P9 = (calib_data[23] << 8) | calib_data[22];

    // 2. Cấu hình cảm biến đo liên tục (Normal mode)
    uint8_t config_cmd[] = {0xF5, 0xA0}; 
    i2c_master_transmit(bmp280_handle_, config_cmd, 2, -1);

    uint8_t meas_cmd[] = {0xF4, 0x27}; 
    i2c_master_transmit(bmp280_handle_, meas_cmd, 2, -1);
    
    ESP_LOGI(TAG, "BMP280 Initialized OK!");
}

bool Aht20Bmp280Sensor::ReadBMP280() {
    if (!bmp280_handle_) return false;

    // Đọc 6 byte dữ liệu thô từ thanh ghi 0xF7 (Press MSB)
    uint8_t reg = 0xF7;
    uint8_t data[6];
    if (i2c_master_transmit_receive(bmp280_handle_, &reg, 1, data, 6, -1) != ESP_OK) {
        return false;
    }

    int32_t adc_P = (data[0] << 12) | (data[1] << 4) | (data[2] >> 4);
    int32_t adc_T = (data[3] << 12) | (data[4] << 4) | (data[5] >> 4);

    // Thuật toán bù trừ nhiệt độ (Theo chuẩn của Bosch)
    int32_t var1, var2;
    var1 = ((((adc_T >> 3) - ((int32_t)dig_T1 << 1))) * ((int32_t)dig_T2)) >> 11;
    var2 = (((((adc_T >> 4) - ((int32_t)dig_T1)) * ((adc_T >> 4) - ((int32_t)dig_T1))) >> 12) * ((int32_t)dig_T3)) >> 14;
    t_fine = var1 + var2;
    // float bmp_temp = (t_fine * 5 + 128) >> 8;
    // bmp_temp /= 100.0f; // Chúng ta đã có Nhiệt độ từ AHT20 nên tạm ẩn nhiệt độ của BMP280

    // Thuật toán bù trừ Áp suất
    int64_t p;
    int64_t p_var1, p_var2;
    p_var1 = ((int64_t)t_fine) - 128000;
    p_var2 = p_var1 * p_var1 * (int64_t)dig_P6;
    p_var2 = p_var2 + ((p_var1 * (int64_t)dig_P5) << 17);
    p_var2 = p_var2 + (((int64_t)dig_P4) << 35);
    p_var1 = ((p_var1 * p_var1 * (int64_t)dig_P3) >> 8) + ((p_var1 * (int64_t)dig_P2) << 12);
    p_var1 = (((((int64_t)1) << 47) + p_var1)) * ((int64_t)dig_P1) >> 33;

    if (p_var1 == 0) return false; // Tránh lỗi chia cho 0

    p = 1048576 - adc_P;
    p = (((p << 31) - p_var2) * 3125) / p_var1;
    p_var1 = (((int64_t)dig_P9) * (p >> 13) * (p >> 13)) >> 25;
    p_var2 = (((int64_t)dig_P8) * p) >> 19;
    p = ((p + p_var1 + p_var2) >> 8) + (((int64_t)dig_P7) << 4);
    
    current_press_ = (float)p / 25600.0f; // Chuyển đổi về đơn vị hPa (Hecto Pascal)

    return true;
}