/*
#ifndef MAX30102_H
#define MAX30102_H

#include <cstdint>
#include <driver/i2c_master.h>
#include <esp_err.h>


 // MAX30102 driver for ESP-IDF v6.x.
 // Uses the I2C device handle created by CompactWifiBoardLCD.
 //
 // Keep the public API compatible with CompactWifiBoardLCD:
//   Update(), IsReady(), IsFingerDetected(), IsHeartRateValid(),
 //   IsSpO2Valid(), GetHeartRate(), GetSpO2().
 //
 // HR/SpO2 calculation uses the Maxim/SparkFun algorithm supplied in
//  spo2_algorithm.cc/.h. The algorithm itself is not modified here.
 // Results are for hobby/research use, not medical diagnosis.
 
class Max30102Sensor {
public:
    static constexpr uint8_t kDefaultAddress = 0x57;

    explicit Max30102Sensor(
        i2c_master_dev_handle_t max30102_handle,
        uint8_t led_current = 0x1F  // 31 = 50 mA
    );

    ~Max30102Sensor();

    Max30102Sensor(const Max30102Sensor&) = delete;
    Max30102Sensor& operator=(const Max30102Sensor&) = delete;

    bool IsReady() const { return ready_; }
    bool Update();

    bool IsFingerDetected() const { return finger_detected_; }
    bool IsHeartRateValid() const { return hr_valid_; }
    bool IsSpO2Valid() const { return spo2_valid_; }

    float GetHeartRate() const { return heart_rate_bpm_; }
    float GetSpO2() const { return spo2_percent_; }

private:
    void ProcessSample(uint32_t red, uint32_t ir);
    void RunMaximAlgorithm();
    void ResetMeasurementWindow();

    esp_err_t WriteReg(uint8_t reg, uint8_t value);
    esp_err_t ReadReg(uint8_t reg, uint8_t* value);

    // Owned by CompactWifiBoardLCD; this class must not delete it.
    i2c_master_dev_handle_t dev_handle_ = nullptr;
    bool ready_ = false;

    // DC estimate used only for finger-presence detection.
    float ir_dc_ = 0.0f;
    bool dc_initialized_ = false;
    bool finger_detected_ = false;
    static constexpr float kFingerPresentIrDcThreshold = 20000.0f;
    static constexpr float kDcAlpha = 1.0f / 32.0f;

    // Maxim algorithm expects 100 FIFO samples at 25 samples/second.
    static constexpr int32_t kAlgorithmBufferSize = 100;
    static constexpr int32_t kAlgorithmRefreshSamples = 25; // 25 new samples = 1 s
    uint32_t red_buffer_[kAlgorithmBufferSize] = {};
    uint32_t ir_buffer_[kAlgorithmBufferSize] = {};
    int32_t algorithm_buffer_count_ = 0;
    int32_t algorithm_new_samples_ = 0;

    int32_t algorithm_spo2_ = 0;
    int32_t algorithm_heart_rate_ = 0;
    int8_t algorithm_spo2_valid_ = 0;
    int8_t algorithm_hr_valid_ = 0;

    bool hr_valid_ = false;
    bool spo2_valid_ = false;
    float heart_rate_bpm_ = 0.0f;
    float spo2_percent_ = 0.0f;

    static constexpr int kSmoothingWindowSize = 5; 
    float hr_history_[kSmoothingWindowSize] = {0};
    float spo2_history_[kSmoothingWindowSize] = {0};
    int history_index_ = 0;
    int valid_history_count_ = 0;
};

#endif  // MAX30102_H
*/
#ifndef MAX30102_H
#define MAX30102_H

#include <cstdint>
#include <driver/i2c_master.h>
#include <esp_err.h>

class Max30102Sensor {
public:
    static constexpr uint8_t kDefaultAddress = 0x57;

    explicit Max30102Sensor(
        i2c_master_dev_handle_t max30102_handle,
        uint8_t led_current = 0x1F  // 31 = 50 mA
    );

    ~Max30102Sensor();

    Max30102Sensor(const Max30102Sensor&) = delete;
    Max30102Sensor& operator=(const Max30102Sensor&) = delete;

    bool IsReady() const { return ready_; }
    bool Update();
    bool ConfigureRegisters();

    bool IsFingerDetected() const { return finger_detected_; }
    bool IsHeartRateValid() const { return hr_valid_; }
    bool IsSpO2Valid() const { return spo2_valid_; }

    float GetHeartRate() const { return heart_rate_bpm_; }
    float GetSpO2() const { return spo2_percent_; }

private:
    void ProcessSample(uint32_t red, uint32_t ir);
    void RunMaximAlgorithm();
    void ResetMeasurementWindow();

    esp_err_t WriteReg(uint8_t reg, uint8_t value);
    esp_err_t ReadReg(uint8_t reg, uint8_t* value);

    i2c_master_dev_handle_t dev_handle_ = nullptr;
    uint8_t led_current_ = 0x1F;
    bool ready_ = false;
    int empty_fifo_streak_ = 0;
    int i2c_error_streak_ = 0;

    float ir_dc_ = 0.0f;
    bool dc_initialized_ = false;
    bool finger_detected_ = false;
    static constexpr float kFingerPresentIrDcThreshold = 20000.0f;
    static constexpr float kDcAlpha = 1.0f / 32.0f;

    static constexpr int32_t kAlgorithmBufferSize = 100;
    static constexpr int32_t kAlgorithmRefreshSamples = 25;
    uint32_t red_buffer_[kAlgorithmBufferSize] = {};
    uint32_t ir_buffer_[kAlgorithmBufferSize] = {};
    int32_t algorithm_buffer_count_ = 0;
    int32_t algorithm_new_samples_ = 0;

    int32_t algorithm_spo2_ = 0;
    int32_t algorithm_heart_rate_ = 0;
    int8_t algorithm_spo2_valid_ = 0;
    int8_t algorithm_hr_valid_ = 0;

    bool hr_valid_ = false;
    bool spo2_valid_ = false;
    float heart_rate_bpm_ = 0.0f;
    float spo2_percent_ = 0.0f;

    static constexpr int kSmoothingWindowSize = 5; 
    float hr_history_[kSmoothingWindowSize] = {0};
    float spo2_history_[kSmoothingWindowSize] = {0};
    int history_index_ = 0;
    int valid_history_count_ = 0;
};

#endif  // MAX30102_H