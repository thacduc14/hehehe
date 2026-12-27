#include "wifi_board.h"
#include "codecs/no_audio_codec.h"
#include "display/lcd_display.h"
#include "system_reset.h"
#include "application.h"
#include "button.h"
#include "config.h"
#include "mcp_server.h"
#include "lamp_controller.h"
#include "led/single_led.h"
#include "sensor/sensormanager.h"
#include "max30102/max30102.h"
#include "max30102/spo2_heartrate.h"
#include "aht20+bmp280/aht20_bmp280.h"
#include "mp135/mp135.h"

#include <esp_log.h>
#include <driver/i2c_master.h>
#include <esp_lcd_panel_vendor.h>
#include <esp_lcd_panel_io.h>
#include <esp_lcd_panel_ops.h>
#include <driver/spi_common.h>
#include <driver/uart.h>
#include <esp_http_client.h>
#include <esp_crt_bundle.h>
#include <sys/time.h>
#define FIREBASE_HISTORY_URL "....."
#include <cstring>
#include <string>
#include <cstdio>
#include <stdexcept>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <new>

#if defined(LCD_TYPE_ILI9341_SERIAL)
#include "esp_lcd_ili9341.h"
#endif

#if defined(LCD_TYPE_GC9A01_SERIAL)
#include "esp_lcd_gc9a01.h"
static const gc9a01_lcd_init_cmd_t gc9107_lcd_init_cmds[] = {
    //  {cmd, { data }, data_size, delay_ms}
    {0xfe, (uint8_t[]){0x00}, 0, 0},
    {0xef, (uint8_t[]){0x00}, 0, 0},
    {0xb0, (uint8_t[]){0xc0}, 1, 0},
    {0xb1, (uint8_t[]){0x80}, 1, 0},
    {0xb2, (uint8_t[]){0x27}, 1, 0},
    {0xb3, (uint8_t[]){0x13}, 1, 0},
    {0xb6, (uint8_t[]){0x19}, 1, 0},
    {0xb7, (uint8_t[]){0x05}, 1, 0},
    {0xac, (uint8_t[]){0xc8}, 1, 0},
    {0xab, (uint8_t[]){0x0f}, 1, 0},
    {0x3a, (uint8_t[]){0x05}, 1, 0},
    {0xb4, (uint8_t[]){0x04}, 1, 0},
    {0xa8, (uint8_t[]){0x08}, 1, 0},
    {0xb8, (uint8_t[]){0x08}, 1, 0},
    {0xea, (uint8_t[]){0x02}, 1, 0},
    {0xe8, (uint8_t[]){0x2A}, 1, 0},
    {0xe9, (uint8_t[]){0x47}, 1, 0},
    {0xe7, (uint8_t[]){0x5f}, 1, 0},
    {0xc6, (uint8_t[]){0x21}, 1, 0},
    {0xc7, (uint8_t[]){0x15}, 1, 0},
    {0xf0,
    (uint8_t[]){0x1D, 0x38, 0x09, 0x4D, 0x92, 0x2F, 0x35, 0x52, 0x1E, 0x0C,
                0x04, 0x12, 0x14, 0x1f},
    14, 0},
    {0xf1,
    (uint8_t[]){0x16, 0x40, 0x1C, 0x54, 0xA9, 0x2D, 0x2E, 0x56, 0x10, 0x0D,
                0x0C, 0x1A, 0x14, 0x1E},
    14, 0},
    {0xf4, (uint8_t[]){0x00, 0x00, 0xFF}, 3, 0},
    {0xba, (uint8_t[]){0xFF, 0xFF}, 2, 0},
};
#endif
 
#define TAG "CompactWifiBoardLCD"

class CompactWifiBoardLCD : public WifiBoard {
private:
 
    Button boot_button_;
    LcdDisplay* display_;
    i2c_master_bus_handle_t i2c_bus_handle_ = nullptr; //max30102
    i2c_master_bus_handle_t i2c_bus_handle_1_ = nullptr; //mlx90614+aht20
    i2c_master_dev_handle_t max30102_handle_ = nullptr;
    i2c_master_dev_handle_t mlx90614_handle_ = nullptr;
    Aht20Bmp280Sensor* env_sensor_ = nullptr;
    Max30102Sensor* max30102_sensor_ = nullptr;
    Mlx90614Sensor* mlx90614_sensor_ = nullptr;
    Mq135Sensor* mq135_sensor_ = nullptr;

    int current_battery_percent_ = -1;
    float current_battery_voltage_ = 0.0f;
    lv_obj_t* battery_pct_label_ = nullptr;
    lv_obj_t* battery_icon_body_ = nullptr;
    lv_obj_t* battery_icon_cap_ = nullptr;
    lv_obj_t* battery_bars_[5] = {nullptr};
    TickType_t last_low_bat_notify_tick_ = 0;

    // Cờ khóa bus I2C_1 khi đang đo thân nhiệt để tránh xung đột với task chạy ngầm
    volatile bool is_measuring_body_temp_ = false;

    // Khởi tạo bằng -1 để đánh dấu trạng thái "Chờ đo" (chưa đo thông số nào)
    float last_real_body_temp_ = -1.0f;
    float last_real_hr_ = -1.0f;
    float last_real_spo2_ = -1.0f;
    float last_real_room_temp_ = -1.0f;
    float last_real_room_hum_ = -1.0f;
    float last_real_room_press_ = -1.0f;
    int last_real_air_raw_ = -1;
    TickType_t last_measure_tick_ = 0;
    TickType_t last_gas_alert_upload_tick_ = 0;

    // Nếu đã qua 5 phút (300.000 ms) kể từ lần đo trước -> Reset toàn bộ chỉ số cũ về -1 (Chờ đo)
    void RefreshMeasurementSession() {
        TickType_t now = xTaskGetTickCount();
        if (last_measure_tick_ == 0 || (now - last_measure_tick_) > pdMS_TO_TICKS(300000)) {
            last_real_body_temp_ = -1.0f;
            last_real_hr_ = -1.0f;
            last_real_spo2_ = -1.0f;
            last_real_room_temp_ = -1.0f;
            last_real_room_hum_ = -1.0f;
            last_real_room_press_ = -1.0f;
            last_real_air_raw_ = -1;
        }
        last_measure_tick_ = now;
    }

    // --- Biến lưu trạng thái biểu cảm nhận từ Bo Camera qua UART_CAM_PORT ---
    static constexpr int EMOTION_CONF_THRESHOLD = 90; // Ngưỡng khắt khe: 90% (có thể tăng lên 95)
    int cam_emotion_id_ = 6;                          // Frame mới nhất (6 = Neutral)
    char cam_emotion_label_[16] = "Neutral";
    int cam_emotion_conf_ = 100;
    TickType_t cam_last_update_tick_ = 0;

    // Bộ đếm xác nhận biểu cảm thực sự (đạt >= 90% ít nhất 2 lần liên tiếp)
    int streak_emotion_id_ = 6;
    int streak_count_ = 0;

    // Lưu biểu cảm thực sự (> 90%) chờ AI quan tâm nhẹ nhàng (chỉ 1 lần/phiên)
    int verified_expressive_id_ = 6;
    char verified_expressive_label_[16] = "Neutral";
    int verified_expressive_conf_ = 0;
    TickType_t verified_expressive_tick_ = 0;
    bool emotion_already_addressed_ = false; // Khóa chống hỏi lặp lại gây khó chịu

    // --- Hệ thống suy luận cảnh báo Đột quỵ 2 nhánh (Tim mạch NEWS2 & Não FAST) ---
    enum EmergencyBranch {
        kBranchNone = 0,
        kBranchCardiacNews2 = 1, // Nhánh 1: Biến cố tim mạch / hô hấp cấp
        kBranchBrainFast = 2,     // Nhánh 2: Nghi ngờ đột quỵ não (méo mặt / thất ngôn)
        kBranchManualSos = 3     // Lệnh gọi khẩn cấp chủ động từ người dùng
    };

    enum EmergencyState {
        kEmergencyNormal = 0,
        kEmergencyPendingConfirm = 1, // Đang đếm ngược 15s chờ người dùng phản hồi
        kEmergencyTriggered = 2       // Đã kích hoạt gọi điện & gửi SMS
    };

    volatile EmergencyState emergency_state_ = kEmergencyNormal;
    volatile EmergencyBranch emergency_branch_ = kBranchNone;
    char emergency_reason_[160] = {0};
    TickType_t emergency_pending_start_tick_ = 0;
    TickType_t last_emergency_call_tick_ = 0;

    // Theo dõi độ bất đối xứng khuôn mặt gửi từ ESP32-S3 CAM (@FACE:asym_pct,tilt_deg)
    int face_asym_streak_ = 0;
    int last_face_asym_pct_ = 0;

    void InitializeSpi() {
        spi_bus_config_t buscfg = {};
        buscfg.mosi_io_num = DISPLAY_MOSI_PIN;
        buscfg.miso_io_num = GPIO_NUM_NC;
        buscfg.sclk_io_num = DISPLAY_CLK_PIN;
        buscfg.quadwp_io_num = GPIO_NUM_NC;
        buscfg.quadhd_io_num = GPIO_NUM_NC;
        buscfg.max_transfer_sz = DISPLAY_WIDTH * DISPLAY_HEIGHT * sizeof(uint16_t);
        ESP_ERROR_CHECK(spi_bus_initialize(SPI3_HOST, &buscfg, SPI_DMA_CH_AUTO));
    }

    void InitializeLcdDisplay() {
        esp_lcd_panel_io_handle_t panel_io = nullptr;
        esp_lcd_panel_handle_t panel = nullptr;
        ESP_LOGD(TAG, "Install panel IO");
        esp_lcd_panel_io_spi_config_t io_config = {};
        io_config.cs_gpio_num = DISPLAY_CS_PIN;
        io_config.dc_gpio_num = DISPLAY_DC_PIN;
        io_config.spi_mode = DISPLAY_SPI_MODE;
        io_config.pclk_hz = 40 * 1000 * 1000;
        io_config.trans_queue_depth = 10;
        io_config.lcd_cmd_bits = 8;
        io_config.lcd_param_bits = 8;
        ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi(SPI3_HOST, &io_config, &panel_io));

        ESP_LOGD(TAG, "Install LCD driver");
        esp_lcd_panel_dev_config_t panel_config = {};
        panel_config.reset_gpio_num = DISPLAY_RST_PIN;
        panel_config.rgb_ele_order = DISPLAY_RGB_ORDER;
        panel_config.bits_per_pixel = 16;
#if defined(LCD_TYPE_ILI9341_SERIAL)
        ESP_ERROR_CHECK(esp_lcd_new_panel_ili9341(panel_io, &panel_config, &panel));
#elif defined(LCD_TYPE_GC9A01_SERIAL)
        ESP_ERROR_CHECK(esp_lcd_new_panel_gc9a01(panel_io, &panel_config, &panel));
        gc9a01_vendor_config_t gc9107_vendor_config = {
            .init_cmds = gc9107_lcd_init_cmds,
            .init_cmds_size = sizeof(gc9107_lcd_init_cmds) / sizeof(gc9a01_lcd_init_cmd_t),
        };        
#else
        ESP_ERROR_CHECK(esp_lcd_new_panel_st7789(panel_io, &panel_config, &panel));
#endif
        
        esp_lcd_panel_reset(panel);

        esp_lcd_panel_init(panel);
        esp_lcd_panel_invert_color(panel, DISPLAY_INVERT_COLOR);
        esp_lcd_panel_swap_xy(panel, DISPLAY_SWAP_XY);
        esp_lcd_panel_mirror(panel, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y);
#ifdef  LCD_TYPE_GC9A01_SERIAL
        panel_config.vendor_config = &gc9107_vendor_config;
#endif
        display_ = new SpiLcdDisplay(panel_io, panel,
                                    DISPLAY_WIDTH, DISPLAY_HEIGHT, DISPLAY_OFFSET_X, DISPLAY_OFFSET_Y, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y, DISPLAY_SWAP_XY);
    }

    void InitializeButtons() {
        boot_button_.OnClick([this]() {
            auto& app = Application::GetInstance();
            if (app.GetDeviceState() == kDeviceStateStarting) {
                EnterWifiConfigMode();
                return;
            }
            app.ToggleChatState();
        });
    }

    void UploadHealthRecordAsync() {
        const char* emo = (cam_emotion_label_[0] != '\0') ? cam_emotion_label_ : "Neutral";

        struct timeval tv;
        gettimeofday(&tv, nullptr);
        int64_t now_ms = (int64_t)tv.tv_sec * 1000LL + (tv.tv_usec / 1000LL);
        if (now_ms < 1700000000000LL) {
            now_ms = 0;
        }

        // Chỉ xuất giá trị cho thông số đã được người dùng gọi đo (>= 0), còn lại gửi null
        char temp_str[16], hr_str[16], spo2_str[16];
        char rtemp_str[16], rhum_str[16], rpress_str[16], air_str[16];

        if (last_real_body_temp_ >= 0.0f) snprintf(temp_str, sizeof(temp_str), "%.1f", last_real_body_temp_);
        else strcpy(temp_str, "null");

        if (last_real_hr_ >= 0.0f) snprintf(hr_str, sizeof(hr_str), "%.0f", last_real_hr_);
        else strcpy(hr_str, "null");

        if (last_real_spo2_ >= 0.0f) snprintf(spo2_str, sizeof(spo2_str), "%.0f", last_real_spo2_);
        else strcpy(spo2_str, "null");

        if (last_real_room_temp_ >= 0.0f) snprintf(rtemp_str, sizeof(rtemp_str), "%.1f", last_real_room_temp_);
        else strcpy(rtemp_str, "null");

        if (last_real_room_hum_ >= 0.0f) snprintf(rhum_str, sizeof(rhum_str), "%.1f", last_real_room_hum_);
        else strcpy(rhum_str, "null");

        if (last_real_room_press_ >= 0.0f) snprintf(rpress_str, sizeof(rpress_str), "%.0f", last_real_room_press_);
        else strcpy(rpress_str, "null");

        if (last_real_air_raw_ >= 0) snprintf(air_str, sizeof(air_str), "%d", last_real_air_raw_);
        else strcpy(air_str, "null");

        char* payload = (char*)malloc(320);
        if (payload == nullptr) return;

        snprintf(payload, 320,
            "{\"timestamp\":%lld,\"temp\":%s,\"hr\":%s,\"spo2\":%s,\"emotion\":\"%s\","
            "\"room_temp\":%s,\"room_hum\":%s,\"room_press\":%s,\"air_raw\":%s}",
            (long long)now_ms,
            temp_str, hr_str, spo2_str, emo,
            rtemp_str, rhum_str, rpress_str, air_str);
        
        xTaskCreate([](void* arg) {
            char* json_str = static_cast<char*>(arg);

            esp_http_client_config_t config = {};
            config.url = FIREBASE_HISTORY_URL;
            config.method = HTTP_METHOD_POST;
            config.crt_bundle_attach = esp_crt_bundle_attach;
            config.timeout_ms = 6000;

            esp_http_client_handle_t client = esp_http_client_init(&config);
            if (client != nullptr) {
                esp_http_client_set_header(client, "Content-Type", "application/json");
                esp_http_client_set_post_field(client, json_str, strlen(json_str));

                esp_err_t err = esp_http_client_perform(client);
                int status_code = esp_http_client_get_status_code(client);
                if (err == ESP_OK && (status_code == 200 || status_code == 201)) {
                    ESP_LOGI(TAG, "Firebase Sync [OK]: %s", json_str);
                } else {
                    ESP_LOGE(TAG, "Firebase Sync [ERR]: %s (HTTP %d)", esp_err_to_name(err), status_code);
                }
                esp_http_client_cleanup(client);
            }

            free(json_str);
            vTaskDelete(NULL);
        }, "firebase_sync", 6144, payload, 2, nullptr);
    }

    void InitializeTools() {
        static LampController lamp(LAMP_GPIO);
 
        // 1. Công cụ đo thân nhiệt MLX90614
        McpServer::GetInstance().AddTool(
            "self.sensor.get_temperature",
            "Get the body temperature measured by the MLX90614 infrared sensor in degrees Celsius (for forehead/fever checks, NOT heart rate). "
            "IMPORTANT INSTRUCTION FOR AI: When the user asks about body temperature (including 'thân nhiệt', 'thân nhịp', 'thanh nhịp', 'thân nhật' or even if speech recognition mishears 'thân nhiệt' as 'thân nhịp' without the word 'tim'), immediately and politely instruct them "
            "to bring their forehead close to the sensor (about 5 xang-ti-met away) and hold still for 3 to 5 seconds while the measurement is taken. "
            "STRICT RULE: NEVER call 'self.camera.get_user_emotion' before, during, or after calling this tool! "
            "When reporting the result after the measurement finishes: "
            "0. If status is 'forehead_not_detected': The user did NOT bring their forehead close enough to the sensor (temperature was below 34°C). Do NOT report any temperature number; instead read 'message_vi' to ask them to bring their forehead within 5 cm and ask to measure again. "
            "1. If status is 'ok': Read the value from the 'temperature_text' field directly to the user so it pronounces the decimal point correctly in Vietnamese, and then read the detailed medical guidance in the 'expert_advice_vi' field naturally and warmly to the user: "
            "- If 34.0°C <= temperature < 36.0°C: Follow 'expert_advice_vi' (1st time: ask to re-measure; 2nd consecutive time: give detailed warming advice). "
            "- If 36.0°C <= temperature <= 37.5°C (Normal): Follow 'expert_advice_vi' to confirm normal body temperature. "
            "- If 37.5°C < temperature <= 38.0°C (Low fever): Follow 'expert_advice_vi' to warn about mild fever and give care steps. "
            "- If temperature > 38.0°C (High fever): Follow 'expert_advice_vi' (1st time: ask to re-measure; 2nd consecutive time: warn about high fever and give urgent care steps).",
            PropertyList(),
            [this](const PropertyList& properties) -> ReturnValue {
                if (mlx90614_sensor_ == nullptr) {
                    return std::string("MLX90614 sensor is not initialized");
                }

                // Tạm khóa các task đọc ngầm trên I2C Bus 1 để tránh xung đột đường truyền khi đo
                is_measuring_body_temp_ = true;
                vTaskDelay(pdMS_TO_TICKS(120));

                // Chờ tối đa 15 giây đến khi người dùng nghe xong lời nhắc và đưa trán lại gần (>= 34.0°C),
                // sau đó lấy 8 mẫu x 400ms (~3.2 giây) chỉ tính các mẫu >= 34.0°C
                float estimated_temp = 0.0f;
                esp_err_t err = mlx90614_sensor_->ReadEstimatedBodyTemp(&estimated_temp, 8, 400);

                is_measuring_body_temp_ = false;

                if (err != ESP_OK) {
                    return std::string("Failed to read body temperature from MLX90614");
                }

                // Nếu hết 15 giây chờ mà nhiệt độ vẫn < 34.0°C (người dùng chưa đưa trán lại gần)
                if (estimated_temp < 34.0f) {
                    cJSON* json = cJSON_CreateObject();
                    if (json == nullptr) {
                        return std::string("Failed to create sensor data");
                    }
                    cJSON_AddStringToObject(json, "status", "forehead_not_detected");
                    cJSON_AddStringToObject(
                        json,
                        "message_vi",
                        "Mình vẫn chưa nhận diện được trán của bạn ở gần cảm biến vì nhiệt độ thu được dưới 34 độ C. "
                        "Bạn vui lòng đưa trán lại gần cách cảm biến khoảng 5 xăng-ti-mét rồi bảo mình đo lại nhé!"
                    );
                    return json;
                }

                // Khi đo hợp lệ (>= 34.0°C): Đẩy kết quả thật lên Web Firebase
                RefreshMeasurementSession();
                last_real_body_temp_ = estimated_temp;
                UploadHealthRecordAsync();

                int int_part = static_cast<int>(estimated_temp);
                int dec_part = static_cast<int>((estimated_temp - int_part) * 10);
                if (dec_part < 0) dec_part = -dec_part;

                char temp_text_buf[64];
                snprintf(temp_text_buf, sizeof(temp_text_buf), "%d phẩy %d độ C", int_part, dec_part);

                // Đếm số lần đo bất thường (< 36.0°C hoặc > 38.0°C) liên tiếp
                static int low_temp_streak = 0;
                static int high_temp_streak = 0;
                std::string advice_vi;

                if (estimated_temp < 36.0f) {
                    low_temp_streak++;
                    high_temp_streak = 0;
                    if (low_temp_streak == 1) {
                        advice_vi = "Mức nhiệt này thấp hơn ngưỡng bình thường (từ 36 đến 37 phẩy 5 độ C), có thể do bạn để trán hơi xa cảm biến hoặc vùng trán đang có mồ hôi, gió lạnh. "
                                    "Bạn đừng lo lắng nhé, hãy lau khô trán, đưa trán lại gần cảm biến khoảng 3 đến 5 xăng-ti-mét và bảo mình đo lại lần thứ hai để kiểm tra chính xác hơn!";
                    } else {
                        advice_vi = "Qua 2 lần đo, thân nhiệt của bạn vẫn dưới 36 độ C, có thể bạn đang bị hạ thân nhiệt nhẹ. "
                                    "Để làm ấm cơ thể, bạn hãy thực hiện các bước sau: "
                                    "1. Uống một cốc nước ấm hoặc trà gừng ấm, ăn nhẹ thức ăn nóng dễ tiêu như cháo hoặc súp ấm để làm ấm cơ thể."
                                    "2. Mặc thêm áo ấm, đồng thời tránh ngồi trực tiếp dưới luồng gió quạt hay điều hòa. "
                                    "3 .Nếu thấy kèm theo triệu chứng rét run, hoa mắt, chóng mặt hoặc mệt lả, bạn nên đến cơ sở y tế để được kiểm tra nhé.";
                    }
                } else if (estimated_temp <= 37.5f) {
                    low_temp_streak = 0;
                    high_temp_streak = 0;
                    advice_vi = "Thân nhiệt của bạn hoàn toàn bình thường và ổn định. Bạn hãy tiếp tục duy trì chế độ ăn uống đủ chất và nghỉ ngơi hợp lý nhé.";
                } else if (estimated_temp <= 38.0f) {
                    low_temp_streak = 0;
                    high_temp_streak = 0;
                    advice_vi = "Thân nhiệt của bạn đã vượt mức 37 phẩy 5 độ C, đây là dấu hiệu cơ thể đang bị sốt nhẹ. "
                                "Lời khuyên dành cho bạn lúc này: "
                                "1. Hãy mặc quần áo mỏng nhẹ, thoáng khí để cơ thể dễ thoát nhiệt. "
                                "2. Uống nhiều nước ấm, nước trái cây hoặc dung dịch điện giải để bù nước. "
                                "3. Dùng khăn nhúng nước ấm lau chườm vùng trán, nằm nghỉ ngơi và đo lại thân nhiệt sau khoảng 30 đến 60 phút nhé. ";

                } else {
                    low_temp_streak = 0;
                    high_temp_streak++;
                    if (high_temp_streak == 1) {
                        advice_vi = "Kết quả đo đang ở mức cao trên 38 độ C. Tuy nhiên, đôi khi việc đặt trán quá sát cảm biến, vừa đi ngoài trời nắng về hoặc vừa vận động cũng có thể làm nhiệt độ vùng trán tăng cao tạm thời. "
                                    "Bạn hãy bình tĩnh giữ khoảng cách trán chuẩn từ 3 đến 5 xăng-ti-mét và bảo mình đo lại lần thứ hai để xác nhận chính xác nhé!";
                    } else {
                        advice_vi = "Qua 2 lần đo, thân nhiệt của bạn đều trên 38 độ C, xác nhận bạn đang bị sốt cao. "
                                    "Bạn cần chăm sóc cơ thể ngay theo hướng dẫn sau: "
                                    "1. Chườm ấm tích cực ở trán, nách, bẹn và uống bù nước điện giải liên tục, tuyệt đối không tắm nước lạnh hay đắp chăn quá kín. "
                                    "2. Nếu nhiệt độ từ 38 phẩy 5 độ C trở lên, bạn có thể cân nhắc dùng thuốc hạ sốt Paracetamol đúng liều lượng theo cân nặng. "
                                    "3. Hãy nghỉ ngơi hoàn toàn và theo dõi sát; nếu sốt cao kéo dài không giảm, đau đầu dữ dội hoặc khó thở thì cần đến cơ sở y tế khám ngay nhé.";
                    }
                }
                
                bool temp_is_critical = (estimated_temp <= 35.0f || estimated_temp >= 39.0f);
                std::string cardiac_alert_vi = "";
                if (temp_is_critical && EvaluateBranch1CardiacRisk(cardiac_alert_vi)) {
                    advice_vi = cardiac_alert_vi;
                }

                cJSON* json = cJSON_CreateObject();
                if (json == nullptr) {
                    return std::string("Failed to create sensor data");
                }

                cJSON_AddStringToObject(json, "status", "ok");
                cJSON_AddNumberToObject(json, "temperature_c", estimated_temp);
                cJSON_AddStringToObject(json, "temperature_text", temp_text_buf);
                cJSON_AddStringToObject(json, "expert_advice_vi", advice_vi.c_str());
                cJSON_AddStringToObject(json, "sensor", "MLX90614");
                cJSON_AddStringToObject(json, "type", "estimated_core_body_temperature");

                return json;
            }
        );

        // 2. Công cụ đo nhịp tim & SpO2 MAX30102
        McpServer::GetInstance().AddTool(
            "self.heart_rate.get",
            "Read the current heart rate (BPM) and SpO2 from the MAX30102 sensor (ONLY for heart/pulse/SpO2, NEVER for body temperature or 'thân nhiệt'/'thân nhịp'/'thanh nhịp'/'thân nhật'). "
            "IMPORTANT INSTRUCTION FOR AI: When the user asks about heart rate or SpO2 (must contain 'nhịp tim', 'đo tim', 'mạch', or 'SpO2'/'oxy'), immediately and politely instruct them "
            "to place their finger gently on the sensor and hold still for 15 seconds ('Bạn hãy đặt nhẹ ngón tay lên cảm biến và giữ yên trong 15 giây nhé') while the measurement is taken. "
            "STRICT RULE: NEVER call 'self.camera.get_user_emotion' before, during, or after calling this tool! "
            "When reporting the result after the measurement finishes: "
            "0. If status is 'no_finger', 'measuring', or 'sensor_unavailable': Read the 'message' field directly to the user. "
            "1. If status is 'ok': Report the 'heart_rate_bpm' and 'spo2_percent' values clearly in Vietnamese, and then naturally deliver the detailed medical guidance in the 'expert_advice_vi' field like a caring medical expert: "
            "- If HR < 60: Follow 'expert_advice_vi' (1st time: ask to re-measure; 2nd consecutive time: give bradycardia care advice). "
            "- If 60 <= HR <= 100 (Normal): Follow 'expert_advice_vi' to confirm normal heart rate and healthy habits. "
            "- If 100 < HR <= 120: Follow 'expert_advice_vi' to advise relaxation, deep breathing, and hydration. "
            "- If HR > 120: Follow 'expert_advice_vi' (1st time: ask to re-measure; 2nd consecutive time: give tachycardia care steps).",
            PropertyList(),
            [this](const PropertyList&) -> ReturnValue {
                if (max30102_sensor_ == nullptr || !max30102_sensor_->IsReady()) {
                    return std::string("{\"status\":\"sensor_unavailable\",\"message\":\"Cảm biến nhịp tim chưa sẵn sàng.\"}");
                }

                bool has_finger = max30102_sensor_->IsFingerDetected();
                bool measured_ok = false;
                float hr = 0.0f;
                float spo2 = 0.0f;

                if (!has_finger) {
                    int max_attempts_th1 = 36;
                    int attempt = 0;
                    int finger_stable_ticks = 0;

                    while (attempt < max_attempts_th1) {
                        if (max30102_sensor_->IsFingerDetected()) {
                            finger_stable_ticks++;
                            if (finger_stable_ticks >= 18 &&
                                max30102_sensor_->IsHeartRateValid() &&
                                max30102_sensor_->IsSpO2Valid()) {
                                measured_ok = true;
                                break;
                            }
                        } else {
                            finger_stable_ticks = 0;
                        }
                        vTaskDelay(pdMS_TO_TICKS(500));
                        attempt++;
                    }

                    if (!measured_ok) {
                        return std::string("{\"status\":\"no_finger\",\"message\":\"Chưa phát hiện ngón tay trên cảm biến. Vui lòng đặt ngón tay lên và để mình đo lại nhé.\"}");
                    }
                } 
                else {
                    // TH2 : đã đặt ngón tay lên đo từ trước
                    int max_attempts_th2 = 16;
                    int attempt = 0;

                    while (attempt < max_attempts_th2) {
                        if (!max30102_sensor_->IsFingerDetected()) {
                            return std::string("{\"status\":\"no_finger\",\"message\":\"Bạn đã nhấc ngón tay ra khỏi cảm biến mất rồi.\"}");
                        }
                        vTaskDelay(pdMS_TO_TICKS(500));
                        attempt++;
                    }

                    if (max30102_sensor_->IsHeartRateValid() && max30102_sensor_->IsSpO2Valid()) {
                        measured_ok = true;
                    } else {
                        return std::string("{\"status\":\"measuring\",\"message\":\"Tín hiệu chưa đủ ổn định, bạn vui lòng giữ yên tay và thử lại nhé.\"}");
                    }
                }

                if (measured_ok) {
                    hr = max30102_sensor_->GetHeartRate();
                    spo2 = max30102_sensor_->GetSpO2();

                    RefreshMeasurementSession();
                    last_real_hr_   = hr;
                    last_real_spo2_ = spo2;
                    UploadHealthRecordAsync();
                } else {
                    return std::string("{\"status\":\"measuring\",\"message\":\"Không thể hoàn tất phép đo, vui lòng thử lại.\"}");
                }

                // Đếm số lần nhịp tim bất thường (< 60 BPM hoặc > 120 BPM) liên tiếp
                static int low_hr_streak = 0;
                static int high_hr_streak = 0;
                std::string advice_vi;

                if (hr < 60.0f) {
                    low_hr_streak++;
                    high_hr_streak = 0;
                    if (low_hr_streak == 1) {
                        advice_vi = "Nhịp tim đo được đang dưới 60 nhịp một phút, mức này hơi thấp so với bình thường. Đôi khi việc đặt lệch ngón tay hoặc ấn quá mạnh làm cản trở lưu thông máu dưới da cũng gây ra kết quả này. "
                                    "Bạn đừng lo lắng nhé, hãy thả lỏng bàn tay, đặt nhẹ ngón tay lên mặt kính cảm biến và bảo mình đo lại lần thứ hai để kiểm tra chính xác hơn!";
                    } else {
                        advice_vi = "Qua 2 lần đo liên tiếp, nhịp tim của bạn vẫn dưới 60 nhịp một phút, cho thấy dấu hiệu nhịp tim chậm. "
                                    "Lời khuyên dành cho bạn lúc này: "
                                    "1. Hãy ngồi hoặc nằm nghỉ ngơi, giữ ấm cơ thể và uống một cốc nước ấm. "
                                    "2. Hít thở sâu, đều đặn và tránh thay đổi tư thế đứng lên ngồi xuống đột ngột. "
                                    "3. Nếu bạn không phải người tập luyện thể thao thường xuyên mà cảm thấy hoa mắt, chóng mặt, mệt lả hoặc tức ngực, hãy đến cơ sở y tế để kiểm tra nhé.";
                    }
                } else if (hr <= 100.0f) {
                    low_hr_streak = 0;
                    high_hr_streak = 0;
                    advice_vi = "Nhịp tim của bạn hoàn toàn bình thường và ổn định. Bạn hãy tiếp tục duy trì chế độ ăn uống điều độ, nghỉ ngơi đúng giờ và hạn chế vận động quá sức vào buổi tối nhé.";
                } else if (hr <= 120.0f) {
                    low_hr_streak = 0;
                    high_hr_streak = 0;
                    advice_vi = "Nhịp tim của bạn đang hơi nhanh hơn mức bình thường một chút (từ 101 đến 120 nhịp một phút), nguyên nhân có thể do bạn vừa vận động, đang căng thẳng hồi hộp hoặc vừa dùng trà, cà phê. "
                                "Để nhịp tim dịu lại, bạn hãy thực hiện các bước sau: "
                                "1. Ngồi tựa lưng thư giãn, thả lỏng hai vai. "
                                "2. Thực hiện hít vào thật sâu bằng mũi rồi thở ra từ từ bằng miệng trong 6 giây. "
                                "3. Uống thêm nước lọc và nghỉ ngơi khoảng 10 đến 15 phút nhé."
                                "4. Nếu nhịp tim vẫn trên 100 nhịp một phút kèm theo cảm giác hồi hộp, khó thở, đau tức ngực hoặc choáng váng, bạn nên đến cơ sở y tế để kiểm tra ngay.";
                } else {
                    low_hr_streak = 0;
                    high_hr_streak++;
                    if (high_hr_streak == 1) {
                        advice_vi = "Kết quả đo nhịp tim đang ở mức cao trên 120 nhịp một phút. Tuy nhiên, nếu ngón tay hơi rung nhẹ trong lúc đo hoặc bạn vừa đi lại, cảm biến quang học có thể đọc vọt lên tạm thời. "
                                    "Bạn hãy bình tĩnh ngồi yên, đặt nhẹ ngón tay thật cố định trên cảm biến và bảo mình đo lại lần thứ hai để xác nhận chính xác nhé!";
                    } else {
                        advice_vi = "Qua 2 lần đo liên tiếp, nhịp tim của bạn đều vượt mức 120 nhịp một phút, xác nhận nhịp tim đang đập rất nhanh. "
                                    "Bạn cần thực hiện ngay các biện pháp hạ nhịp tim an toàn sau: "
                                    "1. Dừng ngay mọi hoạt động thể lực, ngồi hoặc nằm nghỉ ở nơi thoáng mát và nới lỏng cổ áo. "
                                    "2. Uống từ từ một cốc nước mát và tập trung hít sâu, thở chậm để kích thích hệ thần kinh làm dịu nhịp đập của tim. "
                                    "3. Tuyệt đối tránh xa cà phê, trà đặc, nước tăng lực lúc này. Nếu thấy đánh trống ngực mạnh kéo dài, khó thở, choáng váng hoặc đau tức ngực, bạn cần đến ngay cơ sở y tế gần nhất để kiểm tra nhé.";
                    }
                }

                // Bổ sung nhận xét SpO2
                if (spo2 < 95.0f) {
                    advice_vi += " Ngoài ra, nồng độ oxy trong máu SpO2 đang dưới 95 phần trăm, bạn hãy ngồi thẳng lưng ở nơi thoáng khí, mở cửa sổ và hít thở sâu; nếu đo lại SpO2 vẫn thấp kèm khó thở thì cần đi khám ngay.";
                } else {
                    advice_vi += " Nồng độ oxy trong máu SpO2 của bạn đạt mức rất tốt và an toàn.";
                }

                bool hr_spo2_is_abnormal = (hr >= 130.0f || hr <= 40.0f || hr > 120.0f || hr < 50.0f || spo2 <= 93.0f);
                std::string cardiac_alert_vi = "";
                if (hr_spo2_is_abnormal && EvaluateBranch1CardiacRisk(cardiac_alert_vi)) {
                    advice_vi = cardiac_alert_vi;
                }

                cJSON* json = cJSON_CreateObject();
                if (json == nullptr) {
                    return std::string("{\"status\":\"error\",\"message\":\"Không thể tạo dữ liệu nhịp tim.\"}");
                }
                cJSON_AddStringToObject(json, "status", "ok");
                cJSON_AddNumberToObject(json, "heart_rate_bpm", static_cast<int>(hr + 0.5f));
                cJSON_AddNumberToObject(json, "spo2_percent", static_cast<int>(spo2 + 0.5f));
                cJSON_AddStringToObject(json, "expert_advice_vi", advice_vi.c_str());
                return json;

            }
        );

        // 3. Công cụ đo nhiệt độ, độ ẩm, áp suất phòng AHT20 + BMP280
        McpServer::GetInstance().AddTool(
            "self.env_sensor.get_room_environment",
            "Get the current room temperature (C), humidity (%), and air pressure (hPa) from AHT20 and BMP280 sensors. "
            "STRICT RULE: Call this tool directly when the user asks about room temperature, humidity, or air pressure. NEVER call 'self.camera.get_user_emotion' before, during, or after calling this tool! "
            "IMPORTANT INSTRUCTION FOR AI: When the user asks about room temperature, humidity, or air pressure, "
            "read the value from the 'speech_text' field directly to the user so it pronounces correctly in Vietnamese and provides the warning.",
            PropertyList(),
            [this](const PropertyList&) -> ReturnValue {
                if (env_sensor_ == nullptr) {
                    return std::string("{\"status\":\"sensor_unavailable\",\"message\":\"Cảm biến môi trường chưa sẵn sàng.\"}");
                }

                float room_temp = env_sensor_->GetTemperature();
                float room_hum = env_sensor_->GetHumidity();
                float room_press = env_sensor_->GetPressure();

                std::string warning = "";
                if (room_temp < 16.0) {
                    warning = "Trời đang khá lạnh, bạn nhớ mặc thêm áo ấm nhé.";
                } 
                else if (room_temp >= 16.0 && room_temp <= 25.0) {
                    warning = "Nhiệt độ phòng đang rất mát mẻ và lý tưởng.";
                } 
                else if (room_temp > 25.0 && room_temp <= 30.0) {
                    warning = "Không khí hơi oi bức một chút.";
                } 
                else {
                    warning = "Trời đang rất nóng, hãy bật quạt hoặc điều hòa để bảo vệ sức khỏe nhé.";
                }

                int temp_int = static_cast<int>(room_temp);
                int temp_dec = static_cast<int>((room_temp - temp_int) * 10);
                if (temp_dec < 0) temp_dec = -temp_dec;

                int hum_int = static_cast<int>(room_hum);
                int hum_dec = static_cast<int>((room_hum - hum_int) * 10);
                if (hum_dec < 0) hum_dec = -hum_dec;

                char speech_buf[512];
                snprintf(speech_buf, sizeof(speech_buf), 
                    "Nhiệt độ phòng hiện tại là %d phẩy %d độ C. Độ ẩm là %d phẩy %d phần trăm. Áp suất không khí là %.0f héc-tô pát-can. %s", 
                    temp_int, temp_dec, hum_int, hum_dec, room_press, warning.c_str());

                cJSON* json = cJSON_CreateObject();
                if (json == nullptr) {
                    return std::string("Failed to create environment data");
                }

                cJSON_AddStringToObject(json, "status", "ok");
                cJSON_AddNumberToObject(json, "temperature_c", room_temp);
                cJSON_AddNumberToObject(json, "humidity_percent", room_hum);
                cJSON_AddNumberToObject(json, "pressure_hpa", room_press);
                cJSON_AddStringToObject(json, "speech_text", speech_buf);
                cJSON_AddStringToObject(json, "sensor", "AHT20_BMP280");
                RefreshMeasurementSession();
                last_real_room_temp_ = room_temp;
                last_real_room_hum_ = room_hum;
                last_real_room_press_ = room_press;
                UploadHealthRecordAsync();
                return json;
            }
        );

        // 4. Công cụ đo chất lượng không khí & khí gas MP135 / MQ-135
        McpServer::GetInstance().AddTool(
            "self.sensor.get_air_quality",
            "Get the current air quality, smoke, and gas concentration from the MQ-135 sensor. "
            "STRICT RULE: Call this tool directly when the user asks about air quality, smoke, or gas. NEVER call 'self.camera.get_user_emotion' before, during, or after calling this tool! "
            "IMPORTANT INSTRUCTION FOR AI: Read the value from the 'speech_text' field directly to the user in Vietnamese and emphasize the warnings if danger is detected.",
            PropertyList(),
            [this](const PropertyList&) -> ReturnValue {
                if (mq135_sensor_ == nullptr) {
                    return std::string("{\"status\":\"error\",\"message\":\"Cảm biến không khí chưa sẵn sàng.\"}");
                }

                int raw_value = mq135_sensor_->ReadRaw();
                    
                if (raw_value < 0) {
                    return std::string("{\"status\":\"error\",\"message\":\"Đang có lỗi khi đo dữ liệu không khí.\"}");
                }

                std::string warning = "";
                if (raw_value < 1000) {
                    warning = "Không khí trong phòng đang rất trong lành và an toàn.";
                } 
                else if (raw_value >= 1000 && raw_value < 2000) {
                    warning = "Hệ thống phát hiện một chút khói bụi hoặc mùi lạ. Bạn nên mở cửa sổ cho thoáng khí nhé.";
                } 
                else {
                    warning = "CẢNH BÁO NGUY HIỂM! Không khí đang bị ô nhiễm nặng, có thể do rò rỉ khí gas hoặc khói cháy. Hãy lập tức kiểm tra an toàn quanh nhà!";
                }

                cJSON* json = cJSON_CreateObject();
                if (json == nullptr) return std::string("");

                cJSON_AddStringToObject(json, "status", "ok");
                cJSON_AddNumberToObject(json, "air_quality_raw", raw_value); 
                cJSON_AddStringToObject(json, "speech_text", warning.c_str());
                cJSON_AddStringToObject(json, "sensor", "MQ135");
                RefreshMeasurementSession();
                last_real_air_raw_ = raw_value;
                UploadHealthRecordAsync();
                return json;
            }
        );

        // 5. Công cụ kiểm tra biểu cảm Camera (tách biệt hoàn toàn khỏi các lệnh đo cảm biến)
        McpServer::GetInstance().AddTool(
            "self.camera.get_user_emotion",
            "Check if the user has a genuinely strong facial expression (confidence >= 90%). "
            "STRICT PROHIBITION: NEVER call this tool when the user asks to measure or check body temperature ('self.sensor.get_temperature'), heart rate/SpO2 ('self.heart_rate.get'), room temperature/humidity/pressure ('self.env_sensor.get_room_environment'), or air quality/gas ('self.sensor.get_air_quality'). Only use this tool during general casual conversation! "
            "GUIDELINES FOR RESPECTFUL EMOTION HANDLING: "
            "1. ALWAYS prioritize answering the user's actual question or request first and foremost. Never ignore their question to talk about mood. "
            "2. Only care about their mood when 'should_gently_care' is true (which only happens when confidence >= 90% and has not been asked yet in this session). "
            "3. Do NOT interrogate or pry. If the user wants to share, listen empathetically. If the user says they are fine ('không sao', 'bình thường') or changes the subject, DO NOT ask again; simply give a brief, warm, positive encouragement and continue the normal conversation.",
            PropertyList(),
            [this](const PropertyList&) -> ReturnValue {
                TickType_t now = xTaskGetTickCount();
                bool is_online = (cam_last_update_tick_ > 0) &&
                                 ((now - cam_last_update_tick_) <= pdMS_TO_TICKS(5000));

                if (!is_online) {
                    return std::string("{\"status\":\"camera_offline\",\"should_gently_care\":false}");
                }

                int report_id = 6;
                const char* report_label = "Neutral";
                int report_conf = 100;
                bool should_care = false;

                if (!emotion_already_addressed_ &&
                    verified_expressive_id_ != 6 &&
                    verified_expressive_tick_ > 0 &&
                    ((now - verified_expressive_tick_) <= pdMS_TO_TICKS(15000))) {

                    report_id = verified_expressive_id_;
                    report_label = verified_expressive_label_;
                    report_conf = verified_expressive_conf_;
                    should_care = true;

                    emotion_already_addressed_ = true;
                    verified_expressive_id_ = 6;
                    verified_expressive_tick_ = 0;
                }

                cJSON* json = cJSON_CreateObject();
                if (json == nullptr) {
                    return std::string("{\"status\":\"error\"}");
                }

                cJSON_AddStringToObject(json, "status", "ok");
                cJSON_AddStringToObject(json, "emotion_en", report_label);
                cJSON_AddStringToObject(json, "emotion_vi", GetVietnameseEmotionName(report_id));
                cJSON_AddNumberToObject(json, "confidence_percent", report_conf);
                cJSON_AddBoolToObject(json, "should_gently_care", should_care);
                cJSON_AddStringToObject(json, "gentle_guideline_vi", GetConversationAdviceForAI(report_id));

                return json;
            }
        );

        // 6. Công cụ Nhánh 2 (FAST): AI báo cáo dấu hiệu nói ngọng / triệu chứng thần kinh hoặc xác nhận nguy kịch
        McpServer::GetInstance().AddTool(
            "self.emergency.report_stroke_or_cardiac_symptom",
            "Call this tool immediately when: (1) The user's speech becomes slurred, incoherent, repetitive, or garbled (nói ngọng, không rõ chữ) suggesting aphasia/stroke; "
            "OR (2) The user reports sudden stroke/cardiac symptoms such as 'méo miệng', 'tê yếu một bên tay/chân', 'cứng lưỡi', 'mờ mắt đột ngột', 'chóng mặt dữ dội', 'đau thắt ngực'; "
            "OR (3) The user confirms they need help ('có', 'cứu tôi', 'đau lắm') during an active emergency check.",
            PropertyList({
                Property("symptom_summary", kPropertyTypeString, std::string("Nghi ngo dot quy nao (FAST - Speech/Neuro)")),
                Property("is_immediate_danger", kPropertyTypeBoolean, false)
            }),
            [this](const PropertyList& properties) -> ReturnValue {
                std::string summary = properties["symptom_summary"].value<std::string>();
                bool immediate = properties["is_immediate_danger"].value<bool>();

                if (immediate || emergency_state_ == kEmergencyPendingConfirm) {
                    EmergencyBranch br = (emergency_branch_ != kBranchNone) ? emergency_branch_ : kBranchBrainFast;
                    ExecuteSimEmergencyCallAndSms(br, summary.c_str());
                    return std::string("{\"status\":\"calling_emergency\",\"message_vi\":\"Tôi đang gửi tin nhắn chỉ số sức khỏe và gọi điện cấp cứu ngay lập tức. Bạn hãy giữ bình tĩnh và nằm nghỉ tại chỗ nhé!\"}");
                } else {
                    StartEmergencyVerification(
                        kBranchBrainFast,
                        summary.c_str(),
                        "NGHI NGỜ ĐỘT QUỴ! Hãy nhắc lại: 'Tôi đang hoàn toàn tỉnh táo' trong 15s!"
                    );
                    return std::string("{\"status\":\"pending_speech_check\",\"message_vi\":\"Tôi nhận thấy giọng nói hoặc biểu hiện của bạn có dấu hiệu bất thường theo quy tắc FAST. Nếu bạn vẫn tỉnh táo, hãy nhắc lại rõ ràng câu: 'Tôi đang hoàn toàn tỉnh táo' trong vòng 15 giây, nếu không tôi sẽ gọi cấp cứu ngay!\"}");
                }
            }
        );

        // 7. Công cụ hủy báo động khi người dùng phản hồi tỉnh táo, mạch lạc trong 15 giây
        McpServer::GetInstance().AddTool(
            "self.emergency.confirm_user_safe",
            "Call this tool when an emergency verification is active and the user responds clearly and coherently (e.g. 'Tôi không sao', 'Tôi bình thường', or clearly repeats 'Tôi đang hoàn toàn tỉnh táo').",
            PropertyList(),
            [this](const PropertyList&) -> ReturnValue {
                emergency_state_ = kEmergencyNormal;
                emergency_branch_ = kBranchNone;
                face_asym_streak_ = 0;
                if (display_ != nullptr) {
                    display_->ShowNotification("Đã xác nhận an toàn - Hủy gọi cấp cứu.", 4000);
                }
                ESP_LOGI(TAG, "Người dùng đã phản hồi tỉnh táo -> Hủy đếm ngược khẩn cấp.");
                return std::string("{\"status\":\"cancelled\",\"message_vi\":\"Rất mừng vì bạn vẫn tỉnh táo và an toàn. Mình đã hủy lệnh gọi cấp cứu rồi nhé!\"}");
            }
        );

        // 8. Công cụ gọi cấp cứu trực tiếp bằng giọng nói (Ưu tiên cao nhất)
        McpServer::GetInstance().AddTool(
            "self.emergency.call_sos_now",
            "Immediately trigger an emergency phone call and SMS via the 4G SIM module when the user explicitly commands 'gọi cấp cứu', 'gọi 115', or 'cứu tôi với'. "
            "Set emergency_type to 'cardiac' if the context involves heart rate, chest pain, or SpO2; 'stroke' if it involves facial drooping, slurred speech, or numbness; otherwise 'general'.",
            PropertyList({
                Property("emergency_type", kPropertyTypeString, std::string("general"))
            }),
            [this](const PropertyList& properties) -> ReturnValue {
                std::string type = properties["emergency_type"].value<std::string>();
                EmergencyBranch br = kBranchManualSos;
                const char* reason_txt = "Nguoi dung chu dong goi cap cuu khan cap";

                if (emergency_branch_ != kBranchNone) {
                    br = emergency_branch_;
                    reason_txt = emergency_reason_;
                } else if (type == "cardiac") {
                    br = kBranchCardiacNews2;
                    reason_txt = "Nguoi dung goi cap cuu lien quan tim mach/ho hap";
                } else if (type == "stroke") {
                    br = kBranchBrainFast;
                    reason_txt = "Nguoi dung goi cap cuu nghi ngo dot quy nao";
                }

                ExecuteSimEmergencyCallAndSms(br, reason_txt);
                return std::string("{\"status\":\"calling_now\",\"message_vi\":\"Đang gửi tin nhắn chỉ số sức khỏe và quay số gọi khẩn cấp ngay bây giờ!\"}");
            }
        );

    }

    void InitializeSimUart() {
        uart_config_t uart_config = {
            .baud_rate = UART_SIM_BAUD_RATE,
            .data_bits = UART_DATA_8_BITS,
            .parity = UART_PARITY_DISABLE,
            .stop_bits = UART_STOP_BITS_1,
            .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
            .source_clk = UART_SCLK_DEFAULT,
        };

        ESP_ERROR_CHECK(uart_driver_install(UART_SIM_PORT, 2048, 2048, 0, nullptr, 0));
        ESP_ERROR_CHECK(uart_param_config(UART_SIM_PORT, &uart_config));
        ESP_ERROR_CHECK(uart_set_pin(UART_SIM_PORT, UART_SIM_TX_GPIO, UART_SIM_RX_GPIO,
                                     UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

        ESP_LOGI(TAG, "MKE-M21 SIM7680C initialized: TX=%d RX=%d baud=%d",
                 UART_SIM_TX_GPIO, UART_SIM_RX_GPIO, UART_SIM_BAUD_RATE);

                xTaskCreate([](void*) {
            vTaskDelay(pdMS_TO_TICKS(15000));
            ESP_LOGI(TAG, "=== KIEM TRA MKE-M21 SAU KHOI DONG ===");
            SendAndLogSimAt("AT\r\n", "AT", 1000, "OK");
            SendAndLogSimAt("AT+CPIN?\r\n", "AT+CPIN?", 1000, "READY");
            SendAndLogSimAt("AT+CSQ\r\n", "AT+CSQ", 1000, "OK");
            SendAndLogSimAt("AT+CEREG?\r\n", "AT+CEREG?", 1000, "OK");
            vTaskDelete(NULL);
        }, "sim_init_check", 4096, nullptr, 2, nullptr);

    }

    // Gửi lệnh AT và đọc nhanh phản hồi lên Log để kiểm tra sóng/trạng thái SIM
    void SendSimAtCommand(const char* cmd, int wait_ms) {
        uart_flush_input(UART_SIM_PORT);
        uart_write_bytes(UART_SIM_PORT, cmd, strlen(cmd));
        vTaskDelay(pdMS_TO_TICKS(wait_ms));

        uint8_t resp[128] = {0};
        int len = uart_read_bytes(UART_SIM_PORT, resp, sizeof(resp) - 1, pdMS_TO_TICKS(100));
        if (len > 0) {
            resp[len] = '\0';
            ESP_LOGI(TAG, "SIM AT [%s] -> %s", cmd, (char*)resp);
        }
    }

    /*
    void ExecuteSimEmergencyCallAndSms(EmergencyBranch branch, const char* reason) {
        TickType_t now = xTaskGetTickCount();
        // Khóa chống gọi lặp liên tục trong vòng 3 phút (180.000 ms) sau khi đã gọi
        if (last_emergency_call_tick_ > 0 && (now - last_emergency_call_tick_) < pdMS_TO_TICKS(30000)) {
            ESP_LOGW(TAG, "Bỏ qua gọi lặp lại vì vừa kích hoạt khẩn cấp trước đó.");
            return;
        }

        last_emergency_call_tick_ = now;
        emergency_state_ = kEmergencyTriggered;

        if (display_ != nullptr) {
            display_->ShowNotification("KHẨN CẤP! ĐANG GỌI CẤP CỨU QUA SIM 4G...", 12000);
        }

        const char* branch_code = (branch == kBranchCardiacNews2) ? "TIM_MACH_NEWS2" :
                                  (branch == kBranchBrainFast)    ? "DOT_QUY_NAO_FAST" : "SOS_KHAN_CAP";

        char hr_buf[24], spo2_buf[24], temp_buf[24];
        if (last_real_hr_ > 0.0f) snprintf(hr_buf, sizeof(hr_buf), "%.0f BPM", last_real_hr_);
        else strcpy(hr_buf, "Chua do");

        if (last_real_spo2_ > 0.0f) snprintf(spo2_buf, sizeof(spo2_buf), "%.0f%%", last_real_spo2_);
        else strcpy(spo2_buf, "Chua do");

        if (last_real_body_temp_ > 0.0f) snprintf(temp_buf, sizeof(temp_buf), "%.1fC", last_real_body_temp_);
        else strcpy(temp_buf, "Chua do");

        char* sms_payload = (char*)malloc(240);
        if (sms_payload == nullptr) return;

        snprintf(sms_payload, 240,
            "CANH BAO CAP CUU [%s]! Ly do: %s. Chi so: HR=%s, SpO2=%s, Than nhiet=%s. Vui long kiem tra ngay!",
            branch_code,
            reason ? reason : "Can ho tro khan cap",
            hr_buf, spo2_buf, temp_buf);

        xTaskCreate([](void* arg) {
            char* text = static_cast<char*>(arg);
            char cmd[64];

            ESP_LOGE(TAG, "=== BẮT ĐẦU QUY TRÌNH GỌI CẤP CỨU SIM 4G TỚI %s ===", EMERGENCY_PHONE_NUMBER);

            // 1. Kiểm tra kết nối UART & cường độ sóng 4G
            uart_write_bytes(UART_SIM_PORT, "AT\r\n", 4);
            vTaskDelay(pdMS_TO_TICKS(400));
            uart_write_bytes(UART_SIM_PORT, "AT+CSQ\r\n", 8);
            vTaskDelay(pdMS_TO_TICKS(400));

            // 2. Gửi tin nhắn SMS báo động kèm chỉ số sinh tồn
            uart_write_bytes(UART_SIM_PORT, "AT+CMGF=1\r\n", 11);
            vTaskDelay(pdMS_TO_TICKS(400));
            uart_write_bytes(UART_SIM_PORT, "AT+CSCS=\"GSM\"\r\n", 15);
            vTaskDelay(pdMS_TO_TICKS(400));

            snprintf(cmd, sizeof(cmd), "AT+CMGS=\"%s\"\r\n", EMERGENCY_PHONE_NUMBER);
            uart_write_bytes(UART_SIM_PORT, cmd, strlen(cmd));
            vTaskDelay(pdMS_TO_TICKS(500));

            ESP_LOGW(TAG, "Nội dung SMS sẽ gửi: %s", text);
            uart_write_bytes(UART_SIM_PORT, text, strlen(text));
            uint8_t ctrl_z = 26; // Ký tự Ctrl+Z (0x1A) để chốt gửi SMS
            uart_write_bytes(UART_SIM_PORT, (const char*)&ctrl_z, 1);

            // Đợi 4.5 giây cho mạng gửi xong SMS trước khi mở kênh thoại VoLTE
            vTaskDelay(pdMS_TO_TICKS(4500));

            // 3. Quay số gọi điện thoại trực tiếp (dấu ; bắt buộc cho cuộc gọi thoại)
            snprintf(cmd, sizeof(cmd), "ATD%s;\r\n", EMERGENCY_PHONE_NUMBER);
            uart_write_bytes(UART_SIM_PORT, cmd, strlen(cmd));
            ESP_LOGE(TAG, "Đã gửi lệnh quay số: %s", cmd);

            free(text);
            vTaskDelete(NULL);
        }, "sim_sos_task", 4096, sms_payload, 5, nullptr);
    }*/

        static bool ReadAndLogSimAt(const char* label, int wait_ms, const char* expected = nullptr) {
        char resp[256] = {0};
        int total_len = 0;
        TickType_t start = xTaskGetTickCount();

        while ((xTaskGetTickCount() - start) < pdMS_TO_TICKS(wait_ms) &&
               total_len < (int)sizeof(resp) - 1) {
            int n = uart_read_bytes(
                UART_SIM_PORT,
                reinterpret_cast<uint8_t*>(resp + total_len),
                sizeof(resp) - 1 - total_len,
                pdMS_TO_TICKS(100));
            if (n > 0) {
                total_len += n;
                resp[total_len] = '\0';
                if (expected != nullptr && strstr(resp, expected) != nullptr) {
                    break;
                }
            }
        }

        if (total_len > 0) {
            ESP_LOGI(TAG, "SIM RX [%s] -> %s", label, resp);
            return (expected == nullptr) || (strstr(resp, expected) != nullptr);
        }
        ESP_LOGE(TAG, "SIM RX [%s] -> KHONG CO PHAN HOI (kiem tra TX/RX, GND chung, nguon SIM)", label);
        return false;
    }

    static bool SendAndLogSimAt(const char* cmd, const char* label, int wait_ms, const char* expected = nullptr) {
        uart_flush_input(UART_SIM_PORT);
        uart_write_bytes(UART_SIM_PORT, cmd, strlen(cmd));
        return ReadAndLogSimAt(label, wait_ms, expected);
    }

    // Tầng 3: Thực hiện nhắn tin SMS gọn (<155 ký tự) + Quay số gọi thoại VoLTE có đọc log
    void ExecuteSimEmergencyCallAndSms(EmergencyBranch branch, const char* reason) {
        TickType_t now = xTaskGetTickCount();
        // Khóa 60s khi test để tránh chồng 2 task gọi SIM cùng lúc (dùng thật đổi thành 180000)
        if (last_emergency_call_tick_ > 0 && (now - last_emergency_call_tick_) < pdMS_TO_TICKS(60000)) {
            ESP_LOGW(TAG, "Bỏ qua gọi lặp lại vì vừa kích hoạt khẩn cấp trước đó.");
            return;
        }

        last_emergency_call_tick_ = now;
        emergency_state_ = kEmergencyTriggered;

        if (display_ != nullptr) {
            display_->ShowNotification("KHẨN CẤP! ĐANG GỌI CẤP CỨU QUA SIM 4G...", 12000);
        }

        const char* branch_code = (branch == kBranchCardiacNews2) ? "TIM_MACH" :
                                  (branch == kBranchBrainFast)    ? "DOT_QUY"  : "SOS";

        char hr_buf[16], spo2_buf[16], temp_buf[16];
        if (last_real_hr_ > 0.0f) snprintf(hr_buf, sizeof(hr_buf), "%.0f", last_real_hr_);
        else strcpy(hr_buf, "N/A");

        if (last_real_spo2_ > 0.0f) snprintf(spo2_buf, sizeof(spo2_buf), "%.0f%%", last_real_spo2_);
        else strcpy(spo2_buf, "N/A");

        if (last_real_body_temp_ > 0.0f) snprintf(temp_buf, sizeof(temp_buf), "%.1fC", last_real_body_temp_);
        else strcpy(temp_buf, "N/A");

        char* sms_payload = (char*)malloc(160);
        if (sms_payload == nullptr) return;

        // Bỏ ngoặc vuông [] và giới hạn <= 154 ký tự GSM 7-bit để không lỗi Text Mode
        snprintf(sms_payload, 155,
            "KHAN CAP (%s)! HR:%s SpO2:%s Temp:%s. %s",
            branch_code, hr_buf, spo2_buf, temp_buf,
            reason ? reason : "Can ho tro ngay");

        xTaskCreate([](void* arg) {
            char* text = static_cast<char*>(arg);
            char cmd[64];

            ESP_LOGE(TAG, "=== BẮT ĐẦU QUY TRÌNH GỌI CẤP CỨU SIM 4G TỚI %s ===", EMERGENCY_PHONE_NUMBER);

            // 1. Kiểm tra kết nối UART & sóng 4G
            if (!SendAndLogSimAt("AT\r\n", "AT", 1000, "OK")) {
                ESP_LOGE(TAG, "Dung quy trinh vi ESP32 khong giao tiep duoc voi MKE-M21!");
                free(text);
                vTaskDelete(NULL);
                return;
            }
            SendAndLogSimAt("AT+CSQ\r\n", "AT+CSQ", 1000, "OK");
            SendAndLogSimAt("AT+CEREG?\r\n", "AT+CEREG?", 1000, "OK");

            // 2. Gửi SMS (đợi đúng dấu nhắc '>' giống chuẩn AT)
            SendAndLogSimAt("AT+CMGF=1\r\n", "AT+CMGF", 1000, "OK");
            SendAndLogSimAt("AT+CSCS=\"GSM\"\r\n", "AT+CSCS", 1000, "OK");

            snprintf(cmd, sizeof(cmd), "AT+CMGS=\"%s\"\r", EMERGENCY_PHONE_NUMBER);
            if (SendAndLogSimAt(cmd, "AT+CMGS", 2000, ">")) {
                ESP_LOGW(TAG, "Dang gui SMS (%d ky tu): %s", (int)strlen(text), text);
                uart_write_bytes(UART_SIM_PORT, text, strlen(text));
                vTaskDelay(pdMS_TO_TICKS(150));
                const char ctrl_z[] = "\x1A\r\n";
                uart_write_bytes(UART_SIM_PORT, ctrl_z, 3);
                ReadAndLogSimAt("SMS_SEND", 12000, "OK");
            } else {
                // Thoát trạng thái chờ nhập SMS nếu lỗi để không kẹt lệnh gọi phía sau
                const char esc = 27;
                uart_write_bytes(UART_SIM_PORT, &esc, 1);
                ESP_LOGE(TAG, "Khong nhan duoc '>' -> bo qua SMS, chuyen sang goi dien.");
            }

            // Nghỉ thêm 5 giây cho mạng 4G hoàn tất hẳn phiên SMS
            vTaskDelay(pdMS_TO_TICKS(5000));

            // 3. Quay số gọi thoại VoLTE và theo dõi trạng thái trong 25 giây
            snprintf(cmd, sizeof(cmd), "ATD%s;\r\n", EMERGENCY_PHONE_NUMBER);
            SendAndLogSimAt(cmd, "ATD", 2000, "OK");

            TickType_t call_start = xTaskGetTickCount();
            char buf[128];
            while ((xTaskGetTickCount() - call_start) < pdMS_TO_TICKS(25000)) {
                int n = uart_read_bytes(UART_SIM_PORT, reinterpret_cast<uint8_t*>(buf),
                                        sizeof(buf) - 1, pdMS_TO_TICKS(500));
                if (n > 0) {
                    buf[n] = '\0';
                    ESP_LOGI(TAG, "SIM CALL -> %s", buf);
                    if (strstr(buf, "NO CARRIER") != nullptr || strstr(buf, "BUSY") != nullptr) {
                        break;
                    }
                }
            }

            // Chủ động cúp máy để giải phóng kênh thoại
            SendAndLogSimAt("AT+CHUP\r\n", "AT+CHUP", 1500, "OK");

            free(text);
            vTaskDelete(NULL);
        }, "sim_sos_task", 4096, sms_payload, 5, nullptr);
    }


    // Tầng 2: Kích hoạt trạng thái chờ xác nhận 15 giây (nếu im lặng -> tự gọi SIM)
    void StartEmergencyVerification(EmergencyBranch branch, const char* reason, const char* screen_alert_vi) {
        if (emergency_state_ != kEmergencyNormal) {
            return;
        }

        emergency_state_ = kEmergencyPendingConfirm;
        emergency_branch_ = branch;
        emergency_pending_start_tick_ = xTaskGetTickCount();

        if (reason != nullptr) {
            strncpy(emergency_reason_, reason, sizeof(emergency_reason_) - 1);
            emergency_reason_[sizeof(emergency_reason_) - 1] = '\0';
        } else {
            strcpy(emergency_reason_, "Phat hien dau hieu bat thuong");
        }

        ESP_LOGW(TAG, "=== KÍCH HOẠT TẦNG 2 (CHỜ XÁC NHẬN 20s) | Nhánh=%d | Lý do: %s ===",
                 (int)branch, emergency_reason_);

        if (display_ != nullptr) {
            display_->ShowNotification(screen_alert_vi ? screen_alert_vi : "CẢNH BÁO KHẨN CẤP!", 15000);
        }

        // Xây dựng câu lệnh đánh thức AI để robot đọc to cảnh báo và mở micro nghe phản hồi
        std::string prompt;
        if (branch == kBranchCardiacNews2) {
            prompt = std::string("[CANH_BAO_Y_TE_KHAN_CAP] He thong do duoc chi so sinh ton bat thuong: ") +
                     emergency_reason_ +
                     ". Hay lap tuc hoi to, ngan gon de kiem tra nguoi dung con tinh tao khong (vi du: 'Canh bao! Chi so tim mach dang bat thuong, ban co on khong? Hay noi ro: Toi dang tinh tao!').";
        } else {
            prompt = std::string("[CANH_BAO_DOT_QUY_FAST] Nghi ngo dau hieu dot quy: ") +
                     emergency_reason_ +
                     ". Hay lap tuc yeu cau nguoi dung nhac lai cau mau de kiem tra giong noi (vi du: 'Canh bao nghi ngo dot quy! Hay noi ro rang cau sau: Toi dang hoan toan tinh tao!').";
        }

        Application::GetInstance().Schedule([prompt]() {
            auto& app = Application::GetInstance();
            // Chỉ chủ động đánh thức khi robot đang Idle; nếu đang trong phiên MCP tool thì AI sẽ tự đọc kết quả trả về
            if (app.GetDeviceState() == kDeviceStateIdle) {
                app.WakeWordInvoke(prompt);
            }
        });
    }

    // Đánh giá Nhánh 1: Biến cố Tim mạch & Hô hấp cấp dựa trên ngưỡng NEWS2
    bool EvaluateBranch1CardiacRisk(std::string& out_prompt_vi) {
        int news2_red_flags = 0;
        std::string reason_en = "";
        std::string detail_vi = "";

        // 1. Nhịp tim cực đoan theo NEWS2 (<= 40 hoặc >= 130 BPM)
        if (last_real_hr_ > 0.0f && (last_real_hr_ >= 130.0f || last_real_hr_ <= 40.0f)) {
            news2_red_flags += 2;
            reason_en += "Nhip tim nguy kich (" + std::to_string((int)last_real_hr_) + " BPM); ";
            detail_vi += "nhịp tim ở mức nguy hiểm (" + std::to_string((int)last_real_hr_) + " nhịp/phút), ";
        } else if (last_real_hr_ > 0.0f && (last_real_hr_ > 120.0f || last_real_hr_ < 50.0f)) {
            news2_red_flags += 1;
            reason_en += "Roi loan nhip tim (" + std::to_string((int)last_real_hr_) + " BPM); ";
            detail_vi += "nhịp tim bất thường (" + std::to_string((int)last_real_hr_) + " nhịp/phút), ";
        }

        // 2. Thiếu oxy máu cấp theo NEWS2 (SpO2 <= 91%)
        if (last_real_spo2_ > 0.0f && last_real_spo2_ <= 91.0f) {
            news2_red_flags += 2;
            reason_en += "SpO2 tut sau (" + std::to_string((int)last_real_spo2_) + "%); ";
            detail_vi += "nồng độ oxy máu SpO2 tụt thấp (" + std::to_string((int)last_real_spo2_) + "%), ";
        } else if (last_real_spo2_ > 0.0f && last_real_spo2_ <= 93.0f) {
            news2_red_flags += 1;
            reason_en += "SpO2 thap (" + std::to_string((int)last_real_spo2_) + "%); ";
        }

        // 3. Thân nhiệt nguy kịch theo NEWS2 (<= 35.0 C hoặc >= 39.0 C)
        if (last_real_body_temp_ > 0.0f && (last_real_body_temp_ <= 35.0f || last_real_body_temp_ >= 39.0f)) {
            news2_red_flags += 2;
            char buf[40];
            snprintf(buf, sizeof(buf), "Than nhiet nguy kich (%.1fC); ", last_real_body_temp_);
            reason_en += buf;
            detail_vi += "thân nhiệt ở ngưỡng nguy kịch, ";
        }

        // Đạt từ 2 điểm rủi ro trở lên -> Kích hoạt Tầng 2 (Hỏi xác nhận & Đếm ngược 15s)
        if (news2_red_flags >= 2) {
            StartEmergencyVerification(
                kBranchCardiacNews2,
                reason_en.c_str(),
                "CẢNH BÁO TIM MẠCH! Trả lời trong 15s hoặc hệ thống sẽ gọi cấp cứu!"
            );

            out_prompt_vi = " CẢNH BÁO KHẨN CẤP: Hệ thống phát hiện " + detail_vi +
                            "thuộc ngưỡng nguy hiểm theo thang điểm NEWS2. Bạn có đang thấy đau tức ngực, choáng váng hay khó thở không? "
                            "Nếu bạn không phản hồi trong 15 giây, tôi sẽ tự động nhắn tin và gọi điện cấp cứu ngay lập tức!";
            return true;
        }
        return false;
    }

    static void EmergencyWatchdogTask(void* arg) {
        CompactWifiBoardLCD* board = static_cast<CompactWifiBoardLCD*>(arg);
        TickType_t origin_tick = 0;

        while (true) {
            TickType_t now = xTaskGetTickCount();

            if (board->emergency_state_ == kEmergencyPendingConfirm) {
                if (origin_tick == 0) {
                    origin_tick = board->emergency_pending_start_tick_;
                }

                // Tạm giữ mốc đếm 15s khi robot đang nói câu hỏi xác nhận
                if (Application::GetInstance().GetDeviceState() == kDeviceStateSpeaking) {
                    board->emergency_pending_start_tick_ = now;
                }

                bool listen_timeout = (now - board->emergency_pending_start_tick_) >= pdMS_TO_TICKS(15000);
                bool max_timeout    = (now - origin_tick) >= pdMS_TO_TICKS(45000);

                if (listen_timeout || max_timeout) {
                    ESP_LOGE(TAG, "HẾT THỜI GIAN CHỜ PHẢN HỒI -> TỰ ĐỘNG GỌI SIM CẤP CỨU!");
                    origin_tick = 0;
                    board->ExecuteSimEmergencyCallAndSms(board->emergency_branch_, board->emergency_reason_);
                }
            } else {
                origin_tick = 0;
                if (board->emergency_state_ == kEmergencyTriggered) {
                    // Tự giải phóng khóa sau 30s khi test (khi dùng thực tế đổi cả đây và ExecuteSim thành 180000)
                    if ((now - board->last_emergency_call_tick_) >= pdMS_TO_TICKS(60000)) {
                        board->emergency_state_ = kEmergencyNormal;
                        board->emergency_branch_ = kBranchNone;
                        ESP_LOGI(TAG, "Hệ thống cảnh báo khẩn cấp đã tự động mở khóa về trạng thái sẵn sàng.");
                    }
                }
            }

            vTaskDelay(pdMS_TO_TICKS(500));
        }
    }

    void InitializeCamUart() {
        uart_config_t uart_config = {
            .baud_rate = UART_CAM_BAUD_RATE,
            .data_bits = UART_DATA_8_BITS,
            .parity = UART_PARITY_DISABLE,
            .stop_bits = UART_STOP_BITS_1,
            .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
            .source_clk = UART_SCLK_DEFAULT,
        };

        ESP_ERROR_CHECK(uart_driver_install(
            UART_CAM_PORT,
            4096,
            4096,
            0,
            nullptr,
            0
        ));

        ESP_ERROR_CHECK(uart_param_config(
            UART_CAM_PORT,
            &uart_config
        ));

        ESP_ERROR_CHECK(uart_set_pin(
            UART_CAM_PORT,
            UART_CAM_TX_GPIO,
            UART_CAM_RX_GPIO,
            UART_PIN_NO_CHANGE,
            UART_PIN_NO_CHANGE
        ));

        ESP_LOGI(TAG, "Camera UART initialized: TX=%d RX=%d baud=%d",
                UART_CAM_TX_GPIO,
                UART_CAM_RX_GPIO,
                UART_CAM_BAUD_RATE);   
    }

    void TestCamUart() {
        const char* message = "HELLO CAM\r\n";
        ESP_LOGI(TAG, "Sending: %s", message);
        int len = uart_write_bytes(
            UART_CAM_PORT,
            message,
            strlen(message)
        );

        ESP_LOGI(TAG, "UART sent: %d bytes", len);
    }

    void InitializeI2C() {
        // --- BUS 0: Tốc độ cao 400kHz cho MAX30102 ---
        i2c_master_bus_config_t bus_config_0 = {};
        bus_config_0.i2c_port = I2C_NUM_0;
        bus_config_0.sda_io_num = I2C_SDA_GPIO;
        bus_config_0.scl_io_num = I2C_SCL_GPIO;
        bus_config_0.clk_source = I2C_CLK_SRC_DEFAULT;
        bus_config_0.glitch_ignore_cnt = 7;
        bus_config_0.flags.enable_internal_pullup = true;
        ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config_0, &i2c_bus_handle_));

        i2c_device_config_t max30102_config = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = 0x57,
            .scl_speed_hz = 400000,
        };
        ESP_ERROR_CHECK(i2c_master_bus_add_device(i2c_bus_handle_, &max30102_config, &max30102_handle_));

        // --- BUS 1: Tốc độ chậm 100kHz cho Nhóm cảm biến còn lại ---
        i2c_master_bus_config_t bus_config_1 = {};
        bus_config_1.i2c_port = I2C_NUM_1;
        bus_config_1.sda_io_num = I2C_SDA_1_GPIO; // GPIO 10
        bus_config_1.scl_io_num = I2C_SCL_1_GPIO; // GPIO 11
        bus_config_1.clk_source = I2C_CLK_SRC_DEFAULT;
        bus_config_1.glitch_ignore_cnt = 7;
        bus_config_1.flags.enable_internal_pullup = true;
        ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config_1, &i2c_bus_handle_1_));

        i2c_device_config_t mlx90614_config = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = 0x5A,
            .scl_speed_hz = 100000,
        };
        ESP_ERROR_CHECK(i2c_master_bus_add_device(i2c_bus_handle_1_, &mlx90614_config, &mlx90614_handle_));

        ESP_LOGI(TAG, "I2C Dual Bus Initialized OK!");
    }

    void TestMLX90614() {
        if (mlx90614_sensor_ == nullptr) {
            ESP_LOGE(TAG, "MLX90614 sensor is not initialized");
            return;
        }

        float temperature = 0.0f;
        esp_err_t err = mlx90614_sensor_->ReadObjectTemp(&temperature);

        if (err == ESP_OK) {
            ESP_LOGI(TAG, "MLX90614 object temperature = %.2f C", temperature);
        } else {
            ESP_LOGE(TAG, "Failed to read MLX90614");
        }

        float latest_temperature = mlx90614_sensor_->GetLastObjectTemp();
        ESP_LOGI(TAG, "Latest stored temperature = %.2f C", latest_temperature);
    }

    static void MLX90614Task(void *arg) {
        CompactWifiBoardLCD* board = static_cast<CompactWifiBoardLCD*>(arg);

        while (true) {
            // Tạm nhường bus I2C_1 khi đang thực hiện đo thân nhiệt cho người dùng
            if (!board->is_measuring_body_temp_) {
                board->TestMLX90614();
            }
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }

    void InitializeMax30102Sensor() {
        if (max30102_handle_ == nullptr) {
            ESP_LOGE(TAG, "MAX30102 I2C handle is null");
            return;
        }

        max30102_sensor_ = new (std::nothrow) Max30102Sensor(max30102_handle_);

        if (max30102_sensor_ == nullptr) {
            ESP_LOGE(TAG, "Failed to allocate MAX30102 sensor");
            return;
        }

        if (!max30102_sensor_->IsReady()) {
            ESP_LOGE(TAG, "MAX30102 initialization failed");
            delete max30102_sensor_;
            max30102_sensor_ = nullptr;
            return;
        }

        BaseType_t task_result = xTaskCreatePinnedToCore(
            [](void* arg) {
                auto* sensor = static_cast<Max30102Sensor*>(arg);

                ESP_LOGI(TAG, "MAX30102 task started");

                TickType_t last_log_tick = xTaskGetTickCount();
                uint32_t read_error_count = 0;

                while (true) {
                    if (!sensor->Update()) {
                        ++read_error_count;
                    }

                    if ((xTaskGetTickCount() - last_log_tick) >= pdMS_TO_TICKS(1000)) {
                        last_log_tick = xTaskGetTickCount();

                        if (read_error_count > 0) {
                            ESP_LOGW(
                                TAG,
                                "MAX30102: %lu update errors in last interval",
                                static_cast<unsigned long>(read_error_count));
                            read_error_count = 0;
                        }

                        if (!sensor->IsReady()) {
                            ESP_LOGE(TAG, "MAX30102 is not ready");
                        } else if (!sensor->IsFingerDetected()) {
                            ESP_LOGI(TAG, "MAX30102: No finger detected");
                        } else if (!sensor->IsHeartRateValid() || !sensor->IsSpO2Valid()) {
                            ESP_LOGI(TAG, "MAX30102: Finger detected, measuring...");
                        } else {
                            ESP_LOGI(
                                TAG,
                                "MAX30102: HR=%.0f BPM, SpO2=%.0f%%",
                                sensor->GetHeartRate(),
                                sensor->GetSpO2());
                        }
                    }

                    vTaskDelay(pdMS_TO_TICKS(100));
                }
            },
            "max30102_task",
            4096,
            max30102_sensor_,
            3,
            nullptr,
            1);

        if (task_result != pdPASS) {
            ESP_LOGE(TAG, "Failed to create MAX30102 task");
            delete max30102_sensor_;
            max30102_sensor_ = nullptr;
        }
    }

    // Tác vụ chạy ngầm đo dữ liệu môi trường mỗi 1 giây
    static void EnvSensorTask(void *arg) {
        CompactWifiBoardLCD* board = static_cast<CompactWifiBoardLCD*>(arg);
        while (true) {
            // Tạm nhường bus I2C_1 khi đang thực hiện đo thân nhiệt cho người dùng
            if (board->env_sensor_ != nullptr && !board->is_measuring_body_temp_) {
                bool success = board->env_sensor_->Update(); 
                    
                float temp = board->env_sensor_->GetTemperature();
                float hum = board->env_sensor_->GetHumidity();
                float press = board->env_sensor_->GetPressure();

                if (success) {
                    ESP_LOGI(TAG, "EnvSensor [OK]: Nhiet do = %.2f C | Do am = %.2f %% | Ap suat = %.2f hPa", 
                             temp, hum, press);
                } else {
                    ESP_LOGE(TAG, "EnvSensor [LỖI]: Khong the doc du lieu tu AHT20 hoac BMP280! (Temp: %.2f C)", temp);
                }
            }
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }

    // Task 1: Đo cảm biến khí gas MQ-135 mỗi 2 giây
    static void Mq135Task(void *arg) {
        CompactWifiBoardLCD* board = static_cast<CompactWifiBoardLCD*>(arg);
        while (true) {
            if (board->mq135_sensor_ != nullptr) {
                int raw_val = board->mq135_sensor_->ReadRaw();
                if (raw_val >= 0) {
                    ESP_LOGI(TAG, "MQ-135 Air Quality Raw: %d", raw_val);
                }
            }
            vTaskDelay(pdMS_TO_TICKS(2000));
        }
    }

    // Task 2: Theo dõi điện áp Pin 2S lên Log & vẽ biểu tượng Pin 5 vạch (20/40/60/80/100)
    static void BatteryMonitorTask(void *arg) {
        CompactWifiBoardLCD* board = static_cast<CompactWifiBoardLCD*>(arg);
        while (true) {
            if (board->mq135_sensor_ != nullptr) {
                int raw_adc = 0;
                float v_gpio = 0.0f;
                float bat_v = 0.0f;
                int bat_level = 20;

                if (board->mq135_sensor_->ReadBatteryDetails(&raw_adc, &v_gpio, &bat_v, &bat_level)) {
                    ESP_LOGI(TAG, "[PIN 2S] RawADC=%d | V_GPIO8=%.3fV | V_Pin_Thuc=%.2fV | Muc=%d%% (%d/5 vach)",
                             raw_adc, v_gpio, bat_v, bat_level, bat_level / 20);

                    if (bat_v > 4.0f) {
                        board->current_battery_voltage_ = bat_v;

                        if (board->display_ != nullptr) {
                            if (bat_level != board->current_battery_percent_) {
                                board->current_battery_percent_ = bat_level;
                                DisplayLockGuard lock(board->display_);

                                // Vẽ lên lv_layer_top() để luôn nổi trên cùng, không bị giao diện chính che khuất
                                if (board->battery_pct_label_ == nullptr) {
                                    lv_obj_t* top_layer = lv_layer_top();

                                    // 1. Vỏ viên pin (rộng 27px, cao 14px)
                                    board->battery_icon_body_ = lv_obj_create(top_layer);
                                    lv_obj_set_size(board->battery_icon_body_, 27, 14);
                                    lv_obj_align(board->battery_icon_body_, LV_ALIGN_TOP_RIGHT, -8, 6);
                                    lv_obj_set_style_bg_opa(board->battery_icon_body_, LV_OPA_TRANSP, 0);
                                    lv_obj_set_style_border_opa(board->battery_icon_body_, LV_OPA_COVER, 0);
                                    lv_obj_set_style_border_width(board->battery_icon_body_, 2, 0);
                                    lv_obj_set_style_radius(board->battery_icon_body_, 2, 0);
                                    lv_obj_set_style_pad_all(board->battery_icon_body_, 0, 0);
                                    lv_obj_clear_flag(board->battery_icon_body_, LV_OBJ_FLAG_SCROLLABLE);

                                    // 2. Đầu cực dương (+) bên phải viên pin
                                    board->battery_icon_cap_ = lv_obj_create(top_layer);
                                    lv_obj_set_size(board->battery_icon_cap_, 2, 6);
                                    lv_obj_align(board->battery_icon_cap_, LV_ALIGN_TOP_RIGHT, -6, 10);
                                    lv_obj_set_style_bg_opa(board->battery_icon_cap_, LV_OPA_COVER, 0);
                                    lv_obj_set_style_border_width(board->battery_icon_cap_, 0, 0);
                                    lv_obj_set_style_radius(board->battery_icon_cap_, 1, 0);
                                    lv_obj_clear_flag(board->battery_icon_cap_, LV_OBJ_FLAG_SCROLLABLE);

                                    // 3. Tạo 5 vạch chia (mỗi vạch tương ứng 1/5 = 20% pin)
                                    for (int i = 0; i < 5; i++) {
                                        board->battery_bars_[i] = lv_obj_create(board->battery_icon_body_);
                                        lv_obj_set_size(board->battery_bars_[i], 3, 8);
                                        lv_obj_set_pos(board->battery_bars_[i], 2 + i * 4, 1);
                                        lv_obj_set_style_bg_opa(board->battery_bars_[i], LV_OPA_COVER, 0);
                                        lv_obj_set_style_border_width(board->battery_bars_[i], 0, 0);
                                        lv_obj_set_style_radius(board->battery_bars_[i], 0, 0);
                                        lv_obj_clear_flag(board->battery_bars_[i], LV_OBJ_FLAG_SCROLLABLE);
                                    }

                                    // 4. Nhãn số % nằm bên trái viên pin
                                    board->battery_pct_label_ = lv_label_create(top_layer);
                                    lv_obj_align(board->battery_pct_label_, LV_ALIGN_TOP_RIGHT, -39, 5);
                                    lv_obj_set_style_text_opa(board->battery_pct_label_, LV_OPA_COVER, 0);
                                }

                                // Mốc 20% -> Đổi sang MÀU ĐỎ (0xFF2A2A); từ 40% trở lên -> XANH SÁNG (0x00E676)
                                lv_color_t status_color = (bat_level <= 20)
                                    ? lv_color_hex(0xFF2A2A)
                                    : lv_color_hex(0x00E676);

                                lv_obj_set_style_border_color(board->battery_icon_body_, status_color, 0);
                                lv_obj_set_style_bg_color(board->battery_icon_cap_, status_color, 0);
                                lv_obj_set_style_text_color(board->battery_pct_label_, status_color, 0);

                                // Bật/tắt từng vạch theo 5 mốc (20%=1 vạch, 40%=2 vạch, ..., 100%=5 vạch)
                                int active_bars = bat_level / 20;
                                for (int i = 0; i < 5; i++) {
                                    if (i < active_bars) {
                                        lv_obj_clear_flag(board->battery_bars_[i], LV_OBJ_FLAG_HIDDEN);
                                        lv_obj_set_style_bg_color(board->battery_bars_[i], status_color, 0);
                                    } else {
                                        lv_obj_add_flag(board->battery_bars_[i], LV_OBJ_FLAG_HIDDEN);
                                    }
                                }

                                char pct_str[12];
                                snprintf(pct_str, sizeof(pct_str), "%d%%", bat_level);
                                lv_label_set_text(board->battery_pct_label_, pct_str);
                            }

                            // Nhắc nhở trên màn hình mỗi 60 giây khi pin ở mức đỏ 20%
                            TickType_t now = xTaskGetTickCount();
                            if (bat_level <= 20 &&
                                (board->last_low_bat_notify_tick_ == 0 ||
                                 (now - board->last_low_bat_notify_tick_) >= pdMS_TO_TICKS(60000))) {
                                board->last_low_bat_notify_tick_ = now;
                                char alert_msg[64];
                                snprintf(alert_msg, sizeof(alert_msg), "Pin yếu %d%% (%.1fV) - Cần sạc pin!", bat_level, bat_v);
                                board->display_->ShowNotification(alert_msg, 5000);
                            }
                        }
                    }
                }
            }
            vTaskDelay(pdMS_TO_TICKS(2000));
        }
    }

    static const char* GetVietnameseEmotionName(int id) {
        switch (id) {
            case 0: return "Tức giận (Angry)";
            case 1: return "Khó chịu (Disgust)";
            case 2: return "Lo lắng (Fear)";
            case 3: return "Vui vẻ (Happy)";
            case 4: return "Buồn bã (Sad)";
            case 5: return "Ngạc nhiên (Surprise)";
            default: return "Bình thường (Neutral)";
        }
    }

    static const char* GetConversationAdviceForAI(int id) {
        switch (id) {
            case 0: // Angry (>= 90%)
            case 1: // Disgust (>= 90%)
            case 2: // Fear (>= 90%)
            case 4: // Sad (>= 90%)
                return "GỢI Ý TINH TẾ (Độ tin cậy >= 90%): Người dùng có vẻ đang hơi mệt mỏi hoặc có tâm sự. "
                       "QUY TẮC: 1. Hãy trả lời đầy đủ, chính xác câu hỏi của người dùng trước. "
                       "2. Sau đó chỉ hỏi thăm thật nhẹ nhàng, khéo léo (1 câu ngắn). "
                       "3. Nếu người dùng muốn chia sẻ thì lắng nghe; nếu người dùng nói 'không sao' hoặc không muốn nhắc tới, TUYỆT ĐỐI KHÔNG gặng hỏi thêm mà chỉ gửi một lời chúc/lời khuyên tích cực nhẹ nhàng rồi trò chuyện bình thường.";
            case 3: // Happy (>= 90%)
            case 5: // Surprise (>= 90%)
                return "GỢI Ý TINH TẾ (Độ tin cậy >= 90%): Người dùng đang rất tươi tắn, tích cực. "
                       "Hãy trả lời câu hỏi của họ với giọng điệu vui vẻ, truyền năng lượng tích cực.";
            default: // Neutral hoặc đã hỏi rồi
                return "TRẠNG THÁI BÌNH THƯỜNG: Tập trung 100% trả lời đúng trọng tâm câu hỏi của người dùng. Tuyệt đối không nhắc đến biểu cảm hay tâm trạng.";
        }
    }

    // Tác vụ chạy ngầm đọc dữ liệu liên tục từ UART_CAM_PORT (GPIO 18 RX)
    static void CamUartTask(void *arg) {
        CompactWifiBoardLCD* board = static_cast<CompactWifiBoardLCD*>(arg);
        uint8_t rx_byte = 0;
        char line_buf[64];
        size_t line_pos = 0;
        TickType_t idle_since_tick = xTaskGetTickCount();

        ESP_LOGI(TAG, "CamUartTask started on UART_PORT=%d (RX=%d, TX=%d)",
                 UART_CAM_PORT, UART_CAM_RX_GPIO, UART_CAM_TX_GPIO);

        while (true) {
            if (Application::GetInstance().GetDeviceState() == kDeviceStateIdle) {
                if (board->emotion_already_addressed_ &&
                    (xTaskGetTickCount() - idle_since_tick) >= pdMS_TO_TICKS(180000)) {
                    board->emotion_already_addressed_ = false;
                }
            } else {
                idle_since_tick = xTaskGetTickCount();
            }

            int len = uart_read_bytes(UART_CAM_PORT, &rx_byte, 1, pdMS_TO_TICKS(100));
            if (len > 0) {
                char c = static_cast<char>(rx_byte);

                if (c == '\n' || c == '\r') {
                    if (line_pos > 0) {
                        line_buf[line_pos] = '\0';
                        line_pos = 0;

                        if (strncmp(line_buf, "@EMO:", 5) == 0) {
                            int id = 6;
                            char lbl[16] = {0};
                            int conf = 0;

                            if (sscanf(line_buf + 5, "%d,%15[^,],%d", &id, lbl, &conf) == 3) {
                                if (id >= 0 && id <= 6) {
                                    board->cam_emotion_id_ = id;
                                    strncpy(board->cam_emotion_label_, lbl, sizeof(board->cam_emotion_label_) - 1);
                                    board->cam_emotion_label_[sizeof(board->cam_emotion_label_) - 1] = '\0';
                                    board->cam_emotion_conf_ = conf;
                                    board->cam_last_update_tick_ = xTaskGetTickCount();

                                    if (id != 6 && conf >= EMOTION_CONF_THRESHOLD) {
                                        if (id == board->streak_emotion_id_) {
                                            board->streak_count_++;
                                        } else {
                                            board->streak_emotion_id_ = id;
                                            board->streak_count_ = 1;
                                        }

                                        if (board->streak_count_ >= 2) {
                                            board->verified_expressive_id_ = id;
                                            strncpy(board->verified_expressive_label_, lbl, sizeof(board->verified_expressive_label_) - 1);
                                            board->verified_expressive_label_[sizeof(board->verified_expressive_label_) - 1] = '\0';
                                            board->verified_expressive_conf_ = conf;
                                            board->verified_expressive_tick_ = xTaskGetTickCount();
                                        }
                                    } else {
                                        board->streak_emotion_id_ = 6;
                                        board->streak_count_ = 0;
                                    }

                                    ESP_LOGI(TAG, "CamUART [OK]: ID=%d (%s) | Tin cay=%d%%",
                                             id, board->cam_emotion_label_, conf);
                                }
                            }
                        }
                    }
                } else if (line_pos < sizeof(line_buf) - 1) {
                    line_buf[line_pos++] = c;
                } else {
                    line_pos = 0;
                }
            }
        }
    }

public:
    CompactWifiBoardLCD() :
        boot_button_(BOOT_BUTTON_GPIO) {
        InitializeSpi();
        InitializeLcdDisplay();
        InitializeButtons();
        InitializeI2C();
        InitializeMax30102Sensor();

        mlx90614_sensor_ = new Mlx90614Sensor(mlx90614_handle_);
        xTaskCreatePinnedToCore(MLX90614Task, "MLX90614Task", 4096, this, 3, nullptr, 1);
        env_sensor_ = new Aht20Bmp280Sensor(i2c_bus_handle_1_);
        xTaskCreatePinnedToCore(EnvSensorTask, "EnvSensorTask", 4096, this, 3, nullptr, 1);
        mq135_sensor_ = new Mq135Sensor((gpio_num_t)MP135_GPIO);
        mq135_sensor_->InitBatteryChannel((gpio_num_t)PIN_GPIO);
        xTaskCreatePinnedToCore(Mq135Task, "Mq135Task", 2048, this, 3, nullptr, 1);
        xTaskCreatePinnedToCore(BatteryMonitorTask, "BatteryMonitorTask", 4096, this, 3, nullptr, 1);

        InitializeTools();
        InitializeCamUart();
        TestCamUart();
        xTaskCreatePinnedToCore(CamUartTask, "CamUartTask", 4096, this, 3, nullptr, 1);
        InitializeSimUart();
        xTaskCreatePinnedToCore(EmergencyWatchdogTask, "EmergencyWatchdog", 4096, this, 4, nullptr, 1);

        if (mlx90614_sensor_ == nullptr || !mlx90614_sensor_->IsReady()) {
            ESP_LOGE(TAG, "MLX90614 sensor is not ready");
        } else {
            ESP_LOGI(TAG, "MLX90614 sensor is ready");
        }   
        if (DISPLAY_BACKLIGHT_PIN != GPIO_NUM_NC) {
            GetBacklight()->RestoreBrightness();
        }
    }

    virtual Led* GetLed() override {
        static SingleLed led(BUILTIN_LED_GPIO);
        return &led;
    }

    virtual AudioCodec* GetAudioCodec() override {
#ifdef AUDIO_I2S_METHOD_SIMPLEX
        static NoAudioCodecSimplex audio_codec(AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_SPK_GPIO_BCLK, AUDIO_I2S_SPK_GPIO_LRCK, AUDIO_I2S_SPK_GPIO_DOUT, AUDIO_I2S_MIC_GPIO_SCK, AUDIO_I2S_MIC_GPIO_WS, AUDIO_I2S_MIC_GPIO_DIN);
#else
        static NoAudioCodecDuplex audio_codec(AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_GPIO_BCLK, AUDIO_I2S_GPIO_WS, AUDIO_I2S_GPIO_DOUT, AUDIO_I2S_GPIO_DIN);
#endif
        return &audio_codec;
    }

    virtual Display* GetDisplay() override {
        return display_;
    }

    virtual Backlight* GetBacklight() override {
        if (DISPLAY_BACKLIGHT_PIN != GPIO_NUM_NC) {
            static PwmBacklight backlight(DISPLAY_BACKLIGHT_PIN, DISPLAY_BACKLIGHT_OUTPUT_INVERT);
            return &backlight;
        }
        return nullptr;
    }
};

DECLARE_BOARD(CompactWifiBoardLCD);