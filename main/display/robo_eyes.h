#ifndef ROBO_EYES_H
#define ROBO_EYES_H

#include <lvgl.h>
#include <esp_random.h>
#include <cstring>
#include <cmath>
#include "application.h"

class RoboEyes {
public:
    RoboEyes(lv_obj_t* parent, int screen_w, int screen_h) {
        // Khung chứa toàn bộ khuôn mặt Robot ở giữa màn hình
        face_w_ = screen_w;
        face_h_ = screen_h - 36; // Chừa 36px phía trên cho thanh WiFi & Đồng hồ

        canvas_ = lv_obj_create(parent);
        lv_obj_set_size(canvas_, face_w_, face_h_);
        lv_obj_set_style_bg_opa(canvas_, LV_OPA_TRANSP, 0);
        lv_obj_set_style_border_width(canvas_, 0, 0);
        lv_obj_set_style_pad_all(canvas_, 0, 0);
        lv_obj_set_scrollbar_mode(canvas_, LV_SCROLLBAR_MODE_OFF);
        lv_obj_center(canvas_);

        // Tính toán kích thước mắt tỷ lệ chuẩn theo độ phân giải màn hình
        base_eye_w_ = (screen_w * 28) / 100; // ~68px trên màn 240px
        base_eye_h_ = (screen_h * 30) / 100; // ~72-90px
        if (base_eye_h_ > 92) base_eye_h_ = 92;
        eye_gap_ = (screen_w * 12) / 100;    // Khoảng cách giữa 2 mắt

        CreateEyeWidgets(left_, true);
        CreateEyeWidgets(right_, false);

        SetEmotion("neutral");

        // Timer chạy hiệu ứng 25 FPS (40ms/frame)
        anim_timer_ = lv_timer_create(TimerCallback, 40, this);
    }

    ~RoboEyes() {
        if (anim_timer_ != nullptr) {
            lv_timer_delete(anim_timer_);
            anim_timer_ = nullptr;
        }
    }

    void SetEmotion(const char* emotion) {
        if (emotion == nullptr) return;
        ApplyMoodByName(emotion, false);
    }

private:
    enum Mood {
        MOOD_NEUTRAL,
        MOOD_HAPPY,      // Cười tít mắt (^ ^) + nhún nhảy
        MOOD_PUPPY,      // Nũng nịu / Mắt cún con to tròn long lanh + má hồng
        MOOD_WINK,       // Nháy mắt tinh nghịch (; )) + nghiêng đầu
        MOOD_SHY,        // Ngại ngùng / Yêu thương bẽn lẽn + má ửng hồng đậm
        MOOD_EXCITED,    // Hào hứng / Tò mò mắt sáng lấp lánh
        MOOD_ANGRY,      // Giận dỗi (\ /)
        MOOD_SAD,        // Buồn (/ \)
        MOOD_SURPRISED,  // Ngạc nhiên tròn xoe
        MOOD_THINKING,   // Suy tư liếc lên
        MOOD_SLEEPY      // Buồn ngủ lim dim
    };

    static constexpr int SLANT_STEPS = 5;

    struct EyePart {
        lv_obj_t* container = nullptr;
        lv_obj_t* base = nullptr;
        lv_obj_t* shine = nullptr;
        lv_obj_t* shine_small = nullptr;
        lv_obj_t* cheek_mask = nullptr;
        lv_obj_t* top_lid = nullptr;
        lv_obj_t* slant_bars[SLANT_STEPS] = {nullptr};
        lv_obj_t* blush = nullptr;
        bool is_left = true;
    };

    lv_obj_t* canvas_ = nullptr;
    lv_timer_t* anim_timer_ = nullptr;
    EyePart left_, right_;

    int face_w_ = 240;
    int face_h_ = 200;
    int base_eye_w_ = 66;
    int base_eye_h_ = 80;
    int eye_gap_ = 28;

    Mood current_mood_ = MOOD_NEUTRAL;
    bool is_auto_submood_ = false;
    lv_color_t eye_color_ = lv_color_hex(0x00E5FF);

    // Biến nội suy chuyển động mượt (Lerp)
    float cur_w_ = 66.0f, target_w_ = 66.0f;
    float cur_h_ = 80.0f, target_h_ = 80.0f;
    float cur_gaze_x_ = 0.0f, target_gaze_x_ = 0.0f;
    float cur_gaze_y_ = 0.0f, target_gaze_y_ = 0.0f;
    float cur_cheek_ = 0.0f, target_cheek_ = 0.0f;
    float cur_toplid_ = 0.0f, target_toplid_ = 0.0f;
    float cur_tilt_ = 0.0f, target_tilt_ = 0.0f;       // Độ nghiêng đầu ảo (px)
    float cur_blush_ = 0.0f, target_blush_ = 0.0f;     // Độ đậm má hồng (0.0 -> 1.0)
    int target_slant_ = 0; // 0: phẳng, 1: giận (\ /), -1: buồn (/ \), -2: cún con nũng nịu nhẹ

    bool is_blinking_ = false;
    int blink_step_ = 0;
    int pending_blinks_ = 0; // Hỗ trợ chớp mắt kép (double-blink)

    uint32_t tick_count_ = 0;
    uint32_t next_blink_tick_ = 45;
    uint32_t next_saccade_tick_ = 30;
    uint32_t next_cute_action_tick_ = 60;
    uint32_t lingering_cute_until_tick_ = 0;

    bool wink_left_ = false;
    bool wink_right_ = false;
    bool bounce_anim_ = false;
    bool shake_anim_ = false;
    bool sparkle_anim_ = false;

    DeviceState last_dev_state_ = kDeviceStateUnknown;

    void TriggerDoubleBlink() {
        is_blinking_ = true;
        blink_step_ = 0;
        pending_blinks_ = 1; // Chớp thêm 1 nhịp nữa ngay sau nhịp đầu
    }

    void ApplyMoodByName(const char* emotion, bool from_auto_cycle) {
        is_auto_submood_ = from_auto_cycle;

        // Reset thông số mục tiêu về mặc định
        target_w_ = (float)base_eye_w_;
        target_h_ = (float)base_eye_h_;
        target_cheek_ = 0.0f;
        target_toplid_ = 0.0f;
        target_slant_ = 0;
        target_tilt_ = 0.0f;
        target_blush_ = 0.0f;
        wink_left_ = false;
        wink_right_ = false;
        bounce_anim_ = false;
        shake_anim_ = false;
        sparkle_anim_ = false;

        if (strcmp(emotion, "happy") == 0 || strcmp(emotion, "laughing") == 0 ||
            strcmp(emotion, "funny") == 0 || strcmp(emotion, "delicious") == 0) {
            current_mood_ = MOOD_HAPPY;
            eye_color_ = lv_color_hex(0x00FFAA); // Xanh ngọc tươi tắn
            target_cheek_ = 0.60f;               // Đẩy má dưới lên tạo mắt cười cong ^ ^
            target_h_ = base_eye_h_ * 0.92f;
            target_blush_ = 0.85f;               // Má hồng ửng lên khi cười
            bounce_anim_ = true;
            sparkle_anim_ = true;
        }
        else if (strcmp(emotion, "puppy") == 0 || strcmp(emotion, "relaxed") == 0 ||
                 strcmp(emotion, "silly") == 0) {
            // Biểu cảm Nũng nịu / Mắt cún con long lanh
            current_mood_ = MOOD_PUPPY;
            eye_color_ = lv_color_hex(0x00E5FF);
            target_w_ = base_eye_w_ * 1.08f;
            target_h_ = base_eye_h_ * 1.12f;     // Mắt mở to tròn ngây thơ
            target_cheek_ = 0.18f;               // Hơi cong nhẹ mí dưới
            target_slant_ = -2;                  // Mép ngoài hơi cụp nhẹ kiểu cún con
            target_tilt_ = (esp_random() % 2 == 0) ? 5.0f : -5.0f; // Nghiêng đầu làm nũng
            target_blush_ = 0.90f;               // Má hồng rõ
            sparkle_anim_ = true;                // Đốm sáng trong mắt rung rinh
        }
        else if (strcmp(emotion, "loving") == 0 || strcmp(emotion, "kissy") == 0 ||
                 strcmp(emotion, "shy") == 0 || strcmp(emotion, "embarrassed") == 0 ||
                 strcmp(emotion, "confident") == 0) {
            // Biểu cảm Yêu thương / Ngại ngùng bẽn lẽn
            current_mood_ = MOOD_SHY;
            eye_color_ = lv_color_hex(0xFF5292); // Hồng ngọt ngào
            target_cheek_ = 0.48f;
            target_toplid_ = 0.16f;              // Hơi khép nhẹ bẽn lẽn
            target_tilt_ = -6.0f;                // Nghiêng đầu thẹn thùng
            target_gaze_x_ = -8.0f;              // Liếc nhẹ sang bên
            target_gaze_y_ = 4.0f;
            target_blush_ = 1.0f;                // Má ửng hồng đậm nhất
            bounce_anim_ = true;
            sparkle_anim_ = true;
        }
        else if (strcmp(emotion, "wink") == 0 || strcmp(emotion, "winking") == 0 ||
                 strcmp(emotion, "cool") == 0) {
            // Biểu cảm Tinh nghịch / Nháy 1 mắt kèm nghiêng đầu
            current_mood_ = MOOD_WINK;
            eye_color_ = lv_color_hex(0x00F0FF);
            target_cheek_ = 0.45f;
            target_blush_ = 0.80f;
            if (esp_random() % 2 == 0) {
                wink_right_ = true;
                target_tilt_ = 6.0f;
            } else {
                wink_left_ = true;
                target_tilt_ = -6.0f;
            }
            bounce_anim_ = true;
        }
        else if (strcmp(emotion, "excited") == 0) {
            // Biểu cảm Hào hứng / Tò mò
            current_mood_ = MOOD_EXCITED;
            eye_color_ = lv_color_hex(0x40FFDC);
            target_w_ = base_eye_w_ * 1.12f;
            target_h_ = base_eye_h_ * 1.14f;
            target_blush_ = 0.75f;
            target_tilt_ = (esp_random() % 2 == 0) ? 4.0f : -4.0f;
            bounce_anim_ = true;
            sparkle_anim_ = true;
            TriggerDoubleBlink();
        }
        else if (strcmp(emotion, "angry") == 0) {
            current_mood_ = MOOD_ANGRY;
            eye_color_ = lv_color_hex(0xFF3D00);
            target_slant_ = 1;                   // Mí mắt xếch chéo vào trong (\ /)
            target_h_ = base_eye_h_ * 0.82f;
            target_blush_ = 0.40f;               // Phùng má giận dỗi dễ thương
            shake_anim_ = true;
        }
        else if (strcmp(emotion, "sad") == 0 || strcmp(emotion, "crying") == 0) {
            current_mood_ = MOOD_SAD;
            eye_color_ = lv_color_hex(0x2979FF);
            target_slant_ = -1;                  // Mí mắt cụp xuống hai bên (/ \)
            target_toplid_ = 0.22f;
            target_gaze_x_ = 0.0f;
            target_gaze_y_ = 10.0f;
            target_tilt_ = -4.0f;
            sparkle_anim_ = true;                // Mắt rưng rưng
        }
        else if (strcmp(emotion, "surprised") == 0 || strcmp(emotion, "shocked") == 0) {
            current_mood_ = MOOD_SURPRISED;
            eye_color_ = lv_color_hex(0x80D8FF);
            target_w_ = base_eye_w_ * 1.14f;
            target_h_ = base_eye_h_ * 1.16f;
            target_gaze_x_ = 0.0f;
            target_gaze_y_ = 0.0f;
            shake_anim_ = true;
            TriggerDoubleBlink();
        }
        else if (strcmp(emotion, "thinking") == 0 || strcmp(emotion, "confused") == 0) {
            current_mood_ = MOOD_THINKING;
            eye_color_ = lv_color_hex(0xFFD600);
            target_toplid_ = 0.18f;
            target_gaze_x_ = 12.0f;
            target_gaze_y_ = -10.0f;
            target_tilt_ = 6.0f;                 // Nghiêng đầu suy nghĩ
        }
        else if (strcmp(emotion, "sleepy") == 0 || strcmp(emotion, "sleeping") == 0) {
            current_mood_ = MOOD_SLEEPY;
            eye_color_ = lv_color_hex(0x0088AA);
            target_toplid_ = 0.72f;
            target_gaze_x_ = 0.0f;
            target_gaze_y_ = 6.0f;
        }
        else {
            // Mặc định: neutral
            current_mood_ = MOOD_NEUTRAL;
            eye_color_ = lv_color_hex(0x00E5FF);
            target_blush_ = 0.20f; // Phớt hồng rất nhẹ tạo nét dễ thương tự nhiên
        }

        lv_obj_set_style_bg_color(left_.base, eye_color_, 0);
        lv_obj_set_style_bg_color(right_.base, eye_color_, 0);
    }

    void CreateEyeWidgets(EyePart& eye, bool is_left) {
        eye.is_left = is_left;

        // 0. Vệt má hồng (Blush) nằm ngay dưới mắt trên nền canvas_
        eye.blush = lv_obj_create(canvas_);
        int blush_w = (base_eye_w_ * 46) / 100;
        int blush_h = (base_eye_h_ * 16) / 100;
        if (blush_h < 8) blush_h = 8;
        lv_obj_set_size(eye.blush, blush_w, blush_h);
        lv_obj_set_style_radius(eye.blush, LV_RADIUS_CIRCLE, 0);
        lv_obj_set_style_bg_color(eye.blush, lv_color_hex(0xFF5C93), 0);
        lv_obj_set_style_bg_opa(eye.blush, LV_OPA_0, 0);
        lv_obj_set_style_border_width(eye.blush, 0, 0);
        lv_obj_set_scrollbar_mode(eye.blush, LV_SCROLLBAR_MODE_OFF);

        // Khung chứa từng mắt
        eye.container = lv_obj_create(canvas_);
        lv_obj_set_size(eye.container, base_eye_w_ + 8, base_eye_h_ + 8);
        lv_obj_set_style_bg_opa(eye.container, LV_OPA_TRANSP, 0);
        lv_obj_set_style_border_width(eye.container, 0, 0);
        lv_obj_set_style_pad_all(eye.container, 0, 0);
        lv_obj_set_scrollbar_mode(eye.container, LV_SCROLLBAR_MODE_OFF);

        // 1. Tròng mắt phát sáng
        eye.base = lv_obj_create(eye.container);
        lv_obj_set_size(eye.base, base_eye_w_, base_eye_h_);
        lv_obj_set_style_radius(eye.base, 22, 0);
        lv_obj_set_style_bg_color(eye.base, lv_color_hex(0x00E5FF), 0);
        lv_obj_set_style_bg_opa(eye.base, LV_OPA_COVER, 0);
        lv_obj_set_style_border_width(eye.base, 0, 0);
        lv_obj_set_scrollbar_mode(eye.base, LV_SCROLLBAR_MODE_OFF);
        lv_obj_center(eye.base);

        // 2a. Đốm sáng phản quang lớn (góc trên trái) giúp mắt long lanh
        eye.shine = lv_obj_create(eye.base);
        int shine_sz = (base_eye_w_ * 24) / 100;
        if (shine_sz < 10) shine_sz = 10;
        lv_obj_set_size(eye.shine, shine_sz, shine_sz);
        lv_obj_set_style_radius(eye.shine, LV_RADIUS_CIRCLE, 0);
        lv_obj_set_style_bg_color(eye.shine, lv_color_hex(0xFFFFFF), 0);
        lv_obj_set_style_bg_opa(eye.shine, LV_OPA_90, 0);
        lv_obj_set_style_border_width(eye.shine, 0, 0);
        lv_obj_align(eye.shine, LV_ALIGN_TOP_LEFT, 9, 9);

        // 2b. Đốm sáng phản quang nhỏ thứ 2 (góc dưới phải - chuẩn mắt cún con Anime)
        eye.shine_small = lv_obj_create(eye.base);
        int small_sz = shine_sz / 2;
        if (small_sz < 5) small_sz = 5;
        lv_obj_set_size(eye.shine_small, small_sz, small_sz);
        lv_obj_set_style_radius(eye.shine_small, LV_RADIUS_CIRCLE, 0);
        lv_obj_set_style_bg_color(eye.shine_small, lv_color_hex(0xFFFFFF), 0);
        lv_obj_set_style_bg_opa(eye.shine_small, LV_OPA_80, 0);
        lv_obj_set_style_border_width(eye.shine_small, 0, 0);
        lv_obj_align(eye.shine_small, LV_ALIGN_BOTTOM_RIGHT, -10, -12);

        // 3. Mặt nạ má dưới (Cheek mask) để tạo mắt cười cong hình bán nguyệt (^ ^)
        eye.cheek_mask = lv_obj_create(eye.container);
        lv_obj_set_size(eye.cheek_mask, base_eye_w_ * 1.3f, base_eye_h_);
        lv_obj_set_style_radius(eye.cheek_mask, LV_RADIUS_CIRCLE, 0);
        lv_obj_set_style_bg_color(eye.cheek_mask, lv_color_hex(0x000000), 0);
        lv_obj_set_style_bg_opa(eye.cheek_mask, LV_OPA_COVER, 0);
        lv_obj_set_style_border_width(eye.cheek_mask, 0, 0);
        lv_obj_align(eye.cheek_mask, LV_ALIGN_BOTTOM_MID, 0, base_eye_h_);

        // 4. Mí mắt trên (Top lid) để chớp mắt và nháy mắt
        eye.top_lid = lv_obj_create(eye.container);
        lv_obj_set_size(eye.top_lid, base_eye_w_ + 8, 0);
        lv_obj_set_style_radius(eye.top_lid, 0, 0);
        lv_obj_set_style_bg_color(eye.top_lid, lv_color_hex(0x000000), 0);
        lv_obj_set_style_bg_opa(eye.top_lid, LV_OPA_COVER, 0);
        lv_obj_set_style_border_width(eye.top_lid, 0, 0);
        lv_obj_align(eye.top_lid, LV_ALIGN_TOP_MID, 0, 0);

        // 5. Các dải cắt chéo mí mắt (tạo mắt giận \ /, mắt buồn / \, hoặc mắt cún con nũng nịu)
        int step_w = (base_eye_w_ + 10) / SLANT_STEPS;
        for (int i = 0; i < SLANT_STEPS; i++) {
            eye.slant_bars[i] = lv_obj_create(eye.container);
            lv_obj_set_size(eye.slant_bars[i], step_w + 2, 0);
            lv_obj_set_style_radius(eye.slant_bars[i], 0, 0);
            lv_obj_set_style_bg_color(eye.slant_bars[i], lv_color_hex(0x000000), 0);
            lv_obj_set_style_bg_opa(eye.slant_bars[i], LV_OPA_COVER, 0);
            lv_obj_set_style_border_width(eye.slant_bars[i], 0, 0);
            lv_obj_align(eye.slant_bars[i], LV_ALIGN_TOP_LEFT, i * step_w, 0);
        }
    }

    static void TimerCallback(lv_timer_t* timer) {
        RoboEyes* self = static_cast<RoboEyes*>(lv_timer_get_user_data(timer));
        if (self != nullptr) {
            self->UpdateFrame();
        }
    }

    void HandleConversationState(DeviceState dev_state) {
        // Phát hiện thời điểm chuyển trạng thái cuộc trò chuyện
        if (dev_state != last_dev_state_) {
            if (dev_state == kDeviceStateListening) {
                // Vừa bắt đầu lắng nghe người dùng nói: Mở mắt to tròn long lanh + chớp mắt kép
                ApplyMoodByName("puppy", true);
                target_gaze_x_ = 0.0f;
                target_gaze_y_ = -4.0f; // Hơi ngước nhẹ chăm chú lắng nghe
                TriggerDoubleBlink();
                next_cute_action_tick_ = tick_count_ + 55;
            }
            else if (dev_state == kDeviceStateSpeaking) {
                // Bắt đầu trả lời: Nếu đang ở neutral hoặc submood tự động, bật ngay biểu cảm tươi tắn
                if (current_mood_ == MOOD_NEUTRAL || is_auto_submood_) {
                    ApplyMoodByName("happy", true);
                }
                next_cute_action_tick_ = tick_count_ + 65;
            }
            else if (dev_state == kDeviceStateIdle &&
                     (last_dev_state_ == kDeviceStateSpeaking || last_dev_state_ == kDeviceStateListening)) {
                // Vừa kết thúc câu nói: Giữ nét mặt nũng nịu đáng yêu thêm 4 giây như lưu luyến
                ApplyMoodByName("puppy", true);
                lingering_cute_until_tick_ = tick_count_ + 100;
                next_cute_action_tick_ = tick_count_ + 120;
            }
            last_dev_state_ = dev_state;
        }

        // Kịch bản tự động biến hóa biểu cảm theo từng giai đoạn
        if (dev_state == kDeviceStateListening) {
            // Khi đang lắng nghe: cứ mỗi 2.2 - 3.2 giây nghiêng đầu nhẹ qua lại & chớp mắt kép chăm chú
            if (tick_count_ >= next_cute_action_tick_) {
                int act = esp_random() % 3;
                if (act == 0) {
                    target_tilt_ = 5.5f;
                    target_gaze_x_ = -5.0f;
                } else if (act == 1) {
                    target_tilt_ = -5.5f;
                    target_gaze_x_ = 5.0f;
                } else {
                    target_tilt_ = 0.0f;
                    target_gaze_x_ = 0.0f;
                    TriggerDoubleBlink();
                }
                target_blush_ = 0.85f;
                sparkle_anim_ = true;
                next_cute_action_tick_ = tick_count_ + 55 + (esp_random() % 30);
            }
        }
        else if (dev_state == kDeviceStateSpeaking) {
            // Khi AI đang nói chuyện: Nếu ở chế độ mặc định hoặc tự động,
            // cứ mỗi 2.8 - 4 giây sẽ tự động đan xen bộ 5 biểu cảm đáng yêu/nũng nịu/vui vẻ
            if ((current_mood_ == MOOD_NEUTRAL || is_auto_submood_) &&
                tick_count_ >= next_cute_action_tick_) {
                static const char* kCuteSpeakingMoods[] = {
                    "happy",    // Vui vẻ tít mắt ^ ^
                    "puppy",    // Nũng nịu mắt cún con long lanh
                    "wink",     // Nháy mắt tinh nghịch ; )
                    "shy",      // Ngại ngùng yêu thương má hồng
                    "excited"   // Hào hứng mắt sáng lấp lánh
                };
                int idx = esp_random() % 5;
                ApplyMoodByName(kCuteSpeakingMoods[idx], true);
                next_cute_action_tick_ = tick_count_ + 70 + (esp_random() % 35);
            }
        }
        else if (dev_state == kDeviceStateIdle) {
            // Khi đang rảnh rỗi chờ đợi: Thỉnh thoảng (6 - 10 giây) tự làm 1 cử chỉ dễ thương ngắn
            if (lingering_cute_until_tick_ > 0 && tick_count_ >= lingering_cute_until_tick_) {
                lingering_cute_until_tick_ = 0;
                if (is_auto_submood_) {
                    ApplyMoodByName("neutral", false);
                }
            }
            if (current_mood_ == MOOD_NEUTRAL && tick_count_ >= next_cute_action_tick_) {
                int r = esp_random() % 100;
                if (r < 35) {
                    ApplyMoodByName("puppy", true);
                    lingering_cute_until_tick_ = tick_count_ + 75; // Làm nũng 3 giây
                } else if (r < 60) {
                    ApplyMoodByName("wink", true);
                    lingering_cute_until_tick_ = tick_count_ + 45; // Nháy mắt 1.8 giây
                } else if (r < 80) {
                    ApplyMoodByName("happy", true);
                    lingering_cute_until_tick_ = tick_count_ + 60; // Cười tươi 2.4 giây
                } else {
                    TriggerDoubleBlink();
                }
                next_cute_action_tick_ = tick_count_ + 160 + (esp_random() % 100);
            }
        }
    }

    void UpdateFrame() {
        tick_count_++;

        DeviceState dev_state = Application::GetInstance().GetDeviceState();
        HandleConversationState(dev_state);

        // 1. Tự động liếc mắt ngẫu nhiên (Saccades)
        if (tick_count_ >= next_saccade_tick_) {
            if (current_mood_ == MOOD_NEUTRAL || current_mood_ == MOOD_HAPPY ||
                current_mood_ == MOOD_PUPPY || current_mood_ == MOOD_EXCITED) {
                int r = esp_random() % 100;
                if (r < 50) {
                    target_gaze_x_ = 0.0f;
                    target_gaze_y_ = 0.0f;
                } else {
                    target_gaze_x_ = (float)((int)(esp_random() % 23) - 11); // -11..+11 px
                    target_gaze_y_ = (float)((int)(esp_random() % 13) - 6);  // -6..+6 px
                }
            }
            next_saccade_tick_ = tick_count_ + 30 + (esp_random() % 40);
        }

        // 2. Tự động chớp mắt (Auto-blink & Double-blink)
        if (!is_blinking_ && tick_count_ >= next_blink_tick_) {
            is_blinking_ = true;
            blink_step_ = 0;
            // 25% cơ hội chớp mắt kép đáng yêu
            pending_blinks_ = ((esp_random() % 100) < 25) ? 1 : 0;
        }

        float blink_lid = 0.0f;
        if (is_blinking_) {
            blink_step_++;
            if (blink_step_ == 1) blink_lid = 0.65f;
            else if (blink_step_ == 2) blink_lid = 1.0f; // Nhắm hẳn
            else if (blink_step_ == 3) blink_lid = 0.45f;
            else {
                if (pending_blinks_ > 0) {
                    pending_blinks_--;
                    blink_step_ = 0; // Lặp lại nhịp chớp thứ 2 ngay lập tức
                } else {
                    is_blinking_ = false;
                    next_blink_tick_ = tick_count_ + 55 + (esp_random() % 55);
                }
            }
        }

        // 3. Nội suy mượt (Smooth Lerp) vị trí, kích thước, độ nghiêng đầu và má hồng
        cur_w_ += (target_w_ - cur_w_) * 0.32f;
        cur_h_ += (target_h_ - cur_h_) * 0.32f;
        cur_gaze_x_ += (target_gaze_x_ - cur_gaze_x_) * 0.28f;
        cur_gaze_y_ += (target_gaze_y_ - cur_gaze_y_) * 0.28f;
        cur_cheek_ += (target_cheek_ - cur_cheek_) * 0.32f;
        cur_toplid_ += (target_toplid_ - cur_toplid_) * 0.32f;
        cur_tilt_ += (target_tilt_ - cur_tilt_) * 0.25f;
        cur_blush_ += (target_blush_ - cur_blush_) * 0.22f;

        // Hiệu ứng nhún nhảy theo nhịp nói (Speaking pulse) hoặc khi vui vẻ
        float extra_y = 0.0f;
        float extra_x = 0.0f;
        float talk_scale_h = 0.0f;

        if (dev_state == kDeviceStateSpeaking) {
            // Nhịp nhún nhẹ theo giọng nói khi AI đang phát âm thanh
            extra_y = sinf(tick_count_ * 0.55f) * 3.5f;
            talk_scale_h = cosf(tick_count_ * 0.55f) * 2.5f;
        } else if (bounce_anim_) {
            extra_y = sinf(tick_count_ * 0.45f) * 4.5f;
        }

        if (shake_anim_ && (tick_count_ % 4 < 2)) {
            extra_x = (tick_count_ % 2 == 0) ? 2.0f : -2.0f;
        }

        int w = (int)cur_w_;
        int h = (int)(cur_h_ + talk_scale_h);
        int center_x = face_w_ / 2;
        int center_y = face_h_ / 2 + 2;

        // Áp dụng độ nghiêng đầu ảo (cur_tilt_): một mắt cao hơn, một mắt thấp hơn
        int left_x = center_x - (eye_gap_ / 2) - w + (int)(cur_gaze_x_ + extra_x);
        int right_x = center_x + (eye_gap_ / 2) + (int)(cur_gaze_x_ + extra_x);
        int left_y = center_y - (h / 2) + (int)(cur_gaze_y_ + extra_y + cur_tilt_);
        int right_y = center_y - (h / 2) + (int)(cur_gaze_y_ + extra_y - cur_tilt_);

        ApplyEyeGeometry(left_, left_x, left_y, w, h, blink_lid, wink_left_);
        ApplyEyeGeometry(right_, right_x, right_y, w, h, blink_lid, wink_right_);
    }

    void ApplyEyeGeometry(EyePart& eye, int x, int y, int w, int h, float blink_lid, bool force_wink) {
        lv_obj_set_pos(eye.container, x, y);
        lv_obj_set_size(eye.container, w + 4, h + 4);
        lv_obj_set_size(eye.base, w, h);
        lv_obj_center(eye.base);

        // Hiệu ứng đốm sáng trắng lấp lánh (Sparkle / Puppy Eyes)
        int shine_dx = 9;
        int shine_dy = 9;
        if (sparkle_anim_) {
            shine_dx += (int)(sinf(tick_count_ * 0.65f) * 2.0f);
            shine_dy += (int)(cosf(tick_count_ * 0.65f) * 2.0f);
        }
        lv_obj_align(eye.shine, LV_ALIGN_TOP_LEFT, shine_dx, shine_dy);
        lv_obj_align(eye.shine_small, LV_ALIGN_BOTTOM_RIGHT, -10 - (shine_dx - 9), -12 - (shine_dy - 9));

        // Cập nhật vị trí và độ ửng hồng của vệt má hồng (Blush) dưới mỗi mắt
        int blush_w = (w * 48) / 100;
        int blush_h = (h * 16) / 100;
        if (blush_h < 8) blush_h = 8;
        int blush_x = eye.is_left ? (x - 4) : (x + w - blush_w + 4);
        int blush_y = y + h + 5;
        lv_obj_set_pos(eye.blush, blush_x, blush_y);
        lv_obj_set_size(eye.blush, blush_w, blush_h);

        float pulse_blush = cur_blush_;
        if (pulse_blush > 0.3f) {
            pulse_blush += sinf(tick_count_ * 0.25f) * 0.08f;
        }
        if (pulse_blush < 0.0f) pulse_blush = 0.0f;
        if (pulse_blush > 1.0f) pulse_blush = 1.0f;
        lv_opa_t opa = (lv_opa_t)(pulse_blush * 195.0f);
        lv_obj_set_style_bg_opa(eye.blush, opa, 0);

        // Chỉnh độ cao má dưới (mắt cười ^ ^)
        float cheek_ratio = cur_cheek_;
        if (force_wink && cheek_ratio < 0.55f) {
            cheek_ratio = 0.55f; // Khi nháy mắt 1 bên thì má dưới cũng đẩy cong lên
        }
        if (cheek_ratio > 0.02f) {
            int offset_y = (int)(h * (1.0f - cheek_ratio));
            lv_obj_set_size(eye.cheek_mask, (int)(w * 1.35f), h);
            lv_obj_align(eye.cheek_mask, LV_ALIGN_BOTTOM_MID, 0, offset_y);
        } else {
            lv_obj_align(eye.cheek_mask, LV_ALIGN_BOTTOM_MID, 0, h + 10);
        }

        // Chỉnh mí mắt trên (chớp mắt hoặc nháy mắt 1 bên)
        float lid_ratio = (blink_lid > cur_toplid_) ? blink_lid : cur_toplid_;
        if (force_wink && lid_ratio < 0.82f) lid_ratio = 0.82f;
        int lid_h = (int)((h + 4) * lid_ratio);
        lv_obj_set_size(eye.top_lid, w + 6, lid_h);

        // Chỉnh mí mắt cắt chéo (Angry \ /, Sad / \, hoặc Puppy -2)
        int step_w = (w + 6) / SLANT_STEPS;
        for (int i = 0; i < SLANT_STEPS; i++) {
            int bar_h = 0;
            if (target_slant_ == 1) {
                // Giận dỗi (\ /): Mắt xếch vào trong
                int idx = eye.is_left ? i : (SLANT_STEPS - 1 - i);
                bar_h = (idx * h * 42) / (100 * (SLANT_STEPS - 1));
            } else if (target_slant_ == -1) {
                // Buồn bã (/ \): Mắt cụp sâu ra ngoài
                int idx = eye.is_left ? (SLANT_STEPS - 1 - i) : i;
                bar_h = (idx * h * 42) / (100 * (SLANT_STEPS - 1));
            } else if (target_slant_ == -2) {
                // Nũng nịu / Mắt cún con: Chỉ cụp thật nhẹ (18%) ở 2 mép ngoài tạo nét ngây thơ
                int idx = eye.is_left ? (SLANT_STEPS - 1 - i) : i;
                bar_h = (idx * h * 18) / (100 * (SLANT_STEPS - 1));
            }
            lv_obj_set_size(eye.slant_bars[i], step_w + 2, bar_h);
            lv_obj_align(eye.slant_bars[i], LV_ALIGN_TOP_LEFT, i * step_w, 0);
        }
    }
};

#endif // ROBO_EYES_H