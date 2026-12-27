import os
import cv2
import numpy as np
import tensorflow as tf

# 1. Đường dẫn tới model gốc và bộ phát hiện mặt trong repo
model_path = 'trained_models/emotion_models/fer2013_mini_XCEPTION.102-0.66.hdf5'
cascade_path = 'trained_models/detection_models/haarcascade_frontalface_default.xml'
img_dir = 'images'

# 2. Hàm tiền xử lý giống hệt src/utils/preprocessor.py (v2=True)
def preprocess_input(x):
    x = x.astype('float32')
    x = x / 255.0
    x = (x - 0.5) * 2.0
    return x

# 3. Trích xuất các khuôn mặt thật từ thư mục images/ để làm dữ liệu hiệu chuẩn (Calibration)
face_detector = cv2.CascadeClassifier(cascade_path)
real_faces = []

for fname in sorted(os.listdir(img_dir)):
    if fname.endswith(('.jpg', '.png')):
        img = cv2.imread(os.path.join(img_dir, fname))
        if img is None:
            continue
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        faces = face_detector.detectMultiScale(gray, 1.3, 5)
        for (x, y, w, h) in faces:
            x1, x2 = max(0, x - 20), min(gray.shape[1], x + w + 20)
            y1, y2 = max(0, y - 40), min(gray.shape[0], y + h + 40)
            crop = gray[y1:y2, x1:x2]
            if crop.size > 0:
                real_faces.append(cv2.resize(crop, (64, 64)))

print(f"Đã trích xuất {len(real_faces)} khuôn mặt thật từ repo để hiệu chuẩn INT8.")

# 4. Tải model .hdf5 gốc
model = tf.keras.models.load_model(model_path, compile=False)

# 5. Cấu hình bộ chuyển đổi TFLite ফুল INT8
converter = tf.lite.TFLiteConverter.from_keras_model(model)
converter.optimizations = [tf.lite.Optimize.DEFAULT]

def representative_data_gen():
    for f in real_faces:
        f_mod = f.copy()
        f_mod[0, 0] = 0     # Đảm bảo giữ nguyên cực tiểu 0 (-1.0)
        f_mod[0, 1] = 255   # Đảm bảo giữ nguyên cực đại 255 (+1.0)
        yield [preprocess_input(f_mod).reshape(1, 64, 64, 1)]
        yield [preprocess_input(cv2.flip(f_mod, 1)).reshape(1, 64, 64, 1)]

converter.representative_dataset = representative_data_gen
converter.target_spec.supported_ops = [tf.lite.OpsSet.TFLITE_BUILTINS_INT8]
converter.inference_input_type = tf.int8
converter.inference_output_type = tf.int8

tflite_model = converter.convert()

# 6. Kiểm tra độ tương đồng giữa model Float32 gốc và model INT8 vừa tạo
interp = tf.lite.Interpreter(model_content=tflite_model)
interp.allocate_tensors()
in_det = interp.get_input_details()[0]
out_det = interp.get_output_details()[0]

faces_float = np.array([preprocess_input(f) for f in real_faces])[..., np.newaxis]
float_preds = np.argmax(model.predict(faces_float, verbose=0), axis=1)

int8_preds = []
for f in real_faces:
    # Công thức biến đổi trên ESP32: pixel (0..255) - 128 -> int8 (-128..127)
    in_tensor = (f.astype(np.int16) - 128).astype(np.int8).reshape(1, 64, 64, 1)
    interp.set_tensor(in_det['index'], in_tensor)
    interp.invoke()
    out_tensor = interp.get_tensor(out_det['index'])[0]
    int8_preds.append(np.argmax(out_tensor))

match_rate = np.mean(float_preds == np.array(int8_preds)) * 100
print(f"Độ khớp giữa Model INT8 và Model HDF5 gốc: {match_rate:.2f}%")
print(f"Input Scale: {in_det['quantization'][0]}, Zero Point: {in_det['quantization'][1]}")
print(f"Output Scale: {out_det['quantization'][0]}, Zero Point: {out_det['quantization'][1]}")

# 7. Xuất ra file emotion_model.h chuẩn C++ (có căn chỉnh bộ nhớ alignas(16) cho ESP32-S3)
c_file_path = "emotion_model.h"
array_name = "emotion_model_int8_tflite"
with open(c_file_path, 'w') as f:
    f.write(f'#ifndef {array_name.upper()}_H\n')
    f.write(f'#define {array_name.upper()}_H\n\n')
    f.write(f'// Model: fer2013_mini_XCEPTION.102-0.66.hdf5\n')
    f.write(f'// Input: (1, 64, 64, 1) INT8 | scale={in_det["quantization"][0]:.8f}, zp={in_det["quantization"][1]}\n')
    f.write(f'// Output: (1, 7) INT8 | scale={out_det["quantization"][0]:.8f}, zp={out_det["quantization"][1]}\n')
    f.write(f'alignas(16) const unsigned char {array_name}[] = {{\n')
    for i, b in enumerate(tflite_model):
        f.write(f'0x{b:02x}, ')
        if (i + 1) % 12 == 0:
            f.write('\n')
    f.write('\n};\n')
    f.write(f'const unsigned int {array_name}_len = {len(tflite_model)};\n\n')
    f.write(f'#endif\n')

print(f"Đã xuất thành công file {c_file_path} ({len(tflite_model)} bytes)!")