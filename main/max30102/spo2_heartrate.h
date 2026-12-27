#ifndef SPO2_HEARTRATE_H_
#define SPO2_HEARTRATE_H_

/*
 * Thuat toan tinh nhip tim/SpO2 - dich nguyen ban tu spo2_algorithm.h/.cpp cua thu vien
 * SparkFun_MAX3010x_Sensor_Library (dua tren MAXREFDES117# cua Maxim Integrated).
 * KHONG thay doi logic tinh toan so voi ban goc - chi doi include <Arduino.h> thanh
 * <cstdint> va thay macro min() cua Arduino bang std::min de bien dich duoc tren ESP-IDF.
 *
 * Giay phep (nguyen van tu ban goc):
 * Copyright (C) 2015 Maxim Integrated Products, Inc., All Rights Reserved.
 * Permission is hereby granted, free of charge, to any person obtaining a
 * copy of this software and associated documentation files (the "Software"),
 * to deal in the Software without restriction, including without limitation
 * the rights to use, copy, modify, merge, publish, distribute, sublicense,
 * and/or sell copies of the Software, and to permit persons to whom the
 * Software is furnished to do so, subject to the following conditions:
 * The above copyright notice and this permission notice shall be included
 * in all copies or substantial portions of the Software.
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS
 * OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.
 * IN NO EVENT SHALL MAXIM INTEGRATED BE LIABLE FOR ANY CLAIM, DAMAGES
 * OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE,
 * ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR
 * OTHER DEALINGS IN THE SOFTWARE.
 */

#include <cstdint>

#define FreqS 25    // sampling frequency (so mau FIFO/giay, SAU khi sampleAverage=4)
#define BUFFER_SIZE (FreqS * 4)  // 100 mau = 4 giay
#define MA4_SIZE 4  // DONOT CHANGE

void maxim_heart_rate_and_oxygen_saturation(uint32_t* pun_ir_buffer, int32_t n_ir_buffer_length,
                                             uint32_t* pun_red_buffer, int32_t* pn_spo2,
                                             int8_t* pch_spo2_valid, int32_t* pn_heart_rate,
                                             int8_t* pch_hr_valid);

void maxim_find_peaks(int32_t* pn_locs, int32_t* n_npks, int32_t* pn_x, int32_t n_size,
                       int32_t n_min_height, int32_t n_min_distance, int32_t n_max_num);
void maxim_peaks_above_min_height(int32_t* pn_locs, int32_t* n_npks, int32_t* pn_x,
                                   int32_t n_size, int32_t n_min_height);
void maxim_remove_close_peaks(int32_t* pn_locs, int32_t* pn_npks, int32_t* pn_x,
                               int32_t n_min_distance);
void maxim_sort_ascend(int32_t* pn_x, int32_t n_size);
void maxim_sort_indices_descend(int32_t* pn_x, int32_t* pn_indx, int32_t n_size);

#endif  // SPO2_HEARTRATE_H_
