/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * mavlink_devices v1 record serializers (02 §1.10/§2.x).
 *
 * Kept out of device_status.cpp so the byte layout can be unit-tested without
 * a running module or uORB subscriptions. Each write_* function fills exactly
 * one record (record_size bytes, common header included) and returns the
 * record status byte. Callers own filtering, instance numbering and paging.
 */
#pragma once

#include <stdint.h>

#include <uORB/topics/distance_sensor.h>
#include <uORB/topics/esc_report.h>
#include <uORB/topics/telemetry_status.h>

// 3-bit status codes (01 §2.1): b0 = installed, b1/b2 = grade.
constexpr uint8_t CODE_ABSENT   = 0; // 000
constexpr uint8_t CODE_FAIL     = 1; // 100
constexpr uint8_t CODE_CRITICAL = 5; // 101
constexpr uint8_t CODE_WARN     = 3; // 110
constexpr uint8_t CODE_OK       = 7; // 111

// Record flags (02 §1.11).
constexpr uint8_t REC_FLAG_STATUS_CLASS_LEVEL = 1u << 0;
constexpr uint8_t REC_FLAG_TIMESTAMP_VALID    = 1u << 1;
constexpr uint8_t REC_FLAG_VALUE_INVALID      = 1u << 2;
constexpr uint8_t REC_FLAG_DEVICE_ID_VALID    = 1u << 3;

// record_size of the classes serialized here (02 §2.7/§2.10/§2.14); also used
// by the class table in device_status.cpp so the two cannot drift apart.
constexpr uint8_t RECORD_SIZE_ESC_MOTOR = 24;
constexpr uint8_t RECORD_SIZE_DISTANCE  = 21;
constexpr uint8_t RECORD_SIZE_COMM_LINK = 30;

uint8_t record_flags(bool status_is_class_level, bool timestamp_valid, bool value_invalid, bool device_id_valid);

void write_header_a(uint8_t *&p, uint8_t instance, uint8_t status, uint8_t flags, uint32_t ts_ms, uint32_t device_id);
void write_header_b(uint8_t *&p, uint8_t instance, uint8_t status, uint8_t flags, uint32_t ts_ms);

void put_u8(uint8_t *&p, uint8_t v);
void put_u16(uint8_t *&p, uint16_t v);
void put_u32(uint8_t *&p, uint32_t v);
void put_u64(uint8_t *&p, uint64_t v);
void put_f32(uint8_t *&p, float v);
void put_f64(uint8_t *&p, double v);

/// 02 §2.10: f32 m -> u16 cm. NaN/negative -> 0 and `invalid` set; clamp 655.35 m.
uint16_t distance_cm(float meters, bool &invalid);

/// 02 §2.7: 24 B ESC record (B header + actuator_function + temp/voltage/current + rpm).
uint8_t write_esc_record(uint8_t *out, uint8_t instance, uint32_t ts_ms, bool online, const esc_report_s &esc);

/// 02 §2.10: 21 B distance record (A header + min/max/current in cm + quality/type/orientation/mode).
uint8_t write_distance_record(uint8_t *out, uint8_t instance, uint32_t ts_ms, const distance_sensor_s &d,
			      uint8_t class_code);

/// 02 §2.14: 30 B comm_link record (B header + link_type/mode/link_flags + five rates).
uint8_t write_comm_link_record(uint8_t *out, uint8_t instance, uint32_t ts_ms, const telemetry_status_s &d,
			       uint8_t class_code);
