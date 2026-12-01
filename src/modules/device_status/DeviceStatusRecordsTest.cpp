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
 * Byte-layout tests for the 80012 record serializers (02 §2.7/§2.10/§2.14).
 * Every field is asserted at its documented offset instead of round-tripping
 * through a decoder, so a shifted offset cannot cancel itself out.
 */

#include "DeviceStatusRecords.hpp"

#include <math.h>
#include <string.h>

#include <gtest/gtest.h>

namespace
{

uint16_t read_u16(const uint8_t *p)
{
	return static_cast<uint16_t>(p[0]) | static_cast<uint16_t>(static_cast<uint16_t>(p[1]) << 8);
}

uint32_t read_u32(const uint8_t *p)
{
	return static_cast<uint32_t>(p[0])
	       | (static_cast<uint32_t>(p[1]) << 8)
	       | (static_cast<uint32_t>(p[2]) << 16)
	       | (static_cast<uint32_t>(p[3]) << 24);
}

float read_f32(const uint8_t *p)
{
	const uint32_t raw = read_u32(p);
	float value;
	memcpy(&value, &raw, sizeof(value));
	return value;
}

int32_t read_i32(const uint8_t *p)
{
	return static_cast<int32_t>(read_u32(p));
}

/// True when every byte in [from, to) is still the 0xAA fill pattern.
bool untouched(const uint8_t *p, size_t from, size_t to)
{
	for (size_t i = from; i < to; i++) {
		if (p[i] != 0xAA) {
			return false;
		}
	}

	return true;
}

} // namespace

TEST(DeviceStatusRecords, DistanceRecordLayout)
{
	distance_sensor_s d{};
	d.timestamp = 123456789;         // us -> 123456 ms
	d.device_id = 0x11223344;
	d.min_distance = 0.3f;
	d.max_distance = 4.0f;
	d.current_distance = 1.5f;
	d.signal_quality = -1;           // i8, unknown signal quality
	d.type = 0;                      // MAV_DISTANCE_SENSOR_LASER
	d.orientation = 25;              // downward facing
	d.mode = 1;                      // enabled

	uint8_t rec[RECORD_SIZE_DISTANCE] {};
	const uint8_t status = write_distance_record(rec, 2, 123456, d, CODE_OK);

	EXPECT_EQ(status, CODE_OK);

	// A header: instance / status / flags / timestamp_ms / device_id (02 §1.10)
	EXPECT_EQ(rec[0], 2u);
	EXPECT_EQ(rec[1], CODE_OK);
	EXPECT_EQ(rec[2], REC_FLAG_STATUS_CLASS_LEVEL | REC_FLAG_TIMESTAMP_VALID | REC_FLAG_DEVICE_ID_VALID);
	EXPECT_EQ(read_u32(&rec[3]), 123456u);
	EXPECT_EQ(read_u32(&rec[7]), 0x11223344u);

	// Fields in cm, little endian (02 §2.10)
	EXPECT_EQ(read_u16(&rec[11]), 30u);
	EXPECT_EQ(read_u16(&rec[13]), 400u);
	EXPECT_EQ(read_u16(&rec[15]), 150u);
	EXPECT_EQ(rec[17], 0xFFu);       // signal_quality = -1 as i8
	EXPECT_EQ(rec[18], 0u);          // type
	EXPECT_EQ(rec[19], 25u);         // orientation
	EXPECT_EQ(rec[20], 1u);          // mode
}

TEST(DeviceStatusRecords, DistanceInvalidAndClamp)
{
	distance_sensor_s d{};
	d.timestamp = 0;                 // no TIMESTAMP_VALID
	d.device_id = 7;
	d.min_distance = NAN;
	d.max_distance = -1.f;
	d.current_distance = 700.f;      // 700 m > 655.35 m

	uint8_t rec[RECORD_SIZE_DISTANCE] {};
	write_distance_record(rec, 0, 0, d, CODE_WARN);

	EXPECT_EQ(rec[1], CODE_WARN);
	EXPECT_TRUE(rec[2] & REC_FLAG_VALUE_INVALID);
	EXPECT_FALSE(rec[2] & REC_FLAG_TIMESTAMP_VALID);
	EXPECT_EQ(read_u16(&rec[11]), 0u);
	EXPECT_EQ(read_u16(&rec[13]), 0u);
	EXPECT_EQ(read_u16(&rec[15]), 65535u);
}

TEST(DeviceStatusRecords, EscRecordLayout)
{
	esc_report_s esc{};
	esc.actuator_function = 101;     // Motor1
	esc.esc_temperature = 35.f;
	esc.esc_voltage = 16.2f;
	esc.esc_current = 12.5f;
	esc.esc_rpm = -1200;             // reverse rotation
	esc.failures = 0;

	uint8_t rec[RECORD_SIZE_ESC_MOTOR] {};
	const uint8_t status = write_esc_record(rec, 3, 5000, true, esc);

	EXPECT_EQ(status, CODE_OK);

	// B header: no device_id, so DEVICE_ID_VALID stays clear (02 §1.10/§2.7)
	EXPECT_EQ(rec[0], 3u);
	EXPECT_EQ(rec[1], CODE_OK);
	EXPECT_EQ(rec[2], REC_FLAG_TIMESTAMP_VALID);
	EXPECT_EQ(read_u32(&rec[3]), 5000u);
	EXPECT_EQ(rec[7], 101u);
	EXPECT_FLOAT_EQ(read_f32(&rec[8]), 35.f);
	EXPECT_FLOAT_EQ(read_f32(&rec[12]), 16.2f);
	EXPECT_FLOAT_EQ(read_f32(&rec[16]), 12.5f);
	EXPECT_EQ(read_i32(&rec[20]), -1200);
}

TEST(DeviceStatusRecords, EscStatusRules)
{
	esc_report_s esc{};
	esc.esc_rpm = 1000;
	esc.failures = 0;

	uint8_t rec[RECORD_SIZE_ESC_MOTOR] {};

	// Offline -> FAIL, and RPM is reported as "unavailable" (INT32_MIN)
	EXPECT_EQ(write_esc_record(rec, 0, 1000, false, esc), CODE_FAIL);
	EXPECT_EQ(read_i32(&rec[20]), INT32_MIN);

	// Online with reported faults -> WARN, RPM passes through
	esc.failures = 1;
	EXPECT_EQ(write_esc_record(rec, 0, 1000, true, esc), CODE_WARN);
	EXPECT_EQ(read_i32(&rec[20]), 1000);
}

TEST(DeviceStatusRecords, CommLinkRecordLayout)
{
	telemetry_status_s d{};
	d.timestamp = 2000000;
	d.type = 2;                      // LINK_TYPE_WIRE
	d.mode = 3;
	d.flow_control = true;
	d.forwarding = false;
	d.mavlink_v2 = true;
	d.ftp = false;
	d.data_rate = 1000.f;
	d.tx_rate_avg = 100.f;
	d.rx_rate_avg = 50.f;
	d.tx_error_rate_avg = 1.5f;
	d.rx_message_count = 300;
	d.rx_message_lost_count = 100;

	uint8_t rec[RECORD_SIZE_COMM_LINK] {};
	const uint8_t status = write_comm_link_record(rec, 4, 2000, d, CODE_OK);

	EXPECT_EQ(status, CODE_OK);

	EXPECT_EQ(rec[0], 4u);
	EXPECT_EQ(rec[1], CODE_OK);
	EXPECT_EQ(rec[2], REC_FLAG_STATUS_CLASS_LEVEL | REC_FLAG_TIMESTAMP_VALID);
	EXPECT_EQ(read_u32(&rec[3]), 2000u);
	EXPECT_EQ(rec[7], 2u);           // link_type
	EXPECT_EQ(rec[8], 3u);           // mode
	EXPECT_EQ(rec[9], 0x05u);        // flow_control | mavlink_v2
	EXPECT_FLOAT_EQ(read_f32(&rec[10]), 1000.f);
	EXPECT_FLOAT_EQ(read_f32(&rec[14]), 100.f);
	EXPECT_FLOAT_EQ(read_f32(&rec[18]), 50.f);
	EXPECT_FLOAT_EQ(read_f32(&rec[22]), 1.5f);
	EXPECT_FLOAT_EQ(read_f32(&rec[26]), 0.25f);
}

TEST(DeviceStatusRecords, CommLinkLossRateIsBounded)
{
	telemetry_status_s d{};
	// The raw uORB field is lost/received (4.0 here, i.e. >1); the record must
	// carry lost/(lost+received) instead, so 40 lost of 50 expected -> 0.8.
	d.rx_message_lost_rate = 4.0f;
	d.rx_message_count = 10;
	d.rx_message_lost_count = 40;

	uint8_t rec[RECORD_SIZE_COMM_LINK] {};
	write_comm_link_record(rec, 0, 1000, d, CODE_OK);
	EXPECT_FLOAT_EQ(read_f32(&rec[26]), 0.8f);

	// No messages at all: 0, not NaN/division by zero.
	telemetry_status_s empty{};
	write_comm_link_record(rec, 0, 1000, empty, CODE_OK);
	EXPECT_FLOAT_EQ(read_f32(&rec[26]), 0.f);
}

TEST(DeviceStatusRecords, WritersTouchExactlyRecordSize)
{
	// Guard bytes: a writer that runs past its record_size would overwrite the
	// next record in device_status.cpp's shared buffer.
	uint8_t buffer[40];

	memset(buffer, 0xAA, sizeof(buffer));
	distance_sensor_s dist{};
	dist.device_id = 1;
	write_distance_record(buffer, 0, 1, dist, CODE_OK);
	EXPECT_TRUE(untouched(buffer, RECORD_SIZE_DISTANCE, sizeof(buffer)));

	memset(buffer, 0xAA, sizeof(buffer));
	esc_report_s esc{};
	write_esc_record(buffer, 0, 1, true, esc);
	EXPECT_TRUE(untouched(buffer, RECORD_SIZE_ESC_MOTOR, sizeof(buffer)));

	memset(buffer, 0xAA, sizeof(buffer));
	telemetry_status_s link{};
	write_comm_link_record(buffer, 0, 1, link, CODE_OK);
	EXPECT_TRUE(untouched(buffer, RECORD_SIZE_COMM_LINK, sizeof(buffer)));
}
