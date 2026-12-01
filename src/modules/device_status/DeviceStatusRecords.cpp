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

#include "DeviceStatusRecords.hpp"

#include <math.h>
#include <string.h>

#include <px4_platform_common/defines.h>

void put_u8(uint8_t *&p, uint8_t v) { *p++ = v; }

void put_u16(uint8_t *&p, uint16_t v)
{
	p[0] = static_cast<uint8_t>(v);
	p[1] = static_cast<uint8_t>(v >> 8);
	p += 2;
}

void put_u32(uint8_t *&p, uint32_t v)
{
	p[0] = static_cast<uint8_t>(v);
	p[1] = static_cast<uint8_t>(v >> 8);
	p[2] = static_cast<uint8_t>(v >> 16);
	p[3] = static_cast<uint8_t>(v >> 24);
	p += 4;
}

void put_u64(uint8_t *&p, uint64_t v)
{
	put_u32(p, static_cast<uint32_t>(v));
	put_u32(p, static_cast<uint32_t>(v >> 32));
}

void put_f32(uint8_t *&p, float v)
{
	uint32_t u;
	memcpy(&u, &v, sizeof(u));
	put_u32(p, u);
}

void put_f64(uint8_t *&p, double v)
{
	uint64_t u;
	memcpy(&u, &v, sizeof(u));
	put_u64(p, u);
}

uint8_t record_flags(bool status_is_class_level, bool timestamp_valid, bool value_invalid, bool device_id_valid)
{
	return (status_is_class_level ? REC_FLAG_STATUS_CLASS_LEVEL : 0)
	       | (timestamp_valid ? REC_FLAG_TIMESTAMP_VALID : 0)
	       | (value_invalid ? REC_FLAG_VALUE_INVALID : 0)
	       | (device_id_valid ? REC_FLAG_DEVICE_ID_VALID : 0);
}

void write_header_a(uint8_t *&p, uint8_t instance, uint8_t status, uint8_t flags, uint32_t ts_ms, uint32_t device_id)
{
	put_u8(p, instance);
	put_u8(p, status);
	put_u8(p, flags);
	put_u32(p, ts_ms);
	put_u32(p, device_id);
}

void write_header_b(uint8_t *&p, uint8_t instance, uint8_t status, uint8_t flags, uint32_t ts_ms)
{
	put_u8(p, instance);
	put_u8(p, status);
	put_u8(p, flags);
	put_u32(p, ts_ms);
}

uint16_t distance_cm(float meters, bool &invalid)
{
	if (!PX4_ISFINITE(meters) || meters < 0.f) {
		invalid = true;
		return 0;
	}

	const float cm = meters * 100.f;

	return (cm >= 65535.f) ? 65535u : static_cast<uint16_t>(lroundf(cm));
}

uint8_t write_esc_record(uint8_t *out, uint8_t instance, uint32_t ts_ms, bool online, const esc_report_s &esc)
{
	// 02 §2.7: offline => FAIL; online with reported faults => WARN; else OK.
	const uint8_t code = !online ? CODE_FAIL : ((esc.failures != 0) ? CODE_WARN : CODE_OK);

	uint8_t *p = out;

	write_header_b(p, instance, code, record_flags(false, ts_ms != 0, false, false), ts_ms);
	put_u8(p, esc.actuator_function);
	put_f32(p, esc.esc_temperature);
	put_f32(p, esc.esc_voltage);
	put_f32(p, esc.esc_current);
	// 02 §2.7: INT32_MIN means "unavailable". Offline ESCs have no trustworthy
	// RPM; for online ones PX4 does not distinguish "stopped (0)" from "RPM
	// telemetry unsupported (also 0)".
	put_u32(p, static_cast<uint32_t>(online ? esc.esc_rpm : INT32_MIN));

	return code;
}

uint8_t write_distance_record(uint8_t *out, uint8_t instance, uint32_t ts_ms, const distance_sensor_s &d,
			      uint8_t class_code)
{
	uint8_t *p = out;
	bool invalid = false;
	const uint16_t min_cm = distance_cm(d.min_distance, invalid);
	const uint16_t max_cm = distance_cm(d.max_distance, invalid);
	const uint16_t current_cm = distance_cm(d.current_distance, invalid);

	write_header_a(p, instance, class_code,
		       record_flags(true, ts_ms != 0, invalid, true), ts_ms, d.device_id);
	put_u16(p, min_cm);
	put_u16(p, max_cm);
	put_u16(p, current_cm);
	put_u8(p, static_cast<uint8_t>(d.signal_quality));
	put_u8(p, d.type);
	put_u8(p, d.orientation);
	put_u8(p, d.mode);

	return class_code;
}

uint8_t write_comm_link_record(uint8_t *out, uint8_t instance, uint32_t ts_ms, const telemetry_status_s &d,
			       uint8_t class_code)
{
	uint8_t *p = out;
	// 02 §2.14: the four bools are packed into link_flags; the name avoids
	// colliding with the common-header `flags` byte.
	const uint8_t link_flags = (d.flow_control ? 1u : 0u)
				   | (d.forwarding ? 2u : 0u)
				   | (d.mavlink_v2 ? 4u : 0u)
				   | (d.ftp ? 8u : 0u);

	// telemetry_status has no per-link health, so the record carries the
	// class-level code and marks STATUS_IS_CLASS_LEVEL (02 §1.11).
	write_header_b(p, instance, class_code, record_flags(true, ts_ms != 0, false, false), ts_ms);
	put_u8(p, d.type);         // link_type
	put_u8(p, d.mode);
	put_u8(p, link_flags);
	put_f32(p, d.data_rate);
	put_f32(p, d.tx_rate_avg);
	put_f32(p, d.rx_rate_avg);
	put_f32(p, d.tx_error_rate_avg);
	// 02 §2.14: a bounded ratio, NOT the raw uORB field (lost/received, which is
	// unbounded — measured up to 23). The numerator itself is only an upper
	// bound: decrypt_message() rewrites every uplink frame's sysid/compid to the
	// deviceID bytes, so all senders share one sequence track, and mavp2p drops
	// GCS encrypted heartbeats by design (their seq gaps still count as lost).
	const uint64_t lost = d.rx_message_lost_count;
	const uint64_t received = d.rx_message_count;
	put_f32(p, (lost + received > 0) ? static_cast<float>(lost) / static_cast<float>(lost + received) : 0.f);

	return class_code;
}
