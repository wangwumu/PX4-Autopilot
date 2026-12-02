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
 * @file device_status.cpp
 *
 * Device inventory and status reporter for the mavlink_devices v1 protocol.
 *
 * The static device catalog (29 classes, 3-bit codes, record layouts) is
 * defined by docs/docs/61129.0/mavlink_devices/01_设备编码与参数配置规范.md
 * and 02_设备查询响应格式.md. This module owns the status computation and
 * record serialization; the mavlink module only transports 80010/80011/80012.
 */

#include <px4_platform_common/px4_config.h>
#include <px4_platform_common/getopt.h>
#include <px4_platform_common/log.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>

#include <drivers/drv_hrt.h>
#include <parameters/param.h>

#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionMultiArray.hpp>
#include <uORB/Publication.hpp>
#include <uORB/topics/device_status.h>
#include <uORB/topics/device_query_request.h>
#include <uORB/topics/device_query_response.h>
#include <uORB/topics/health_report.h>
#include <uORB/topics/battery_status.h>
#include <uORB/topics/sensor_gyro.h>
#include <uORB/topics/sensor_accel.h>
#include <uORB/topics/sensor_mag.h>
#include <uORB/topics/sensor_baro.h>
#include <uORB/topics/sensor_gps.h>
#include <uORB/topics/distance_sensor.h>
#include <uORB/topics/esc_status.h>
#include <uORB/topics/telemetry_status.h>
#include <uORB/topics/failsafe_flags.h>
#include <uORB/topics/failure_detector_status.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_angular_velocity.h>
#include <uORB/topics/vehicle_rates_setpoint.h>
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/vtol_vehicle_status.h>

#include "DeviceIntegrity.hpp"
#include "DeviceStatusRecords.hpp"

#include <math.h>
#include <string.h>

using namespace time_literals;

namespace
{

// health_component_t bits (src/lib/events/enums.json).
constexpr uint64_t HC_ABSOLUTE_PRESSURE    = 1ull << 1;
constexpr uint64_t HC_DIFFERENTIAL_PRESSURE = 1ull << 2;
constexpr uint64_t HC_GPS                  = 1ull << 3;
constexpr uint64_t HC_OPTICAL_FLOW         = 1ull << 4;
constexpr uint64_t HC_DISTANCE_SENSOR      = 1ull << 6;
constexpr uint64_t HC_REMOTE_CONTROL       = 1ull << 7;
constexpr uint64_t HC_MOTORS_ESCS          = 1ull << 8;
constexpr uint64_t HC_BATTERY              = 1ull << 11;
constexpr uint64_t HC_COMMUNICATION_LINKS  = 1ull << 12;
constexpr uint64_t HC_PARACHUTE            = 1ull << 26;
constexpr uint64_t HC_MAGNETOMETER         = 1ull << 27;
constexpr uint64_t HC_ACCEL                = 1ull << 28;
constexpr uint64_t HC_GYRO                 = 1ull << 29;
constexpr uint64_t HC_OPEN_DRONE_ID        = 1ull << 30;

struct DeviceClassInfo {
	uint8_t  code;               // 001..202
	uint8_t  bit;                // DEV_INST_MASK bit index, 0..29
	bool     capacity;           // C class
	uint64_t health_bit;         // health_report bit; 0 = presence_only
	uint8_t  max_instances;      // query upper bound (PX4 capability)
	uint8_t  record_format_ver;  // 1, or 2 for ESC/comm_link
	uint8_t  record_size;        // bytes, including the common header
};

// Ordered by bit (01 §1.3). "presence_only" classes have health_bit == 0
// and report CODE_WARN while installed (01 §6.4).
constexpr DeviceClassInfo kClasses[] = {
	{  1,  0, false, HC_GYRO,                   4, 1, 35 },
	{  2,  1, false, HC_ACCEL,                  4, 1, 35 },
	{  3,  2, false, HC_MAGNETOMETER,           4, 1, 31 },
	{  4,  3, false, HC_ABSOLUTE_PRESSURE,      4, 1, 23 },
	{  5,  4, false, HC_GPS,                    2, 1, 85 },
	{  6,  5, true,  HC_BATTERY,                3, 1, 39 },
	{  7,  6, false, HC_REMOTE_CONTROL,         1, 1, 61 },
	{  8,  7, false, HC_MOTORS_ESCS,            8, 2, RECORD_SIZE_ESC_MOTOR },
	{  9,  8, false, 0,                         8, 1, 11 },
	{ 10,  9, false, HC_DIFFERENTIAL_PRESSURE,  3, 1, 35 },
	{ 11, 10, false, HC_DISTANCE_SENSOR,       10, 1, RECORD_SIZE_DISTANCE },
	{ 12, 11, false, HC_OPTICAL_FLOW,           3, 1, 45 },
	{ 13, 12, false, 0,                         1, 1, 99 },
	{ 14, 13, false, HC_PARACHUTE,              1, 1, 11 },
	{100, 14, false, HC_COMMUNICATION_LINKS,   10, 2, RECORD_SIZE_COMM_LINK },
	{101, 15, false, 0,                         1, 1, 51 },
	{102, 16, false, 0,                         1, 1, 11 },
	{103, 17, false, 0,                         1, 1, 60 },
	{104, 18, true,  0,                         1, 1, 21 },
	{105, 19, false, 0,                         1, 1, 10 },
	{106, 20, false, 0,                         1, 1, 31 },
	{107, 21, false, HC_OPEN_DRONE_ID,          1, 1, 55 },
	{108, 22, false, 0,                         1, 1, 16 },
	{109, 23, true,  0,                         4, 1, 29 },
	{110, 24, false, 0,                         4, 1, 35 },
	{111, 25, false, 0,                        10, 1, 19 },
	{200, 26, false, 0,                         1, 1, 10 },
	{201, 27, false, 0,                         1, 1, 17 },
	{202, 28, false, 0,                         1, 1, 10 },
	// Virtual class: no instances and no query records (01 §1.3, 02 §2).
	{ 15, 29, false, 0,                         0, 0,  0 },
};

const DeviceClassInfo *find_class(uint8_t code)
{
	for (const auto &c : kClasses) {
		if (c.code == code) {
			return &c;
		}
	}

	return nullptr;
}

// A-type common header carries device_id: 001-005, 010-012 and 111 (02 §1.10).
bool is_header_a(uint8_t code)
{
	return code <= 5 || (code >= 10 && code <= 12) || code == 111;
}

// 3-bit packing: class k occupies bits 3k, 3k+1, 3k+2 of the little-endian
// bit stream; value bit0 is b0 (01 §2.6).
void set_3bit(uint8_t *buf, unsigned bit_index, uint8_t value)
{
	const unsigned start = bit_index * 3;

	for (unsigned i = 0; i < 3; i++) {
		if (value & (1u << i)) {
			const unsigned pos = start + i;
			buf[pos / 8] |= (1u << (pos % 8));
		}
	}
}

uint8_t capacity_code(float remaining_0_1)
{
	if (remaining_0_1 > 0.75f) { return CODE_OK; }

	if (remaining_0_1 > 0.50f) { return CODE_WARN; }

	if (remaining_0_1 > 0.25f) { return CODE_CRITICAL; }

	return CODE_FAIL;
}

} // namespace

class DeviceStatus : public ModuleBase<DeviceStatus>, public px4::ScheduledWorkItem
{
public:
	DeviceStatus();
	~DeviceStatus() override;

	static int task_spawn(int argc, char *argv[]);
	static int custom_command(int argc, char *argv[]);
	static int print_usage(const char *reason = nullptr);

	bool init();

private:
	void Run() override;
	void publish_summary();
	void process_query(const device_query_request_s &req);
	void send_response(const device_query_request_s &req, uint8_t result, uint8_t class_status,
			   uint8_t record_format_ver, uint8_t record_size, uint8_t count,
			   const uint8_t *records);
	uint8_t compute_class_code(const DeviceClassInfo &info, bool installed);
	uint8_t compute_integrity_code();
	uint8_t build_records(const DeviceClassInfo &info, uint8_t instance_filter,
			      uint8_t *out, uint8_t &count);

	static constexpr hrt_abstime SUMMARY_HEARTBEAT{1_s};

	param_t _param_manifest_ver{PARAM_INVALID};
	param_t _param_installed_mask{PARAM_INVALID};

	uORB::Subscription _health_report_sub{ORB_ID(health_report)};
	uORB::Subscription _query_sub{ORB_ID(device_query_request)};
	uORB::Publication<device_status_s> _status_pub{ORB_ID(device_status)};
	uORB::Publication<device_query_response_s> _response_pub{ORB_ID(device_query_response)};

	uORB::SubscriptionMultiArray<sensor_gyro_s, 4>  _gyro_subs{ORB_ID::sensor_gyro};
	uORB::SubscriptionMultiArray<sensor_accel_s, 4> _accel_subs{ORB_ID::sensor_accel};
	uORB::SubscriptionMultiArray<sensor_mag_s, 4>   _mag_subs{ORB_ID::sensor_mag};
	uORB::SubscriptionMultiArray<sensor_baro_s, 4>  _baro_subs{ORB_ID::sensor_baro};
	uORB::SubscriptionMultiArray<sensor_gps_s, 2>   _gps_subs{ORB_ID::sensor_gps};
	uORB::SubscriptionMultiArray<battery_status_s, battery_status_s::MAX_INSTANCES> _battery_subs{ORB_ID::battery_status};
	uORB::SubscriptionMultiArray<distance_sensor_s> _distance_subs{ORB_ID::distance_sensor};
	uORB::Subscription _esc_status_sub{ORB_ID(esc_status)};
	uORB::SubscriptionMultiArray<telemetry_status_s> _telemetry_subs{ORB_ID::telemetry_status};

	uORB::Subscription _failsafe_flags_sub{ORB_ID(failsafe_flags)};
	uORB::Subscription _failure_detector_sub{ORB_ID(failure_detector_status)};
	uORB::Subscription _vehicle_local_position_sub{ORB_ID(vehicle_local_position)};
	uORB::Subscription _vehicle_angular_velocity_sub{ORB_ID(vehicle_angular_velocity)};
	uORB::Subscription _vehicle_rates_setpoint_sub{ORB_ID(vehicle_rates_setpoint)};
	uORB::Subscription _vehicle_status_sub{ORB_ID(vehicle_status)};
	uORB::Subscription _vehicle_land_detected_sub{ORB_ID(vehicle_land_detected)};
	uORB::Subscription _vtol_vehicle_status_sub{ORB_ID(vtol_vehicle_status)};
	DeviceIntegrityState _integrity_state{};

	uint8_t _last_packed[12] {};
	int32_t _last_manifest_version{-1};
	hrt_abstime _last_summary_log{0};   // verification log throttle (60 s heartbeat sample)
	bool _have_published{false};
	hrt_abstime _last_publish{0};
	uint16_t _notify_seq{0};

	// 10 instances * 99 bytes is the largest class payload; keep headroom.
	uint8_t _records[2048] {};
};

DeviceStatus::DeviceStatus() :
	ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::nav_and_controllers)
{
}

DeviceStatus::~DeviceStatus()
{
	ScheduleClear();
}

bool DeviceStatus::init()
{
	_param_manifest_ver = param_find("DEV_MANIFEST_VER");
	_param_installed_mask = param_find("DEV_INST_MASK");

	if (_param_manifest_ver == PARAM_INVALID || _param_installed_mask == PARAM_INVALID) {
		PX4_ERR("DEV_MANIFEST_VER / DEV_INST_MASK parameters not found");
		return false;
	}

	_status_pub.advertise();
	_response_pub.advertise();
	return true;
}

uint8_t DeviceStatus::compute_integrity_code()
{
	DeviceIntegrityInputs in{};

	failsafe_flags_s failsafe{};

	if (_failsafe_flags_sub.copy(&failsafe)) {
		in.angular_velocity_invalid = failsafe.angular_velocity_invalid;
		in.attitude_invalid = failsafe.attitude_invalid;
	}

	failure_detector_status_s fd{};

	if (_failure_detector_sub.copy(&fd)) {
		in.fd_motor = fd.fd_motor;
		in.motor_failure_mask = fd.motor_failure_mask;
	}

	vehicle_status_s status{};
	const bool have_status = _vehicle_status_sub.copy(&status);

	if (have_status) {
		in.terminated = (status.nav_state == vehicle_status_s::NAVIGATION_STATE_TERMINATION);
		in.in_land_mode = (status.nav_state == vehicle_status_s::NAVIGATION_STATE_AUTO_LAND)
				  || (status.nav_state == vehicle_status_s::NAVIGATION_STATE_AUTO_PRECLAND)
				  || (status.nav_state == vehicle_status_s::NAVIGATION_STATE_DESCEND);
		in.mc_mode = (status.vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING)
			     && !status.in_transition_mode;
	}

	vehicle_angular_velocity_s angular_velocity{};

	if (_vehicle_angular_velocity_sub.copy(&angular_velocity)
	    && (hrt_elapsed_time(&angular_velocity.timestamp) < 1_s)
	    && PX4_ISFINITE(angular_velocity.xyz[0])
	    && PX4_ISFINITE(angular_velocity.xyz[1])
	    && PX4_ISFINITE(angular_velocity.xyz[2])) {
		in.angular_velocity_available = true;
		in.roll_rate = angular_velocity.xyz[0];
		in.pitch_rate = angular_velocity.xyz[1];
	}

	vehicle_local_position_s local_position{};

	if (_vehicle_local_position_sub.copy(&local_position)
	    && (hrt_elapsed_time(&local_position.timestamp) < 1_s)) {
		in.vz_valid = local_position.v_z_valid && PX4_ISFINITE(local_position.vz);
		in.vz = local_position.vz;
	}

	vehicle_land_detected_s land_detected{};

	if (_vehicle_land_detected_sub.copy(&land_detected)) {
		in.landed = land_detected.landed;
	}

	vtol_vehicle_status_s vtol_status{};

	if (_vtol_vehicle_status_sub.copy(&vtol_status)) {
		in.fixed_wing_system_failure = vtol_status.fixed_wing_system_failure;
	}

	vehicle_rates_setpoint_s rates_setpoint{};

	if (_vehicle_rates_setpoint_sub.copy(&rates_setpoint)
	    && (hrt_elapsed_time(&rates_setpoint.timestamp) < 1_s)
	    && PX4_ISFINITE(rates_setpoint.roll)
	    && PX4_ISFINITE(rates_setpoint.pitch)) {
		in.rates_setpoint_valid = true;
		in.roll_rate_sp = rates_setpoint.roll;
		in.pitch_rate_sp = rates_setpoint.pitch;
	}

	return device_integrity_crisis(in, _integrity_state, hrt_absolute_time()) ? CODE_FAIL : CODE_OK;
}

uint8_t DeviceStatus::compute_class_code(const DeviceClassInfo &info, bool installed)
{
	// The virtual class is always present and is not gated by DEV_INST_MASK
	// (01 §4.4/§6.3).
	if (info.code == 15) {
		return compute_integrity_code();
	}

	if (!installed) {
		return CODE_ABSENT;
	}

	health_report_s health{};
	const bool have_health = _health_report_sub.copy(&health);

	if (info.capacity) {
		if (info.code == 6) {
			float sum = 0.f;
			unsigned n = 0;

			for (auto &sub : _battery_subs) {
				battery_status_s b{};

				if (sub.copy(&b) && b.connected && b.remaining >= 0.f && PX4_ISFINITE(b.remaining)) {
					sum += b.remaining;
					n++;
				}
			}

			return (n > 0) ? capacity_code(sum / n) : CODE_FAIL;
		}

		// storage / fuel_tank have no capacity source yet (01 §6.4-3).
		return CODE_FAIL;
	}

	if (info.health_bit == 0) {
		// presence_only: installed but not monitored => WARN, never OK.
		return CODE_WARN;
	}

	if (!have_health) {
		return CODE_FAIL;
	}

	const uint64_t bit = info.health_bit;

	if (!(health.health_is_present_flags & bit) || (health.health_error_flags & bit)) {
		return CODE_FAIL;
	}

	if (health.arming_check_error_flags & bit) {
		return CODE_CRITICAL;
	}

	if ((health.health_warning_flags & bit) || (health.arming_check_warning_flags & bit)) {
		return CODE_WARN;
	}

	return CODE_OK;
}

void DeviceStatus::publish_summary()
{
	int32_t manifest_version = 0;
	int32_t installed_mask = 0;
	param_get(_param_manifest_ver, &manifest_version);
	param_get(_param_installed_mask, &installed_mask);

	uint8_t packed[12] {};

	for (const auto &info : kClasses) {
		const bool installed = (installed_mask & (1 << info.bit)) != 0;
		set_3bit(packed, info.bit, compute_class_code(info, installed));
	}

	const hrt_abstime now = hrt_absolute_time();
	const bool manifest_changed = (_last_manifest_version >= 0) && (manifest_version != _last_manifest_version);
	bool bitmap_changed = false;

	for (unsigned i = 0; i < sizeof(packed); i++) {
		if (packed[i] != _last_packed[i]) {
			bitmap_changed = true;
			break;
		}
	}

	uint8_t flags = 0;

	if (!_have_published) {
		flags = 1; // FULL_SNAPSHOT

	} else if (manifest_changed) {
		flags = 1 | 4; // FULL_SNAPSHOT | MANIFEST_CHANGED

	} else if (bitmap_changed) {
		flags = 2; // CHANGE_EVENT

	} else if (now - _last_publish < SUMMARY_HEARTBEAT) {
		return; // nothing to send yet
	}

	_notify_seq = (_notify_seq == 0) ? 1 : static_cast<uint16_t>(_notify_seq + 1);

	device_status_s msg{};
	msg.timestamp = now;
	msg.timestamp_ms = static_cast<uint32_t>(now / 1000);
	memcpy(msg.dev_status, packed, sizeof(msg.dev_status));
	msg.manifest_version = static_cast<uint32_t>(manifest_version > 0 ? manifest_version : 0);
	msg.notify_seq = _notify_seq;
	msg.flags = flags;
	_status_pub.publish(msg);

	// Verification aid (03 §12): log every non-heartbeat SUMMARY and a 60 s
	// heartbeat sample so the uORB fields can be compared with the QGC/backend
	// decode. The 1 Hz heartbeat itself stays quiet.
	if ((flags != 0) || (now - _last_summary_log > 60_s)) {
		PX4_INFO("SUMMARY manifest=%d seq=%u flags=%u ts_ms=%u "
			 "bitmap=%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x",
			 static_cast<int>(manifest_version), static_cast<unsigned>(msg.notify_seq),
			 static_cast<unsigned>(flags), static_cast<unsigned>(msg.timestamp_ms),
			 packed[0], packed[1], packed[2], packed[3], packed[4], packed[5],
			 packed[6], packed[7], packed[8], packed[9], packed[10], packed[11]);
		_last_summary_log = now;
	}

	memcpy(_last_packed, packed, sizeof(_last_packed));
	_last_manifest_version = manifest_version;
	_last_publish = now;
	_have_published = true;
}

uint8_t DeviceStatus::build_records(const DeviceClassInfo &info, uint8_t instance_filter,
				    uint8_t *out, uint8_t &count)
{
	count = 0;
	uint8_t class_code = compute_class_code(info, true);

	auto header_flags = [](bool class_level, uint32_t ts, bool invalid, bool devid_valid) {
		return record_flags(class_level, ts != 0, invalid, devid_valid);
	};

	if (info.code == 1) {
		uint8_t index = 0;

		for (auto &sub : _gyro_subs) {
			if (instance_filter == 0xFF || index == instance_filter) {
				sensor_gyro_s d{};

				if (sub.copy(&d) && d.device_id != 0) {
					uint8_t *p = out + count * info.record_size;
					const uint32_t ts_ms = static_cast<uint32_t>(d.timestamp / 1000);
					write_header_a(p, index, class_code,
						       header_flags(true, ts_ms, false, true), ts_ms, d.device_id);
					put_f32(p, d.x);
					put_f32(p, d.y);
					put_f32(p, d.z);
					put_f32(p, d.temperature);
					put_u32(p, d.error_count);
					put_u8(p, d.clip_counter[0]);
					put_u8(p, d.clip_counter[1]);
					put_u8(p, d.clip_counter[2]);
					put_u8(p, d.samples);
					count++;
				}
			}

			index++;
		}

		return class_code;
	}

	if (info.code == 2) {
		uint8_t index = 0;

		for (auto &sub : _accel_subs) {
			if (instance_filter == 0xFF || index == instance_filter) {
				sensor_accel_s d{};

				if (sub.copy(&d) && d.device_id != 0) {
					uint8_t *p = out + count * info.record_size;
					const uint32_t ts_ms = static_cast<uint32_t>(d.timestamp / 1000);
					write_header_a(p, index, class_code,
						       header_flags(true, ts_ms, false, true), ts_ms, d.device_id);
					put_f32(p, d.x);
					put_f32(p, d.y);
					put_f32(p, d.z);
					put_f32(p, d.temperature);
					put_u32(p, d.error_count);
					put_u8(p, d.clip_counter[0]);
					put_u8(p, d.clip_counter[1]);
					put_u8(p, d.clip_counter[2]);
					put_u8(p, d.samples);
					count++;
				}
			}

			index++;
		}

		return class_code;
	}

	if (info.code == 3) {
		uint8_t index = 0;

		for (auto &sub : _mag_subs) {
			if (instance_filter == 0xFF || index == instance_filter) {
				sensor_mag_s d{};

				if (sub.copy(&d) && d.device_id != 0) {
					uint8_t *p = out + count * info.record_size;
					const uint32_t ts_ms = static_cast<uint32_t>(d.timestamp / 1000);
					write_header_a(p, index, class_code,
						       header_flags(true, ts_ms, false, true), ts_ms, d.device_id);
					put_f32(p, d.x);
					put_f32(p, d.y);
					put_f32(p, d.z);
					put_f32(p, d.temperature);
					put_u32(p, d.error_count);
					count++;
				}
			}

			index++;
		}

		return class_code;
	}

	if (info.code == 4) {
		uint8_t index = 0;

		for (auto &sub : _baro_subs) {
			if (instance_filter == 0xFF || index == instance_filter) {
				sensor_baro_s d{};

				if (sub.copy(&d) && d.device_id != 0) {
					uint8_t *p = out + count * info.record_size;
					const uint32_t ts_ms = static_cast<uint32_t>(d.timestamp / 1000);
					write_header_a(p, index, class_code,
						       header_flags(true, ts_ms, false, true), ts_ms, d.device_id);
					put_f32(p, d.pressure);
					put_f32(p, d.temperature);
					put_u32(p, d.error_count);
					count++;
				}
			}

			index++;
		}

		return class_code;
	}

	if (info.code == 5) {
		uint8_t index = 0;

		for (auto &sub : _gps_subs) {
			if (instance_filter != 0xFF && index != instance_filter) {
				index++;
				continue;
			}

			sensor_gps_s d{};

			if (sub.copy(&d) && d.device_id != 0) {
				uint8_t *p = out + count * info.record_size;
				const uint32_t ts_ms = static_cast<uint32_t>(d.timestamp / 1000);
				write_header_a(p, index, class_code,
					       header_flags(true, ts_ms, false, true), ts_ms, d.device_id);
				put_f64(p, d.latitude_deg);
				put_f64(p, d.longitude_deg);
				put_f32(p, d.altitude_msl_m);
				put_u8(p, d.fix_type);
				put_u8(p, d.satellites_used);
				put_f32(p, d.eph);
				put_f32(p, d.epv);
				put_f32(p, d.vel_n_m_s);
				put_f32(p, d.vel_e_m_s);
				put_f32(p, d.vel_d_m_s);
				put_f32(p, d.heading);
				put_f32(p, d.heading_accuracy);
				put_f32(p, d.s_variance_m_s);
				put_f32(p, d.c_variance_rad);
				uint8_t gps_flags = (d.vel_ned_valid ? 1u : 0u)
						    | (PX4_ISFINITE(d.heading) ? 2u : 0u)
						    | (d.time_utc_usec != 0 ? 4u : 0u)
						    | (d.rtcm_crc_failed ? 8u : 0u);
				put_u8(p, gps_flags);
				put_u64(p, d.time_utc_usec);
				put_u8(p, d.jamming_state);
				put_u8(p, d.spoofing_state);
				put_u8(p, d.authentication_state);
				put_u32(p, d.system_error);
				count++;
			}

			index++;
		}

		return class_code;
	}

	if (info.code == 6) {
		uint8_t index = 0;

		for (auto &sub : _battery_subs) {
			if (instance_filter != 0xFF && index != instance_filter) {
				index++;
				continue;
			}

			battery_status_s d{};

			if (sub.copy(&d)) {
				const bool invalid = !d.connected || (d.remaining < 0.f) || !PX4_ISFINITE(d.remaining);
				const uint8_t code = invalid ? CODE_FAIL : capacity_code(d.remaining);
				uint8_t *p = out + count * info.record_size;
				const uint32_t ts_ms = static_cast<uint32_t>(d.timestamp / 1000);
				write_header_b(p, index, code, record_flags(false, ts_ms != 0, invalid, false), ts_ms);
				put_u8(p, d.id);
				put_u8(p, d.connected ? 1 : 0);
				put_f32(p, d.voltage_v);
				put_f32(p, d.current_a);
				put_f32(p, d.remaining);
				put_f32(p, d.temperature);
				put_u16(p, d.capacity);
				put_u8(p, d.cell_count);
				put_u8(p, d.warning);
				put_u16(p, d.faults);
				put_u16(p, d.cycle_count);
				put_u16(p, d.state_of_health);
				put_f32(p, d.max_cell_voltage_delta);
				count++;
			}

			index++;
		}

		return class_code;
	}

	if (info.code == 8) {
		esc_status_s status{};

		if (_esc_status_sub.copy(&status)) {
			const uint8_t n = (status.esc_count < esc_status_s::CONNECTED_ESC_MAX)
					  ? status.esc_count : esc_status_s::CONNECTED_ESC_MAX;
			const uint32_t ts_ms = static_cast<uint32_t>(status.timestamp / 1000);

			for (uint8_t i = 0; i < n; i++) {
				if (instance_filter != 0xFF && i != instance_filter) {
					continue;
				}

				const bool online = (status.esc_online_flags & (1u << i)) != 0;
				write_esc_record(out + count * info.record_size, i, ts_ms, online, status.esc[i]);
				count++;
			}
		}

		return class_code;
	}

	if (info.code == 11) {
		uint8_t index = 0;

		for (auto &sub : _distance_subs) {
			if (instance_filter == 0xFF || index == instance_filter) {
				distance_sensor_s d{};

				if (sub.copy(&d) && d.device_id != 0) {
					const uint32_t ts_ms = static_cast<uint32_t>(d.timestamp / 1000);
					write_distance_record(out + count * info.record_size, index, ts_ms, d, class_code);
					count++;
				}
			}

			index++;
		}

		return class_code;
	}

	if (info.code == 100) {
		uint8_t index = 0;

		for (auto &sub : _telemetry_subs) {
			if (instance_filter == 0xFF || index == instance_filter) {
				telemetry_status_s d{};

				if (sub.copy(&d)) {
					const uint32_t ts_ms = static_cast<uint32_t>(d.timestamp / 1000);
					write_comm_link_record(out + count * info.record_size, index, ts_ms, d, class_code);
					count++;
				}
			}

			index++;
		}

		return class_code;
	}

	// Remaining classes are not serialized yet. Single-instance classes get one
	// placeholder record with status=1, TIMESTAMP_VALID=0 and VALUE_INVALID=1
	// (02 §1.7); multi-instance classes return count=0 and are reported as
	// "installed but not detected" by process_query().
	if (info.max_instances == 1 && (instance_filter == 0xFF || instance_filter == 0)) {
		uint8_t *p = out;
		memset(p, 0, info.record_size);
		const uint8_t flags = record_flags(true, false, true, false);

		if (is_header_a(info.code)) {
			write_header_a(p, 0, CODE_FAIL, flags, 0, 0);

		} else {
			write_header_b(p, 0, CODE_FAIL, flags, 0);
		}

		count = 1;
		return CODE_FAIL;
	}

	return class_code;
}

void DeviceStatus::send_response(const device_query_request_s &req, uint8_t result,
				 uint8_t class_status, uint8_t record_format_ver,
				 uint8_t record_size, uint8_t count, const uint8_t *records)
{
	// Error responses are always a single empty page (03 §5.3): count=0,
	// page_records=0, page_count=1, page_index=0, record_size=0, class_status=0.
	const uint32_t ts_ms = static_cast<uint32_t>(hrt_absolute_time() / 1000);

	uint8_t payload[227] {};
	uint8_t *h = payload;
	put_u8(h, count);
	put_u8(h, req.device_code);
	put_u8(h, result);
	put_u8(h, class_status);
	put_u8(h, record_format_ver);
	put_u8(h, (count > 0) ? record_size : 0);
	put_u32(h, ts_ms);
	put_u16(h, req.query_id);
	put_u8(h, 0);
	put_u8(h, 1);
	put_u8(h, 0);

	if ((count > 0) && (records != nullptr)) {
		memcpy(payload + 15, records, count * record_size);
	}

	device_query_response_s resp{};
	resp.timestamp = hrt_absolute_time();
	resp.timestamp_ms = ts_ms;
	resp.query_id = req.query_id;
	resp.device_code = req.device_code;
	resp.result = result;
	resp.class_status = class_status;
	resp.record_format_ver = record_format_ver;
	resp.record_size = (count > 0) ? record_size : 0;
	resp.count = count;
	resp.page_index = 0;
	resp.page_count = 1;
	resp.page_records = 0;
	memcpy(resp.payload, payload, sizeof(resp.payload));
	_response_pub.publish(resp);

	PX4_INFO("RESP code=%u result=%u count=%u class_status=%u qid=%u",
		 static_cast<unsigned>(req.device_code), static_cast<unsigned>(result),
		 static_cast<unsigned>(count), static_cast<unsigned>(class_status),
		 static_cast<unsigned>(req.query_id));
}

void DeviceStatus::process_query(const device_query_request_s &req)
{
	// Verification aid (03 §12): one line per query so the request fields can be
	// checked against the QGC sender log (80011: code/instance/query_id).
	PX4_INFO("QUERY code=%u instance=%u query_id=%u",
		 static_cast<unsigned>(req.device_code), static_cast<unsigned>(req.instance),
		 static_cast<unsigned>(req.query_id));

	const DeviceClassInfo *info = find_class(req.device_code);

	// 015 is a virtual class with no instances or records; queries must return
	// UNKNOWN_DEVICE_CODE (02 §1.5, 03 §4.2).
	if ((info != nullptr) && (info->code == 15)) {
		info = nullptr;
	}

	uint8_t result = 0;
	uint8_t class_status = 0;
	uint8_t record_format_ver = (info != nullptr) ? info->record_format_ver : 1;
	uint8_t record_size = 0;
	uint8_t count = 0;

	int32_t manifest_version = 0;
	param_get(_param_manifest_ver, &manifest_version);

	if (info == nullptr) {
		result = 1; // UNKNOWN_DEVICE_CODE

	} else if (manifest_version == 0) {
		result = 3; // NOT_CONFIGURED

	} else if (req.instance != 0xFF && req.instance >= info->max_instances) {
		result = 2; // INSTANCE_OUT_OF_RANGE
	}

	if (result != 0) {
		send_response(req, result, 0, record_format_ver, 0, 0, nullptr);
		return;
	}

	// Not installed: OK with no records and class_status=0 (02 §1.7, 03 §5.2).
	int32_t installed_mask = 0;
	param_get(_param_installed_mask, &installed_mask);

	if ((installed_mask & (1 << info->bit)) == 0) {
		send_response(req, 0, 0, record_format_ver, 0, 0, nullptr);
		return;
	}

	count = 0;
	class_status = build_records(*info, req.instance, _records, count);
	record_size = info->record_size;

	// Installed multi-instance class with no instance currently published:
	// report "installed but not detected" (class_status=1) instead of a
	// misleading OK (02 §1.7, 03 §5.2). A specific instance that does not
	// exist is still a normal empty result, not a class failure.
	if ((count == 0) && (req.instance == 0xFF) && (info->max_instances > 1)) {
		class_status = CODE_FAIL;
	}

	// A single response fits if count <= floor(212 / record_size). Larger
	// results require pagination and a non-zero query_id (03 §5.4).
	const unsigned per_page = (record_size > 0) ? (212 / record_size) : 0;

	if (count > per_page && req.query_id == 0) {
		send_response(req, 6, 0, record_format_ver, 0, 0, nullptr); // QUERY_ID_REQUIRED
		return;
	}

	// Multi-page responses are sent as one uORB message per page. The stream
	// maps each message to one 80012 frame; ordering is preserved because the
	// work queue publishes them back to back.
	const unsigned pages = (count == 0) ? 1 : ((count + per_page - 1) / per_page);

	for (unsigned page = 0; page < pages; page++) {
		const unsigned first = page * per_page;
		const unsigned n = (count == 0) ? 0 : ((count - first > per_page) ? per_page : (count - first));
		const uint32_t ts_ms = static_cast<uint32_t>(hrt_absolute_time() / 1000);

		uint8_t payload[227] {};
		uint8_t *h = payload;
		put_u8(h, count);
		put_u8(h, req.device_code);
		put_u8(h, 0);
		put_u8(h, class_status);
		put_u8(h, record_format_ver);
		put_u8(h, (count > 0) ? record_size : 0);
		put_u32(h, ts_ms);
		put_u16(h, req.query_id);
		put_u8(h, static_cast<uint8_t>(page));
		put_u8(h, static_cast<uint8_t>(pages));
		put_u8(h, static_cast<uint8_t>(n));

		if (n > 0) {
			memcpy(payload + 15, _records + first * record_size, n * record_size);
		}

		device_query_response_s resp{};
		resp.timestamp = hrt_absolute_time();
		resp.timestamp_ms = ts_ms;
		resp.query_id = req.query_id;
		resp.device_code = req.device_code;
		resp.result = 0;
		resp.class_status = class_status;
		resp.record_format_ver = record_format_ver;
		resp.record_size = (count > 0) ? record_size : 0;
		resp.count = count;
		resp.page_index = static_cast<uint8_t>(page);
		resp.page_count = static_cast<uint8_t>(pages);
		resp.page_records = static_cast<uint8_t>(n);
		memcpy(resp.payload, payload, sizeof(resp.payload));
		_response_pub.publish(resp);

		PX4_INFO("RESP code=%u page=%u/%u records=%u count=%u qid=%u",
			 static_cast<unsigned>(req.device_code), static_cast<unsigned>(page),
			 static_cast<unsigned>(pages), static_cast<unsigned>(n),
			 static_cast<unsigned>(count), static_cast<unsigned>(req.query_id));
	}
}

void DeviceStatus::Run()
{
	if (should_exit()) {
		ScheduleClear();
		exit_and_cleanup();
		return;
	}

	device_query_request_s req;

	while (_query_sub.update(&req)) {
		process_query(req);
	}

	publish_summary();
	// The 100 ms cadence is driven by ScheduleOnInterval() set in task_spawn();
	// publish_summary() enforces the 1 Hz heartbeat and de-duplicates unchanged
	// summaries.
}

int DeviceStatus::task_spawn(int argc, char *argv[])
{
	DeviceStatus *dev = new DeviceStatus();

	if (!dev) {
		PX4_ERR("alloc failed");
		return PX4_ERROR;
	}

	_object.store(dev);

	if (!dev->init()) {
		delete dev;
		_object.store(nullptr);
		return PX4_ERROR;
	}

	dev->ScheduleOnInterval(100_ms, 10000);
	_task_id = task_id_is_work_queue;
	return PX4_OK;
}

int DeviceStatus::custom_command(int argc, char *argv[])
{
	if (!is_running()) {
		int ret = DeviceStatus::task_spawn(argc, argv);

		if (ret) {
			return ret;
		}
	}

	return print_usage("unknown command");
}

int DeviceStatus::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
Device inventory and status reporter for the mavlink_devices v1 protocol.
Reads DEV_MANIFEST_VER and DEV_INST_MASK, publishes the 30-class 3-bit
SUMMARY (MAVLink 80010 via device_status) and answers DEVICE_QUERY_REQ
(MAVLink 80011 -> device_query_response -> 80012).

### Examples
CLI usage example:
$ device_status start
)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("device_status", "system");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

extern "C" __EXPORT int device_status_main(int argc, char *argv[])
{
	return DeviceStatus::main(argc, argv);
}
