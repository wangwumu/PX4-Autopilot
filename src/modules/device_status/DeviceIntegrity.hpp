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
 * 3. Neither the name of the copyright holder nor the names of its
 *    contributors may be used to endorse or promote products derived
 *    from this software without specific prior written permission.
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

#pragma once

#include <stdint.h>

/**
 * Device integrity virtual class (015) crisis evaluation.
 *
 * Pure logic, no uORB dependency, so it can be unit-tested. The device_status
 * module fills the inputs from uORB and maps the result to 100/111.
 *
 * Design: docs/PX4-Autopilot/device_integrity_virtual_device.md.
 * This only informs the ground station; it does not trigger any PX4 action.
 */
struct DeviceIntegrityInputs {
	// IMU functional loss (failsafe_flags).
	bool angular_velocity_invalid{false};
	bool attitude_invalid{false};
	bool angular_velocity_available{false};

	// Critical ESC/motor failure (failure_detector_status).
	bool fd_motor{false};
	uint16_t motor_failure_mask{0};

	// PX4 already terminated.
	bool terminated{false};

	// Fall detection (vehicle_local_position, NED: down positive).
	bool vz_valid{false};
	float vz{0.f};
	bool landed{false};
	bool in_land_mode{false};
	bool fixed_wing_system_failure{false};

	// Spin detection (vehicle_angular_velocity vs vehicle_rates_setpoint).
	bool rates_setpoint_valid{false};
	float roll_rate{0.f};
	float pitch_rate{0.f};
	float roll_rate_sp{0.f};
	float pitch_rate_sp{0.f};
	bool mc_mode{true};
};

struct DeviceIntegrityState {
	uint64_t fall_since_us{0};
	uint64_t spin_since_us{0};
};

/**
 * @return true if the vehicle is in crisis (100), false for normal (111).
 */
bool device_integrity_crisis(const DeviceIntegrityInputs &inputs, DeviceIntegrityState &state,
			     uint64_t now_us);
