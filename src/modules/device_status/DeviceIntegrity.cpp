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

#include "DeviceIntegrity.hpp"

#include <math.h>

namespace
{

// Initial design values; calibrate on the real aircraft.
constexpr float FALL_VZ_MPS = 5.0f;
constexpr uint64_t FALL_HOLD_US = 500'000;

constexpr float SPIN_RATE_RAD_S = 3.0f;
constexpr float SPIN_ERROR_RAD_S = 2.0f;
constexpr uint64_t SPIN_HOLD_MC_US = 300'000;
constexpr uint64_t SPIN_HOLD_FW_US = 500'000;

bool elapsed_since(uint64_t &since_us, bool active, uint64_t now_us, uint64_t hold_us)
{
	if (!active) {
		since_us = 0;
		return false;
	}

	if (since_us == 0) {
		since_us = now_us;
	}

	return (since_us != 0) && (now_us - since_us >= hold_us);
}

} // namespace

bool device_integrity_crisis(const DeviceIntegrityInputs &inputs, DeviceIntegrityState &state,
			     uint64_t now_us)
{
	// IMU functional loss: no usable angular velocity at all. A single failed
	// instance with a healthy backup must not set 100.
	if (inputs.angular_velocity_invalid
	    || (inputs.attitude_invalid && !inputs.angular_velocity_available)) {
		return true;
	}

	// Any critical ESC/motor failure (thrust loss), regardless of flight phase.
	if (inputs.fd_motor && inputs.motor_failure_mask != 0) {
		return true;
	}

	// PX4 has already terminated.
	if (inputs.terminated) {
		return true;
	}

	// Uncontrolled descent: NED vz is positive downwards. Exclude landing
	// modes, landed state and quad-chute/parachute descent.
	const bool fall_now = inputs.vz_valid
			      && (inputs.vz > FALL_VZ_MPS)
			      && !inputs.landed
			      && !inputs.in_land_mode
			      && !inputs.fixed_wing_system_failure;

	if (elapsed_since(state.fall_since_us, fall_now, now_us, FALL_HOLD_US)) {
		return true;
	}

	// Spin: high roll/pitch rate that is not commanded. Yaw is excluded
	// because multicopter yaw rate commands routinely exceed 3 rad/s.
	const float roll = fabsf(inputs.roll_rate);
	const float pitch = fabsf(inputs.pitch_rate);
	const bool high_rate = (roll > SPIN_RATE_RAD_S) || (pitch > SPIN_RATE_RAD_S);
	const bool off_setpoint = (fabsf(inputs.roll_rate - inputs.roll_rate_sp) > SPIN_ERROR_RAD_S)
				  || (fabsf(inputs.pitch_rate - inputs.pitch_rate_sp) > SPIN_ERROR_RAD_S);
	const bool spin_now = inputs.rates_setpoint_valid && high_rate && off_setpoint;
	const uint64_t hold_us = inputs.mc_mode ? SPIN_HOLD_MC_US : SPIN_HOLD_FW_US;

	const bool spin_confirmed = elapsed_since(state.spin_since_us, spin_now, now_us, hold_us);
	return spin_confirmed;
}
