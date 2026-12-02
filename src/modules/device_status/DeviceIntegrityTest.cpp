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

#include <gtest/gtest.h>

namespace
{

constexpr uint64_t kBaseTimeUs = 1'000'000;
constexpr uint64_t kMillisUs = 1'000;

DeviceIntegrityInputs base_inputs()
{
	DeviceIntegrityInputs inputs{};
	inputs.angular_velocity_available = true;
	inputs.vz_valid = true;
	inputs.vz = 0.f;
	inputs.rates_setpoint_valid = true;
	inputs.roll_rate = 0.f;
	inputs.pitch_rate = 0.f;
	inputs.roll_rate_sp = 0.f;
	inputs.pitch_rate_sp = 0.f;
	inputs.mc_mode = true;
	return inputs;
}

} // namespace

TEST(DeviceIntegrity, ImuFunctionalLoss)
{
	DeviceIntegrityInputs inputs = base_inputs();
	DeviceIntegrityState state{};

	inputs.angular_velocity_invalid = true;
	EXPECT_TRUE(device_integrity_crisis(inputs, state, kBaseTimeUs));

	inputs = base_inputs();
	inputs.attitude_invalid = true;
	inputs.angular_velocity_available = false;
	EXPECT_TRUE(device_integrity_crisis(inputs, state, kBaseTimeUs));

	// Attitude invalid but angular velocity is still usable: not a functional loss.
	inputs.angular_velocity_available = true;
	EXPECT_FALSE(device_integrity_crisis(inputs, state, kBaseTimeUs));
}

TEST(DeviceIntegrity, EscOrMotorCriticalFailure)
{
	DeviceIntegrityInputs inputs = base_inputs();
	DeviceIntegrityState state{};

	inputs.fd_motor = true;
	inputs.motor_failure_mask = 0;
	EXPECT_FALSE(device_integrity_crisis(inputs, state, kBaseTimeUs));

	inputs.motor_failure_mask = 0x3;
	EXPECT_TRUE(device_integrity_crisis(inputs, state, kBaseTimeUs));
}

TEST(DeviceIntegrity, Px4Termination)
{
	DeviceIntegrityInputs inputs = base_inputs();
	DeviceIntegrityState state{};
	inputs.terminated = true;
	EXPECT_TRUE(device_integrity_crisis(inputs, state, kBaseTimeUs));
}

TEST(DeviceIntegrity, FallNeedsHalfSecond)
{
	DeviceIntegrityInputs inputs = base_inputs();
	DeviceIntegrityState state{};
	inputs.vz = 5.1f;

	EXPECT_FALSE(device_integrity_crisis(inputs, state, kBaseTimeUs));
	EXPECT_FALSE(device_integrity_crisis(inputs, state, kBaseTimeUs + 499 * kMillisUs));
	EXPECT_TRUE(device_integrity_crisis(inputs, state, kBaseTimeUs + 500 * kMillisUs));
}

TEST(DeviceIntegrity, FallResetsAndExclusions)
{
	DeviceIntegrityInputs inputs = base_inputs();
	DeviceIntegrityState state{};
	inputs.vz = 5.1f;

	EXPECT_FALSE(device_integrity_crisis(inputs, state, kBaseTimeUs + 400 * kMillisUs));

	// Condition disappears: timer resets.
	inputs.vz = 1.f;
	EXPECT_FALSE(device_integrity_crisis(inputs, state, kBaseTimeUs + 450 * kMillisUs));

	inputs.vz = 5.1f;
	EXPECT_FALSE(device_integrity_crisis(inputs, state, kBaseTimeUs + 500 * kMillisUs));
	EXPECT_TRUE(device_integrity_crisis(inputs, state, kBaseTimeUs + 1'000 * kMillisUs));

	// Each exclusion prevents the fall condition from starting.
	inputs = base_inputs();
	inputs.vz = 5.1f;
	state = DeviceIntegrityState{};
	inputs.landed = true;
	EXPECT_FALSE(device_integrity_crisis(inputs, state, kBaseTimeUs + 2'000 * kMillisUs));

	inputs.landed = false;
	inputs.in_land_mode = true;
	EXPECT_FALSE(device_integrity_crisis(inputs, state, kBaseTimeUs + 4'000 * kMillisUs));

	inputs.in_land_mode = false;
	inputs.fixed_wing_system_failure = true;
	EXPECT_FALSE(device_integrity_crisis(inputs, state, kBaseTimeUs + 6'000 * kMillisUs));

	inputs.fixed_wing_system_failure = false;
	inputs.vz_valid = false;
	EXPECT_FALSE(device_integrity_crisis(inputs, state, kBaseTimeUs + 8'000 * kMillisUs));
}

TEST(DeviceIntegrity, SpinMcNeeds300ms)
{
	DeviceIntegrityInputs inputs = base_inputs();
	DeviceIntegrityState state{};
	inputs.roll_rate = 3.5f;

	EXPECT_FALSE(device_integrity_crisis(inputs, state, kBaseTimeUs));
	EXPECT_FALSE(device_integrity_crisis(inputs, state, kBaseTimeUs + 299 * kMillisUs));
	EXPECT_TRUE(device_integrity_crisis(inputs, state, kBaseTimeUs + 300 * kMillisUs));
}

TEST(DeviceIntegrity, SpinFwNeeds500ms)
{
	DeviceIntegrityInputs inputs = base_inputs();
	DeviceIntegrityState state{};
	inputs.mc_mode = false;
	inputs.pitch_rate = -3.5f;

	EXPECT_FALSE(device_integrity_crisis(inputs, state, kBaseTimeUs));
	EXPECT_FALSE(device_integrity_crisis(inputs, state, kBaseTimeUs + 499 * kMillisUs));
	EXPECT_TRUE(device_integrity_crisis(inputs, state, kBaseTimeUs + 500 * kMillisUs));
}

TEST(DeviceIntegrity, SpinIgnoresCommandedRatesAndMissingSetpoint)
{
	DeviceIntegrityInputs inputs = base_inputs();
	DeviceIntegrityState state{};

	// High rate but the setpoint commands it: not a spin.
	inputs.roll_rate = 3.5f;
	inputs.roll_rate_sp = 3.4f;
	EXPECT_FALSE(device_integrity_crisis(inputs, state, kBaseTimeUs + 1'000 * kMillisUs));

	// No fresh setpoint: do not guess.
	inputs = base_inputs();
	inputs.rates_setpoint_valid = false;
	inputs.roll_rate = 5.f;
	EXPECT_FALSE(device_integrity_crisis(inputs, state, kBaseTimeUs + 2'000 * kMillisUs));
}

TEST(DeviceIntegrity, SpinResetsWhenConditionClears)
{
	DeviceIntegrityInputs inputs = base_inputs();
	DeviceIntegrityState state{};
	inputs.roll_rate = 3.5f;

	EXPECT_FALSE(device_integrity_crisis(inputs, state, kBaseTimeUs + 200 * kMillisUs));
	inputs.roll_rate = 0.f;
	EXPECT_FALSE(device_integrity_crisis(inputs, state, kBaseTimeUs + 250 * kMillisUs));

	inputs.roll_rate = 3.5f;
	EXPECT_FALSE(device_integrity_crisis(inputs, state, kBaseTimeUs + 300 * kMillisUs));
	EXPECT_TRUE(device_integrity_crisis(inputs, state, kBaseTimeUs + 600 * kMillisUs));
}
