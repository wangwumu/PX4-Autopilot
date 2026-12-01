/****************************************************************************
 *
 *   Copyright (c) 2026 ABC Project. All rights reserved.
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
 * @file AirborneMonitor.hpp
 *
 * Takeoff-evidence probe.
 *
 * MEASUREMENT ONLY: this module never blocks, alters or replaces a command.
 * It exists to calibrate the "airborne" criteria with real flight data:
 *
 *   gate     armed AND normalized thrust setpoint magnitude > THRUST_GATE,
 *            seen at least once since the arming edge
 *   H        altitude gained since the arming edge >= HEIGHT_THR_M
 *   A        peak upward vertical acceleration (earth frame, gravity removed)
 *            while the gate held >= ACCEL_THR_MPS2
 *   T        VTOL transition to fixed wing complete while armed
 *
 * gate, H and A are AND-ed: all three must have occurred since arming.
 * Their thresholds are floor values, low enough that any real takeoff
 * satisfies them; the strength comes from the conjunction, not from any
 * single threshold. T is an independent reinforcement: a fixed-wing
 * transition that completes while armed latches the state on its own
 * (no airspeed qualifier - the residual "transition on the ground" case
 * is harmless because ground operations are gated by an armed-time landed
 * proof, not by the absence of this latch).
 *
 * Consequence of AND: a broken/stale input means the air state cannot be
 * PROVEN. The latch is a positive air proof only - never use its absence
 * as a ground proof.
 *
 * The acceleration input is vehicle_acceleration (bias corrected IMU,
 * body FRD, gravity included) rotated to earth frame and reduced by g.
 * The peak is a true instantaneous maximum: it is updated on every fresh
 * accelerometer sample, never averaged.
 */

#pragma once

#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>

#include <uORB/Subscription.hpp>
#include <uORB/topics/actuator_armed.h>
#include <uORB/topics/airspeed_validated.h>
#include <uORB/topics/takeoff_status.h>
#include <uORB/topics/vehicle_acceleration.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_thrust_setpoint.h>
#include <uORB/topics/vtol_vehicle_status.h>

class AirborneMonitor : public ModuleBase<AirborneMonitor>, public px4::ScheduledWorkItem
{
public:
	AirborneMonitor();
	~AirborneMonitor() override = default;

	/** @see ModuleBase */
	static int task_spawn(int argc, char *argv[]);

	/** @see ModuleBase */
	static int custom_command(int argc, char *argv[]);

	/** @see ModuleBase */
	static int print_usage(const char *reason = nullptr);

	bool init();

	int print_status() override;

private:
	void Run() override;

	static constexpr uint64_t RUN_INTERVAL_US{10000};  // 100 Hz, fast enough to see the takeoff pulse

	// Floor thresholds: each one alone proves nothing, the conjunction does.
	// TODO: confirm from SITL / flight logs; these are deliberately low.
	static constexpr float THRUST_GATE{0.30f};   // normalized thrust setpoint magnitude
	static constexpr float ACCEL_THR_MPS2{1.0f}; // upward vertical acceleration
	static constexpr float HEIGHT_THR_M{5.0f};

	uORB::Subscription _armed_sub{ORB_ID(actuator_armed)};
	uORB::Subscription _thrust_sp_sub{ORB_ID(vehicle_thrust_setpoint), 0};
	uORB::Subscription _lpos_sub{ORB_ID(vehicle_local_position)};
	uORB::Subscription _accel_sub{ORB_ID(vehicle_acceleration)};
	uORB::Subscription _att_sub{ORB_ID(vehicle_attitude)};
	uORB::Subscription _vtol_sub{ORB_ID(vtol_vehicle_status)};
	uORB::Subscription _airspeed_sub{ORB_ID(airspeed_validated)};
	uORB::Subscription _takeoff_sub{ORB_ID(takeoff_status)};

	bool _was_armed{false};
	bool _gate_seen{false};
	bool _latched{false};
	uint8_t _evidence{0};

	// Edge-print bookkeeping only; 255 = never observed yet.
	uint8_t _last_tko_state{255};
	uint8_t _last_vtol_state{255};

	float _z0{0.f};
	bool _z0_valid{false};
	float _peak_up_accel{0.f};
	float _peak_thrust{0.f};
	float _dz_max{0.f};

	hrt_abstime _arm_ts{0};
};
