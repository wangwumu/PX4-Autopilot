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

#include "AirborneMonitor.hpp"

#include <drivers/drv_hrt.h>
#include <lib/geo/geo.h>
#include <mathlib/mathlib.h>
#include <matrix/math.hpp>
#include <px4_platform_common/defines.h>
#include <px4_platform_common/log.h>

using matrix::Quatf;
using matrix::Vector3f;
using namespace time_literals;

AirborneMonitor::AirborneMonitor() :
	ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::lp_default)
{
}

bool AirborneMonitor::init()
{
	ScheduleOnInterval(RUN_INTERVAL_US);

	return true;
}

void AirborneMonitor::Run()
{
	if (should_exit()) {
		ScheduleClear();
		exit_and_cleanup();
		return;
	}

	const hrt_abstime now = hrt_absolute_time();

	actuator_armed_s armed{};
	_armed_sub.copy(&armed);

	vehicle_thrust_setpoint_s thrust_sp{};
	_thrust_sp_sub.copy(&thrust_sp);

	vehicle_local_position_s lpos{};
	_lpos_sub.copy(&lpos);

	vtol_vehicle_status_s vtol{};
	_vtol_sub.copy(&vtol);

	airspeed_validated_s airspeed{};
	_airspeed_sub.copy(&airspeed);

	takeoff_status_s tko{};
	_takeoff_sub.copy(&tko);

	const bool armed_now = armed.armed;

	// Arming edge: the altitude baseline is taken here, never at power-on.
	// A vehicle carried from the parking area to the takeoff area before
	// arming therefore cannot disturb the baseline.
	if (armed_now && !_was_armed) {
		_z0 = lpos.z;
		_z0_valid = lpos.z_valid;
		_peak_up_accel = 0.f;
		_peak_thrust = 0.f;
		_dz_max = 0.f;
		_gate_seen = false;
		_evidence = 0;
		_arm_ts = now;

		PX4_INFO("airborne: ARMED z0=%.2f zv=%d\n", (double)_z0, (int)_z0_valid);

	} else if (!armed_now && _was_armed) {
		PX4_INFO("airborne: DISARMED t=%.1fs L=%d ev=%u dzmax=%.1f pk=%+.1f thr=%.2f\n",
			 (double)((now - _arm_ts) * 1e-6), (int)_latched, (unsigned)_evidence,
			 (double)_dz_max, (double)_peak_up_accel, (double)_peak_thrust);
	}

	_was_armed = armed_now;

	const Vector3f thrust{thrust_sp.xyz[0], thrust_sp.xyz[1], thrust_sp.xyz[2]};
	const float thrust_mag = thrust.norm();

	// The gate only rules out ground idle. It is NOT a judgement about
	// whether the thrust is large enough to take off.
	const bool gate = armed_now && (thrust_mag > THRUST_GATE);

	// Vertical acceleration: bias-corrected IMU (body FRD, gravity included)
	// rotated to earth frame, gravity removed, up positive. Folded into the
	// peak on every fresh sample - instantaneous maximum, no averaging.
	float up_accel = NAN;

	if (_accel_sub.updated()) {
		vehicle_acceleration_s accel{};

		if (_accel_sub.copy(&accel)) {
			vehicle_attitude_s att{};

			if (_att_sub.copy(&att)) {
				const Quatf q(att.q);
				// vehicle_acceleration carries the accelerometer's specific force, i.e.
				// proper acceleration: level and at rest it reads -g on the FRD z axis
				// (accelerometers measure a - g, and g points down). Rotating to NED
				// keeps that sign, so the physical down acceleration is f_ned(2) + g
				// and the upward acceleration is its negation. Getting this backwards
				// adds a constant 2g and makes the accel evidence trivially true.
				const Vector3f a_earth = q.rotateVector(Vector3f(accel.xyz[0], accel.xyz[1], accel.xyz[2]));
				up_accel = -(a_earth(2) + CONSTANTS_ONE_G);
			}

			if (gate && PX4_ISFINITE(up_accel)) {
				_peak_up_accel = math::max(_peak_up_accel, up_accel);
			}
		}
	}

	if (gate) {
		_peak_thrust = math::max(_peak_thrust, thrust_mag);
		_gate_seen = true;
	}

	const float dz = (_z0_valid && lpos.z_valid) ? (_z0 - lpos.z) : NAN;

	if (PX4_ISFINITE(dz)) {
		_dz_max = math::max(_dz_max, dz);
	}

	// Edge prints: the two state machines whose handovers can move the thrust
	// setpoint without anything physically changing. Printed only on change, and
	// they carry dz / vertical speed / thrust so a handover can be tied to a
	// moment in the climb.
	{
		const float vz_up = lpos.v_z_valid ? -lpos.vz : NAN;

		if (tko.takeoff_state != _last_tko_state) {
			PX4_INFO("airborne: TKO %u->%u dz=%.1f vz=%+.1f thr=%.2f\n",
				 (unsigned)_last_tko_state, (unsigned)tko.takeoff_state,
				 (double)dz, (double)vz_up, (double)thrust_mag);
			_last_tko_state = tko.takeoff_state;
		}

		if (vtol.vehicle_vtol_state != _last_vtol_state) {
			PX4_INFO("airborne: VTOL %u->%u dz=%.1f vz=%+.1f thr=%.2f\n",
				 (unsigned)_last_vtol_state, (unsigned)vtol.vehicle_vtol_state,
				 (double)dz, (double)vz_up, (double)thrust_mag);
			_last_vtol_state = vtol.vehicle_vtol_state;
		}
	}

	// H is "gained at least HEIGHT_THR_M since arming", so it must be judged on the
	// peak gained, not on the instantaneous value: an aircraft that climbed to 6 m
	// and came back down to 3 m has still proven it left the ground. (The 49 m
	// dip-to-47.8 m in the third SITL run is the same effect, only far above the
	// floor - it would merely have delayed the latch, never lost evidence.)
	const bool h_ok = _dz_max >= HEIGHT_THR_M;
	const bool a_ok = (_peak_up_accel >= ACCEL_THR_MPS2);

	// The three takeoff conditions are AND-ed: thrust seen, altitude gained,
	// vertical acceleration peak. All three are "since the arming edge", not
	// necessarily simultaneous.
	const bool takeoff_proven = _gate_seen && h_ok && a_ok;

	// Independent reinforcement: a transition to fixed wing that completed
	// while armed is only possible in flight (or, on the ground, is caught by
	// the armed-time landed proof used for ground operations).
	const bool transition_ok = armed_now && (vtol.vehicle_vtol_state == vtol_vehicle_status_s::VEHICLE_VTOL_STATE_FW);

	if (!_latched && (takeoff_proven || transition_ok)) {
		_latched = true;
		_evidence = (h_ok ? 1 : 0) | (a_ok ? 2 : 0) | (transition_ok ? 4 : 0);

		PX4_INFO("airborne: LATCHED ev=%u AND=%d H=%d A=%d TRI=%d t=%.2fs dz=%.2f pk=%+.2f vtol=%u aspd=%.1f\n",
			 (unsigned)_evidence, (int)takeoff_proven, (int)h_ok, (int)a_ok, (int)transition_ok,
			 (double)((now - _arm_ts) * 1e-6), (double)dz, (double)_peak_up_accel,
			 (unsigned)vtol.vehicle_vtol_state, (double)airspeed.calibrated_airspeed_m_s);
	}
}

int AirborneMonitor::print_status()
{
	PX4_INFO("armed baseline: z0=%.2f (z_valid=%d), since arming: latched=%d evidence=%u "
		 "dz_max=%.2f peak_up_accel=%.2f peak_thrust=%.2f",
		 (double)_z0, (int)_z0_valid, (int)_latched, (unsigned)_evidence,
		 (double)_dz_max, (double)_peak_up_accel, (double)_peak_thrust);

	return 0;
}

int AirborneMonitor::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int AirborneMonitor::task_spawn(int argc, char *argv[])
{
	AirborneMonitor *instance = new AirborneMonitor();

	if (instance) {
		_object.store(instance);
		_task_id = task_id_is_work_queue;

		if (instance->init()) {
			return PX4_OK;
		}

	} else {
		PX4_ERR("alloc failed");
	}

	delete instance;
	_object.store(nullptr);
	_task_id = -1;

	return PX4_ERROR;
}

int AirborneMonitor::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
Takeoff-evidence probe. Measures, but never acts on, the inputs of the
"airborne" latch:

  gate  armed AND normalized thrust setpoint magnitude > 0.30, seen at
        least once since the arming edge
  H     altitude gained since the arming edge >= 5 m
  A     peak upward vertical acceleration while the gate held >= 1 m/s^2
  T     VTOL transition to fixed wing complete while armed

gate, H and A are AND-ed. T is an independent reinforcement and latches
on its own.

Prints the live values at 5 Hz while armed, a line at arming/disarming and
one line when the latch sets. Use it to calibrate the floor thresholds from
real takeoffs; it does not change any command behaviour.

)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("airborne_monitor", "system");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

extern "C" __EXPORT int airborne_monitor_main(int argc, char *argv[])
{
	return AirborneMonitor::main(argc, argv);
}
