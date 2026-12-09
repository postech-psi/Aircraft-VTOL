/****************************************************************************
 *
 *   Copyright (c) 2015-2022 PX4 Development Team. All rights reserved.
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
 * @file standard.cpp
 *
 * @author Simon Wilks		<simon@uaventure.com>
 * @author Roman Bapst		<bapstroman@gmail.com>
 * @author Andreas Antener	<andreas@uaventure.com>
 * @author Sander Smeets	<sander@droneslab.com>
 *
*/

#include "standard.h"
#include "vtol_att_control_main.h"

#include <float.h>
#include <parameters/param.h>
#include <cstring>

using namespace matrix;

Standard::Standard(VtolAttitudeControl *attc) :
	VtolType(attc)
{
}

void
Standard::parameters_update()
{
	VtolType::updateParams();

	// make sure that pusher ramp in backtransition is smaller than back transition (max) duration
	_param_vt_b_trans_ramp.set(math::min(_param_vt_b_trans_ramp.get(), _param_vt_b_trans_dur.get()));
}

void Standard::update_vtol_state()
{
	update_transition_safety();
	/* After flipping the switch the vehicle will start the pusher (or tractor) motor, picking up
	 * forward speed. After the vehicle has picked up enough speed the rotors shutdown.
	 * For the back transition the pusher motor is immediately stopped and rotors reactivated.
	 */

	float mc_weight = _mc_roll_weight;

	if (_vtol_vehicle_status->fixed_wing_system_failure) {
		// Failsafe event, engage mc motors immediately
		_vtol_mode = vtol_mode::MC_MODE;
		_pusher_throttle = 0.0f;

	} else if (!_attc->is_fixed_wing_requested()) {

		// the transition to fw mode switch is off
		if (_vtol_mode == vtol_mode::MC_MODE) {
			// in mc mode
			_vtol_mode = vtol_mode::MC_MODE;
			mc_weight = 1.0f;

		} else if (_vtol_mode == vtol_mode::FW_MODE) {
			// Regular backtransition
			resetTransitionStates();
			_vtol_mode = vtol_mode::TRANSITION_TO_MC;

		} else if (_vtol_mode == vtol_mode::TRANSITION_TO_FW) {
			if (_dtc_enabled) {
				// Preserve current actuator commands through the abort blend.
				resetTransitionStates();
				_vtol_mode = vtol_mode::TRANSITION_TO_MC;
			} else {
				_vtol_mode = vtol_mode::MC_MODE;
				mc_weight = 1.0f;
				_pusher_throttle = 0.0f;
			}

		} else if (_vtol_mode == vtol_mode::TRANSITION_TO_MC) {
			// speed exit condition: use ground if valid, otherwise airspeed
			bool exit_backtransition_speed_condition = false;

			if (_local_pos->v_xy_valid) {
				const Dcmf R_to_body(Quatf(_v_att->q).inversed());
				const Vector3f vel = R_to_body * Vector3f(_local_pos->vx, _local_pos->vy, _local_pos->vz);
				exit_backtransition_speed_condition = vel(0) < _param_mpc_xy_cruise.get();

			} else if (PX4_ISFINITE(_airspeed_validated->calibrated_airspeed_m_s)) {
				exit_backtransition_speed_condition = _airspeed_validated->calibrated_airspeed_m_s < _param_mpc_xy_cruise.get();
			}

			const bool exit_backtransition_time_condition = _time_since_trans_start > _param_vt_b_trans_dur.get();

			if (can_transition_on_ground() ||
			    ((_dtc_safety.action() != vtol_dtc::Action::Freeze && _dtc_safety.action() != vtol_dtc::Action::Critical) &&
			     (exit_backtransition_speed_condition || exit_backtransition_time_condition))) {
				_vtol_mode = vtol_mode::MC_MODE;
			}
		}

	} else {
		// the transition to fw mode switch is on
		if (_vtol_mode == vtol_mode::MC_MODE || _vtol_mode == vtol_mode::TRANSITION_TO_MC) {
			// start transition to fw mode
			/* NOTE: The failsafe transition to fixed-wing was removed because it can result in an
			 * unsafe flying state. */
			resetTransitionStates();
			_vtol_mode = vtol_mode::TRANSITION_TO_FW;

		} else if (_vtol_mode == vtol_mode::FW_MODE) {
			// in fw mode
			_vtol_mode = vtol_mode::FW_MODE;
			mc_weight = 0.0f;

		} else if (_vtol_mode == vtol_mode::TRANSITION_TO_FW) {

			if (isFrontTransitionCompleted() &&
			    _dtc_safety.action() != vtol_dtc::Action::Freeze && _dtc_safety.action() != vtol_dtc::Action::Critical) {
				_vtol_mode = vtol_mode::FW_MODE;

				// don't set pusher throttle here as it's being ramped up elsewhere
				_trans_finished_ts = hrt_absolute_time();
			}
		}
	}

	_mc_roll_weight = mc_weight;
	_mc_pitch_weight = mc_weight;
	_mc_yaw_weight = mc_weight;
	_mc_throttle_weight = mc_weight;

	// map specific control phases to simple control modes
	switch (_vtol_mode) {
	case vtol_mode::MC_MODE:
		_common_vtol_mode = mode::ROTARY_WING;
		break;

	case vtol_mode::FW_MODE:
		_common_vtol_mode = mode::FIXED_WING;
		break;

	case vtol_mode::TRANSITION_TO_FW:
		_common_vtol_mode = mode::TRANSITION_TO_FW;
		break;

	case vtol_mode::TRANSITION_TO_MC:
		_common_vtol_mode = mode::TRANSITION_TO_MC;
		break;
	}
}

void Standard::update_transition_state()
{
	const hrt_abstime now = hrt_absolute_time();
	float mc_weight = 1.0f;

	VtolType::update_transition_state();

	// we get attitude setpoint from a multirotor flighttask if climbrate is controlled.
	// in any other case the fixed wing attitude controller publishes attitude setpoint from manual stick input.
	if (_v_control_mode->flag_control_climb_rate_enabled) {
		const bool mc_roll_in_front = _dtc_surfaceless && _vtol_mode == vtol_mode::TRANSITION_TO_FW;

		if (_mc_virtual_att_sp->timestamp < (now - 1_s) ||
		    (!mc_roll_in_front && _fw_virtual_att_sp->timestamp < (now - 1_s))) {
			return;
		}

		memcpy(_v_att_sp, _mc_virtual_att_sp, sizeof(vehicle_attitude_setpoint_s));

		if (!mc_roll_in_front) {
			_v_att_sp->roll_body = _fw_virtual_att_sp->roll_body;
		}

	} else {
		// we need a recent incoming (fw virtual) attitude setpoint, otherwise return (means the previous setpoint stays active)
		if (_fw_virtual_att_sp->timestamp < (now - 1_s)) {
			return;
		}

		memcpy(_v_att_sp, _fw_virtual_att_sp, sizeof(vehicle_attitude_setpoint_s));
		_v_att_sp->thrust_body[2] = -_fw_virtual_att_sp->thrust_body[0];
	}

	if (_vtol_mode == vtol_mode::TRANSITION_TO_FW) {
		if (_param_vt_psher_slew.get() <= FLT_EPSILON) {
			// just set the final target throttle value
			_pusher_throttle = _param_vt_f_trans_thr.get();

		} else {
			// ramp up throttle to the target throttle value
			const float dt = math::min((now - _last_time_pusher_transition_update) / 1e6f, 0.05f);
			_pusher_throttle = math::min(_pusher_throttle +
						     _param_vt_psher_slew.get() * dt, _param_vt_f_trans_thr.get());

			_last_time_pusher_transition_update = now;
		}

		_airspeed_trans_blend_margin = getTransitionAirspeed() - getBlendAirspeed();

		// do blending of mc and fw controls if a blending airspeed has been provided and the minimum transition time has passed
		if (_airspeed_trans_blend_margin > 0.0f &&
		    PX4_ISFINITE(_airspeed_validated->calibrated_airspeed_m_s) &&
		    _airspeed_validated->calibrated_airspeed_m_s > 0.0f &&
		    _airspeed_validated->calibrated_airspeed_m_s >= getBlendAirspeed() &&
		    _time_since_trans_start > getMinimumFrontTransitionTime()) {

			mc_weight = 1.0f - fabsf(_airspeed_validated->calibrated_airspeed_m_s - getBlendAirspeed()) /
				    _airspeed_trans_blend_margin;
			// time based blending when no airspeed sensor is set

		} else if (!_param_fw_use_airspd.get() || !PX4_ISFINITE(_airspeed_validated->calibrated_airspeed_m_s)) {
			mc_weight = 1.0f - _time_since_trans_start / getMinimumFrontTransitionTime();
			mc_weight = math::constrain(2.0f * mc_weight, 0.0f, 1.0f);

		}

		// ramp up FW_PSP_OFF
		_v_att_sp->pitch_body = math::radians(_param_fw_psp_off.get()) * (1.0f - mc_weight);

		_v_att_sp->thrust_body[0] = _pusher_throttle;

		const Quatf q_sp(Eulerf(_v_att_sp->roll_body, _v_att_sp->pitch_body, _v_att_sp->yaw_body));
		q_sp.copyTo(_v_att_sp->q_d);

	} else if (_vtol_mode == vtol_mode::TRANSITION_TO_MC) {

		if (_v_control_mode->flag_control_climb_rate_enabled) {
			// control backtransition deceleration using pitch.
			_v_att_sp->pitch_body = update_and_get_backtransition_pitch_sp();
		}

		const Quatf q_sp(Eulerf(_v_att_sp->roll_body, _v_att_sp->pitch_body, _v_att_sp->yaw_body));
		q_sp.copyTo(_v_att_sp->q_d);

		_pusher_throttle = 0.0f;

		// continually increase mc attitude control as we transition back to mc mode
		if (_param_vt_b_trans_ramp.get() > FLT_EPSILON) {
			mc_weight = _time_since_trans_start / _param_vt_b_trans_ramp.get();
		}
	}

	mc_weight = math::constrain(mc_weight, 0.0f, 1.0f);

	_mc_roll_weight = mc_weight;
	_mc_pitch_weight = mc_weight;
	_mc_yaw_weight = mc_weight;
	_mc_throttle_weight = mc_weight;
	apply_transition_safety();
}

void Standard::update_mc_state()
{
	VtolType::update_mc_state();

	if (_attc->is_psi_mc_only()) {
		const hrt_abstime now = hrt_absolute_time();
		const bool setpoint_fresh = _mc_virtual_att_sp->timestamp != 0
					    && now - _mc_virtual_att_sp->timestamp <= 200_ms;
		const bool attitude_fresh = _v_att->timestamp != 0 && now - _v_att->timestamp <= 200_ms;
		const bool attitude_valid = PX4_ISFINITE(_v_att->q[0]) && PX4_ISFINITE(_v_att->q[1])
					    && PX4_ISFINITE(_v_att->q[2]) && PX4_ISFINITE(_v_att->q[3]);
		const bool setpoint_valid = PX4_ISFINITE(_mc_virtual_att_sp->q_d[0])
					    && PX4_ISFINITE(_mc_virtual_att_sp->q_d[1])
					    && PX4_ISFINITE(_mc_virtual_att_sp->q_d[2])
					    && PX4_ISFINITE(_mc_virtual_att_sp->q_d[3]);
		const float raw_target = setpoint_fresh && attitude_fresh && attitude_valid && setpoint_valid
					 ? VtolType::pusher_assist() : 0.0f;
		update_psi_mc_assist(raw_target);

	} else {
		_psi_last_pusher_update = 0;
		_psi_stable_start = 0;
		_psi_pusher_rate = 0.0f;
		_psi_assist_seen = false;
		_pusher_throttle = VtolType::pusher_assist();
	}
	apply_transition_safety();
}

void Standard::update_psi_mc_assist(float raw_target)
{
	const hrt_abstime now = hrt_absolute_time();
	const float airspeed = _param_fw_use_airspd.get()
			       && _airspeed_validated->timestamp != 0
			       && _airspeed_validated->timestamp <= now
			       && now - _airspeed_validated->timestamp <= 1_s
			       ? _airspeed_validated->calibrated_airspeed_m_s : NAN;
	const bool airspeed_valid = PX4_ISFINITE(airspeed) && airspeed >= 0.0f;
	const bool airspeed_limit_enabled = _param_vt_psi_arsp_max.get() > FLT_EPSILON;
	const bool airspeed_limit = airspeed_limit_enabled && airspeed_valid
				   && airspeed >= _param_vt_psi_arsp_max.get();
	const bool airspeed_missing = airspeed_limit_enabled && !airspeed_valid;
	const bool setpoint_stale = _mc_virtual_att_sp->timestamp == 0
				    || now - _mc_virtual_att_sp->timestamp > 200_ms
				    || !PX4_ISFINITE(_mc_virtual_att_sp->q_d[0])
				    || !PX4_ISFINITE(_mc_virtual_att_sp->q_d[1])
				    || !PX4_ISFINITE(_mc_virtual_att_sp->q_d[2])
				    || !PX4_ISFINITE(_mc_virtual_att_sp->q_d[3]);
	const bool attitude_stale = _v_att->timestamp == 0 || now - _v_att->timestamp > 200_ms
				    || !PX4_ISFINITE(_v_att->q[0]) || !PX4_ISFINITE(_v_att->q[1])
				    || !PX4_ISFINITE(_v_att->q[2]) || !PX4_ISFINITE(_v_att->q[3]);
	const bool landed = _land_detected->landed || _land_detected->ground_contact;
	const bool pusher_disabled = _param_vt_fwd_thrust_en.get() == DISABLE
				      || _param_vt_fwd_thrust_sc.get() < FLT_EPSILON
				      || !PX4_ISFINITE(raw_target);
	const bool control_inactive = !_v_control_mode->flag_control_climb_rate_enabled
				      || !_v_control_mode->flag_control_velocity_enabled;
	const bool failure = _vtol_vehicle_status->fixed_wing_system_failure;
	const bool armed = _v_control_mode->flag_armed;
	const float requested_pitch = !setpoint_stale ? Eulerf(Quatf(_mc_virtual_att_sp->q_d)).theta() : NAN;
	const bool braking = PX4_ISFINITE(requested_pitch) && requested_pitch > math::radians(1.0f);
	const bool inhibit = !armed || landed || failure || setpoint_stale || attitude_stale
			     || airspeed_limit || airspeed_missing || pusher_disabled || control_inactive;
	const float target = PX4_ISFINITE(raw_target) ? math::constrain(raw_target, 0.0f, 0.9f) : 0.0f;

	if (inhibit || braking || _psi_last_pusher_update == 0) {
		_pusher_throttle = 0.0f;
		_psi_pusher_rate = 0.0f;

	} else if (_psi_last_pusher_update != 0) {
		const float dt = math::constrain((now - _psi_last_pusher_update) * 1e-6f, 0.0001f, 0.05f);
		const float slew = math::max(_param_vt_psi_p_slew.get(), 0.1f);
		const float rate_limit = math::max(_param_vt_psi_p_jmax.get(), 0.1f);
		const float requested_rate = math::constrain((target - _pusher_throttle) / dt, -slew, slew);
		_psi_pusher_rate = math::constrain(requested_rate, _psi_pusher_rate - rate_limit * dt,
						  _psi_pusher_rate + rate_limit * dt);

		if ((target - _pusher_throttle) * _psi_pusher_rate < 0.0f) {
			_psi_pusher_rate = 0.0f;
		}

		const float next_throttle = _pusher_throttle + _psi_pusher_rate * dt;

		if ((target - _pusher_throttle) * (target - next_throttle) <= 0.0f) {
			_pusher_throttle = target;
			_psi_pusher_rate = 0.0f;

		} else {
			_pusher_throttle = math::constrain(next_throttle, 0.0f, 0.9f);
		}
	}

	_psi_last_pusher_update = now;

	if (_pusher_throttle > 0.02f) {
		_psi_assist_seen = true;
	}

	const bool velocity_valid = _local_pos->v_xy_valid && _local_pos_sp->timestamp != 0
				    && now - _local_pos_sp->timestamp <= 500_ms
				    && PX4_ISFINITE(_local_pos_sp->vx)
				    && PX4_ISFINITE(_local_pos_sp->vy);
	const float ground_speed = _local_pos->v_xy_valid ? hypotf(_local_pos->vx, _local_pos->vy) : NAN;
	const float velocity_error = velocity_valid
				     ? hypotf(_local_pos_sp->vx - _local_pos->vx, _local_pos_sp->vy - _local_pos->vy) : NAN;
	const float vertical_velocity = _local_pos->v_z_valid ? _local_pos->vz : NAN;
	const float commanded_pitch = !setpoint_stale ? Eulerf(Quatf(_v_att_sp->q_d)).theta() : NAN;
	const float actual_pitch = !attitude_stale ? Eulerf(Quatf(_v_att->q)).theta() : NAN;
	const bool stable = !inhibit && target > 0.02f && velocity_valid
			    && velocity_error <= _param_vt_psi_verr.get()
			    && PX4_ISFINITE(actual_pitch)
			    && fabsf(actual_pitch) <= math::radians(_param_vt_psi_pitch.get())
			    && PX4_ISFINITE(vertical_velocity)
			    && fabsf(vertical_velocity) <= _param_vt_psi_vz_max.get()
			    && fabsf(target - _pusher_throttle) < 0.05f;

	if (stable) {
		if (_psi_stable_start == 0) {
			_psi_stable_start = now;
		}

	} else {
		_psi_stable_start = 0;
	}

	const float stable_time = _psi_stable_start == 0 ? 0.0f : (now - _psi_stable_start) * 1e-6f;
	const bool stable_ready = _param_vt_psi_st_tm.get() > FLT_EPSILON
				 && stable_time >= _param_vt_psi_st_tm.get();
	const bool landing = _attc->get_pos_sp_triplet()->current.valid
			     && _attc->get_pos_sp_triplet()->current.type == position_setpoint_s::SETPOINT_TYPE_LAND;

	_psi_status = {};
	_psi_status.timestamp = now;
	_psi_status.flags = (armed ? vtol_mc_assist_status_s::FLAG_ARMED : 0)
			    | (airspeed_valid ? vtol_mc_assist_status_s::FLAG_AIRSPEED_VALID : 0)
			    | (airspeed_limit ? vtol_mc_assist_status_s::FLAG_AIRSPEED_LIMIT : 0)
			    | (setpoint_stale ? vtol_mc_assist_status_s::FLAG_SETPOINT_STALE : 0)
			    | (attitude_stale ? vtol_mc_assist_status_s::FLAG_ATTITUDE_STALE : 0)
			    | (landed ? vtol_mc_assist_status_s::FLAG_LANDED : 0)
			    | (failure ? vtol_mc_assist_status_s::FLAG_PUSHER_FAILURE : 0)
			    | (stable_ready ? vtol_mc_assist_status_s::FLAG_STABLE : 0)
			    | (velocity_valid ? vtol_mc_assist_status_s::FLAG_VELOCITY_VALID : 0)
			    | (airspeed_missing ? vtol_mc_assist_status_s::FLAG_AIRSPEED_MISSING : 0)
			    | (pusher_disabled ? vtol_mc_assist_status_s::FLAG_PUSHER_DISABLED : 0)
			    | (control_inactive ? vtol_mc_assist_status_s::FLAG_CONTROL_INACTIVE : 0);
	_psi_status.requested_pitch = requested_pitch;
	_psi_status.commanded_pitch = commanded_pitch;
	_psi_status.pusher_target = target;
	_psi_status.pusher_throttle = _pusher_throttle;
	_psi_status.pusher_rate = _psi_pusher_rate;
	_psi_status.airspeed = airspeed_valid ? airspeed : NAN;
	_psi_status.ground_speed = ground_speed;
	_psi_status.velocity_error = velocity_error;
	_psi_status.vertical_velocity = vertical_velocity;
	_psi_status.stable_time = stable_time;

	if (inhibit && armed && !landed) {
		_psi_status.phase = vtol_mc_assist_status_s::PHASE_INHIBITED;

	} else if (landing) {
		_psi_status.phase = vtol_mc_assist_status_s::PHASE_DESCENT;

	} else if (_psi_assist_seen && target <= 0.02f
		   && PX4_ISFINITE(ground_speed) && ground_speed > 0.5f) {
		_psi_status.phase = vtol_mc_assist_status_s::PHASE_RETURN;

	} else if (target > 0.02f || _pusher_throttle > 0.02f) {
		_psi_status.phase = stable_ready ? vtol_mc_assist_status_s::PHASE_ASSIST
					    : vtol_mc_assist_status_s::PHASE_ACCEL;

	} else {
		_psi_status.phase = vtol_mc_assist_status_s::PHASE_HOVER;
		_psi_assist_seen = false;
	}

	_psi_status_pub.publish(_psi_status);
}

void Standard::update_fw_state()
{
	VtolType::update_fw_state();
	apply_transition_safety();
}

/**
 * Prepare message to actuators with data from mc and fw attitude controllers. An mc attitude weighting will determine
 * what proportion of control should be applied to each of the control groups (mc and fw).
 */
void Standard::fill_actuator_outputs()
{
	if (_vtol_mode == vtol_mode::MC_MODE && _attc->is_psi_mc_only()) {
		const hrt_abstime now = hrt_absolute_time();
		const bool setpoint_stale = _mc_virtual_att_sp->timestamp == 0
					    || now - _mc_virtual_att_sp->timestamp > 200_ms;
		const bool attitude_stale = _v_att->timestamp == 0 || now - _v_att->timestamp > 200_ms;

		if (setpoint_stale || attitude_stale) {
			_pusher_throttle = 0.0f;
			_psi_pusher_rate = 0.0f;
			_psi_stable_start = 0;
			_psi_status.timestamp = now;
			_psi_status.phase = vtol_mc_assist_status_s::PHASE_INHIBITED;
			_psi_status.flags |= setpoint_stale ? vtol_mc_assist_status_s::FLAG_SETPOINT_STALE : 0;
			_psi_status.flags |= attitude_stale ? vtol_mc_assist_status_s::FLAG_ATTITUDE_STALE : 0;
			_psi_status.pusher_throttle = 0.0f;
			_psi_status.pusher_rate = 0.0f;
			_psi_status.stable_time = 0.0f;
			_psi_status_pub.publish(_psi_status);
		}
	}

	_torque_setpoint_0->timestamp = hrt_absolute_time();
	_torque_setpoint_0->timestamp_sample = _vehicle_torque_setpoint_virtual_mc->timestamp_sample;
	_torque_setpoint_0->xyz[0] = 0.f;
	_torque_setpoint_0->xyz[1] = 0.f;
	_torque_setpoint_0->xyz[2] = 0.f;

	_torque_setpoint_1->timestamp = hrt_absolute_time();
	_torque_setpoint_1->timestamp_sample = _vehicle_torque_setpoint_virtual_fw->timestamp_sample;
	_torque_setpoint_1->xyz[0] = 0.f;
	_torque_setpoint_1->xyz[1] = 0.f;
	_torque_setpoint_1->xyz[2] = 0.f;

	_thrust_setpoint_0->timestamp = hrt_absolute_time();
	_thrust_setpoint_0->timestamp_sample = _vehicle_thrust_setpoint_virtual_mc->timestamp_sample;
	_thrust_setpoint_0->xyz[0] = 0.f;
	_thrust_setpoint_0->xyz[1] = 0.f;
	_thrust_setpoint_0->xyz[2] = 0.f;

	_thrust_setpoint_1->timestamp = hrt_absolute_time();
	_thrust_setpoint_1->timestamp_sample = _vehicle_thrust_setpoint_virtual_fw->timestamp_sample;
	_thrust_setpoint_1->xyz[0] = 0.f;
	_thrust_setpoint_1->xyz[1] = 0.f;
	_thrust_setpoint_1->xyz[2] = 0.f;

	switch (_vtol_mode) {
	case vtol_mode::MC_MODE:

		// MC actuators:
		_torque_setpoint_0->xyz[0] = _vehicle_torque_setpoint_virtual_mc->xyz[0];
		_torque_setpoint_0->xyz[1] = _vehicle_torque_setpoint_virtual_mc->xyz[1];
		_torque_setpoint_0->xyz[2] = _vehicle_torque_setpoint_virtual_mc->xyz[2];
		_thrust_setpoint_0->xyz[2] = _vehicle_thrust_setpoint_virtual_mc->xyz[2];

		// FW actuators:
		if (!_param_vt_elev_mc_lock.get()) {
			_torque_setpoint_1->xyz[0] = _vehicle_torque_setpoint_virtual_fw->xyz[0];
			_torque_setpoint_1->xyz[1] = _vehicle_torque_setpoint_virtual_fw->xyz[1];
		}

		_thrust_setpoint_0->xyz[0] = _pusher_throttle;
		break;

	case vtol_mode::TRANSITION_TO_FW:

	// FALLTHROUGH
	case vtol_mode::TRANSITION_TO_MC:
		// MC actuators:
		_torque_setpoint_0->xyz[0] = _vehicle_torque_setpoint_virtual_mc->xyz[0] * _mc_roll_weight;
		_torque_setpoint_0->xyz[1] = _vehicle_torque_setpoint_virtual_mc->xyz[1] * _mc_pitch_weight;
		_torque_setpoint_0->xyz[2] = _vehicle_torque_setpoint_virtual_mc->xyz[2] * _mc_yaw_weight;
		_thrust_setpoint_0->xyz[2] = _vehicle_thrust_setpoint_virtual_mc->xyz[2] * _mc_throttle_weight;

		// FW actuators
		_torque_setpoint_1->xyz[0] = _vehicle_torque_setpoint_virtual_fw->xyz[0] * (1.f - _mc_roll_weight);
		_torque_setpoint_1->xyz[1] = _vehicle_torque_setpoint_virtual_fw->xyz[1] * (1.f - _mc_pitch_weight);
		_torque_setpoint_1->xyz[2] = _vehicle_torque_setpoint_virtual_fw->xyz[2] * (1.f - _mc_yaw_weight);
		_thrust_setpoint_0->xyz[0] = _pusher_throttle;

		break;

	case vtol_mode::FW_MODE:

		// FW actuators
		_torque_setpoint_1->xyz[0] = _vehicle_torque_setpoint_virtual_fw->xyz[0];
		_torque_setpoint_1->xyz[1] = _vehicle_torque_setpoint_virtual_fw->xyz[1];
		_torque_setpoint_1->xyz[2] = _vehicle_torque_setpoint_virtual_fw->xyz[2];
		_thrust_setpoint_0->xyz[0] = _vehicle_thrust_setpoint_virtual_fw->xyz[0];
		break;
	}
	apply_safety_actuator_outputs();

	if (_vtol_mode == vtol_mode::MC_MODE && _attc->is_psi_mc_only()) {
		const uint32_t inhibit_flags = vtol_mc_assist_status_s::FLAG_SETPOINT_STALE
				| vtol_mc_assist_status_s::FLAG_ATTITUDE_STALE
				| vtol_mc_assist_status_s::FLAG_AIRSPEED_LIMIT
				| vtol_mc_assist_status_s::FLAG_AIRSPEED_MISSING
				| vtol_mc_assist_status_s::FLAG_PUSHER_DISABLED
				| vtol_mc_assist_status_s::FLAG_CONTROL_INACTIVE
				| vtol_mc_assist_status_s::FLAG_PUSHER_FAILURE;
		const bool braking = PX4_ISFINITE(_psi_status.requested_pitch)
				     && _psi_status.requested_pitch > math::radians(1.0f);

		if (!_v_control_mode->flag_armed || _land_detected->landed || _land_detected->ground_contact
		    || (_psi_status.flags & inhibit_flags) != 0 || braking) {
			_thrust_setpoint_0->xyz[0] = 0.f;
			_pusher_throttle = 0.f;
			_psi_pusher_rate = 0.f;
		}
	}
}

void
Standard::waiting_on_tecs()
{
	// keep thrust from transition
	_v_att_sp->thrust_body[0] = _pusher_throttle;
};

void Standard::blendThrottleAfterFrontTransition(float scale)
{
	const float tecs_throttle = _v_att_sp->thrust_body[0];
	_v_att_sp->thrust_body[0] = scale * tecs_throttle + (1.0f - scale) * _pusher_throttle;
}


float Standard::dtc_param(const char *name, float fallback)
{
	const param_t handle = param_find(name);
	float value = fallback;
	if (handle != PARAM_INVALID) { param_get(handle, &value); }
	return PX4_ISFINITE(value) ? value : fallback;
}

bool Standard::dtc_enabled(const char *name)
{
	const param_t handle = param_find(name);
	int32_t value = 0;
	if (handle != PARAM_INVALID) { param_get(handle, &value); }
	return value == 1;
}

void Standard::update_transition_safety()
{
	_dtc_enabled = dtc_enabled("VT_DTC_EN");
	_dtc_surfaceless = _dtc_enabled && dtc_enabled("VT_DTC_SF_EN");
	_dtc_safety.config.g_limit = math::constrain(dtc_param("VT_DTC_G_LIM", 0.3f), 0.05f, 0.3f);
	_dtc_safety.config.g_abort = math::constrain(dtc_param("VT_DTC_G_ABT", 0.4f), _dtc_safety.config.g_limit + 0.02f, 0.4f);
	_dtc_safety.config.output_rate = math::constrain(dtc_param("VT_DTC_SLEW", 0.3f), 0.01f, 1.f);
	_dtc_safety.config.output_jerk = math::constrain(dtc_param("VT_DTC_JERK", 0.6f), 0.01f, 2.f);
	_dtc_safety.config.freeze_time = math::constrain(dtc_param("VT_DTC_FREEZE", 0.5f), 0.1f, 1.f);
	_dtc_collective_floor = math::constrain(dtc_param("VT_DTC_CMIN", 0.15f), 0.05f, 0.8f);
	_dtc_gyro_sub.update(&_dtc_gyro);
	_dtc_accel_sub.update(&_dtc_accel);
	_dtc_allocator_sub.update(&_dtc_allocator);
	_dtc_battery_sub.update(&_dtc_battery);
	_dtc_esc_sub.update(&_dtc_esc);
	debug_array_s decision{};
	const bool decision_updated = _dtc_decision_sub.update(&decision);
	// A fresh uORB publication can arrive during the subscription reads.
	const hrt_abstime now = hrt_absolute_time();
	const float dt = _dtc_last_update > 0 ? math::constrain((now - _dtc_last_update) * 1e-6f, 0.001f, 0.05f) : 0.01f;
	_dtc_last_update = now;

	if (decision_updated && decision.id == 38100 &&
	    strncmp(decision.name, "VT_DTC_IN", 9) == 0) {
		bool valid = true;
		for (int i = 0; i < 15; ++i) { valid &= PX4_ISFINITE(decision.data[i]); }
		valid &= fabsf(decision.data[0] - 1.f) < FLT_EPSILON && decision.data[1] >= 0.f && decision.data[1] <= 5.f;
		valid &= fabsf(floorf(decision.data[1]) - decision.data[1]) < FLT_EPSILON;
		valid &= decision.data[2] > _dtc_sequence && decision.data[2] < 8000000.f &&
			 decision.timestamp > 0 && decision.timestamp <= now && now - decision.timestamp < 350_ms;
		const int flag_indices[] = {7, 8, 10, 13};
		for (int i : flag_indices) {
			valid &= fabsf(decision.data[i]) < FLT_EPSILON || fabsf(decision.data[i] - 1.f) < FLT_EPSILON;
		}
		valid &= decision.data[9] >= 0.f && decision.data[9] <= 1.f;
		valid &= decision.data[11] >= 0.f && decision.data[11] <= 1.f;
		valid &= fabsf(decision.data[12]) <= 0.35f;
		if (valid) { _dtc_decision = decision; _dtc_sequence = decision.data[2]; }
	}
	const bool decision_fresh = _dtc_decision.timestamp > 0 &&
				    _dtc_decision.timestamp <= now && now - _dtc_decision.timestamp < 500_ms;
	const bool sensor_fresh = _v_att->timestamp > 0 && _dtc_accel.timestamp > 0 && _dtc_gyro.timestamp > 0 &&
				 _v_att->timestamp <= now && _dtc_accel.timestamp <= now && _dtc_gyro.timestamp <= now &&
				 llabs(static_cast<int64_t>(_v_att->timestamp_sample) - static_cast<int64_t>(_dtc_accel.timestamp_sample)) <= 100000 &&
				 now - _v_att->timestamp < 200_ms && now - _dtc_accel.timestamp < 200_ms &&
				 now - _dtc_gyro.timestamp < 200_ms && _local_pos->timestamp > 0 &&
				 now - _local_pos->timestamp < 500_ms && _local_pos->z_valid && _local_pos->v_xy_valid;
	_dtc_extra_g = NAN;
	if (sensor_fresh) {
		const Quatf q(_v_att->q);
		const Vector3f acceleration(_dtc_accel.xyz);
		if (PX4_ISFINITE(q.norm()) && q.norm() > 0.9f && q.norm() < 1.1f && acceleration.isAllFinite()) {
			const Vector3f gravity = Dcmf(q.normalized()).transpose() * Vector3f(0.f, 0.f, 9.80665f);
			_dtc_extra_g = (acceleration + gravity).norm() / 9.80665f;
		}
	}
	const bool allocator_fresh = _dtc_allocator.timestamp > 0 && now - _dtc_allocator.timestamp < 1_s;
	_dtc_allocator_healthy = allocator_fresh && _dtc_allocator.torque_setpoint_achieved &&
				 // Ground/disarmed outputs cannot track airborne thrust demand.
				 // Keep freshness, torque allocation, and motor-failure checks in every phase.
				 ((!_v_control_mode->flag_armed || _land_detected->landed)
				  || fabsf(_dtc_allocator.unallocated_thrust[2]) < 0.001f) &&
				 (_dtc_allocator.handled_motor_failure_mask & 15u) == 0;
	_dtc_power_healthy = _dtc_battery.timestamp > 0 && now - _dtc_battery.timestamp < 2_s &&
			     _dtc_battery.connected && !_dtc_battery.is_powering_off && _dtc_battery.faults == 0 &&
			     _dtc_battery.warning < battery_status_s::BATTERY_WARNING_CRITICAL;
	_dtc_esc_healthy = _dtc_esc.timestamp > 0 && now - _dtc_esc.timestamp < 1_s && _dtc_esc.esc_count >= 5;
	_dtc_pusher_failed = false;
	bool pusher_known = false;
	unsigned healthy_motors = 0;
	const bool rotor_demand = !_land_detected->landed && -_thrust_setpoint_0->xyz[2] > 0.2f;
	const bool pusher_demand = !_land_detected->landed && _thrust_setpoint_0->xyz[0] > 0.05f;
	if (!rotor_demand) { _dtc_rotor_demand_since = 0; }
	else if (_dtc_rotor_demand_since == 0) { _dtc_rotor_demand_since = now; }
	if (!pusher_demand) { _dtc_pusher_demand_since = 0; }
	else if (_dtc_pusher_demand_since == 0) { _dtc_pusher_demand_since = now; }
	const int32_t pusher_function = static_cast<int32_t>(dtc_param("VT_DTC_PSH_FN", 105.f));
	for (unsigned i = 0; i < _dtc_esc.esc_count && i < 8; ++i) {
		const auto &esc = _dtc_esc.esc[i];
		const bool known = esc.timestamp > 0 && now - esc.timestamp < 1_s &&
				   (_dtc_esc.esc_online_flags & (1u << i)) && esc.failures == 0;
		// Motor assignment must be verified for this airframe; unknown data is not healthy.
		const bool rotor_running = !_dtc_rotor_demand_since || now - _dtc_rotor_demand_since < 500_ms || esc.esc_rpm > 0;
		const bool pusher_running = !_dtc_pusher_demand_since || now - _dtc_pusher_demand_since < 500_ms || esc.esc_rpm > 0;
		if (esc.actuator_function >= 101 && esc.actuator_function <= 104 && known && rotor_running) {
			healthy_motors |= (1u << (esc.actuator_function - 101));
		}
		if (esc.actuator_function == pusher_function && _dtc_esc.timestamp > 0 && now - _dtc_esc.timestamp < 1_s) {
			pusher_known = true;
			_dtc_pusher_failed = !known || !pusher_running;
		}
	}
	_dtc_esc_healthy &= healthy_motors == 15u;
	_dtc_pusher_healthy = pusher_known && !_dtc_pusher_failed;
	const bool torque_fresh = _vehicle_torque_setpoint_virtual_mc->timestamp > 0 &&
				 hrt_elapsed_time(&_vehicle_torque_setpoint_virtual_mc->timestamp) < 200_ms;
	const bool local_mc_healthy = _dtc_allocator_healthy && _dtc_power_healthy && _dtc_esc_healthy && torque_fresh;
	const bool confirmed_slow_mc = _vtol_mode == vtol_mode::MC_MODE && _local_pos->v_xy_valid &&
				       Vector2f(_local_pos->vx, _local_pos->vy).norm() < 2.f;
	_dtc_mc_viable = local_mc_healthy && (confirmed_slow_mc || (decision_fresh && _dtc_decision.data[7] > 0.5f && _dtc_decision.data[13] > 0.5f));
	_dtc_fw_viable = local_mc_healthy && _dtc_pusher_healthy && _dtc_allocator.thrust_setpoint_achieved && decision_fresh &&
			 _dtc_decision.data[8] > 0.5f && _dtc_decision.data[13] > 0.5f;
	const bool active = _dtc_enabled && !_land_detected->landed &&
			    (_vtol_mode != vtol_mode::MC_MODE || _dtc_safety.recovering());
	const auto previous = _dtc_safety.action();
	vtol_dtc::Input input{};
	input.active = active;
	input.sensors_fresh = sensor_fresh;
	input.decision_fresh = decision_fresh;
	input.native_quadchute = _vtol_vehicle_status->fixed_wing_system_failure;
	input.mc_viable = _dtc_mc_viable;
	input.fw_viable = _dtc_fw_viable;
	input.pusher_failed = _dtc_pusher_failed;
	// Both modes require differential rotor torque on this surfaceless airframe.
	input.mc_propulsion_failed = _dtc_surfaceless && (!_dtc_esc_healthy || !_dtc_power_healthy || !torque_fresh);
	input.g = _dtc_extra_g;
	input.dt = dt;
	_dtc_active_g_limit = _dtc_safety.config.g_limit;
	_dtc_active_g_abort = _dtc_safety.config.g_abort;
#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
	if (active && _vtol_mode == vtol_mode::FW_MODE && !_dtc_safety.recovering()
	    && _v_control_mode->flag_control_offboard_enabled
	    && PX4_ISFINITE(_dtc_extra_g) && decision_fresh
	    && fabsf(_dtc_decision.data[3]) < FLT_EPSILON && _dtc_decision.data[13] > 0.5f) {
		const float warning = math::min(dtc_param("VT_DTC_FW_G_LIM", 0.f), 1.1f);
		const float abort = math::min(dtc_param("VT_DTC_FW_G_ABT", 0.f), 1.25f);
		const float measured_bank = fabsf(Eulerf(Quatf(_v_att->q).normalized()).phi());
		const float commanded_bank = fabsf(_v_att_sp->roll_body);
		const bool turning = measured_bank >= math::radians(10.f) || commanded_bank >= math::radians(10.f);

		if (turning && warning > _dtc_active_g_limit && abort > _dtc_active_g_abort && abort - warning >= 0.02f) {
			_dtc_active_g_limit = input.g_limit = warning;
			_dtc_active_g_abort = input.g_abort = abort;
		}
	}
#endif
	input.requested = decision_fresh ? static_cast<vtol_dtc::Action>(static_cast<int>(_dtc_decision.data[1])) : vtol_dtc::Action::Normal;
	_dtc_safety.update(input);
	if ((_dtc_safety.action() == vtol_dtc::Action::Freeze || _dtc_safety.action() == vtol_dtc::Action::Critical) &&
	    previous != vtol_dtc::Action::Freeze && previous != vtol_dtc::Action::Critical) {
		_dtc_frozen_weight = _mc_roll_weight;
		_dtc_frozen_throttle_weight = _mc_throttle_weight;
		_dtc_frozen_pitch = _v_att_sp->pitch_body;
		// Freeze the last applied thrust, after the slew/jerk filter.
		_dtc_frozen_pusher = math::constrain(_thrust_setpoint_0->xyz[0], 0.f, 1.f);
		_dtc_frozen_collective = math::constrain(-_thrust_setpoint_0->xyz[2], 0.f, 1.f);
		_dtc_lift.reset(_dtc_frozen_collective);
		_dtc_pusher.reset(_dtc_frozen_pusher);
	}
	if (_dtc_safety.action() == vtol_dtc::Action::CommitFw && _dtc_fw_viable) {
		_attc->request_safety_transition_to_fw();
	}
	if (_dtc_safety.recovering() && previous != _dtc_safety.action()) {
		_dtc_pusher.reset(math::constrain(_thrust_setpoint_0->xyz[0], 0.f, 1.f));
		_dtc_lift.reset(math::constrain(-_thrust_setpoint_0->xyz[2], 0.f, 1.f));
		_dtc_authority.reset(math::constrain(_mc_roll_weight, 0.f, 1.f));
		_dtc_output_initialized = true;
		_attc->request_safety_transition_to_mc();
	}
}

void Standard::apply_transition_safety()
{
	if (!_dtc_enabled || _vtol_vehicle_status->fixed_wing_system_failure) { return; }

	const hrt_abstime now = hrt_absolute_time();
	const float dt = _dtc_attitude_timestamp > 0 ?
			 math::constrain((now - _dtc_attitude_timestamp) * 1e-6f, 0.f, 0.1f) : 0.01f;
	_dtc_attitude_timestamp = now;

	if (_vtol_mode == vtol_mode::MC_MODE && !_dtc_safety.recovering()) {
		_dtc_pitch = _v_att_sp->pitch_body;
	}
	if (_dtc_surfaceless && _vtol_mode != vtol_mode::MC_MODE) {
		float pitch_target = _v_att_sp->pitch_body;

		if (_dtc_decision.timestamp > 0 && hrt_elapsed_time(&_dtc_decision.timestamp) < 500_ms &&
		    _dtc_decision.data[13] > 0.5f && _dtc_decision.data[10] > 0.5f) {
			// Execute the same first feedback target used by the witness search.
			pitch_target = _dtc_decision.data[12];
			_v_att_sp->thrust_body[0] = _dtc_decision.data[11];
		}

		// Apply slew at the attitude-update cadence, including the native-controller handoff.
		if (PX4_ISFINITE(pitch_target)) {
			_dtc_pitch += math::constrain(pitch_target - _dtc_pitch, -0.1f * dt, 0.1f * dt);
			_v_att_sp->pitch_body = _dtc_pitch;
			const Quatf q_sp(Eulerf(_v_att_sp->roll_body, _dtc_pitch, _v_att_sp->yaw_body));
			q_sp.copyTo(_v_att_sp->q_d);
		}
	}
	const auto action = _dtc_safety.action();
	if (action == vtol_dtc::Action::Freeze || action == vtol_dtc::Action::Critical) {
		_mc_roll_weight = _mc_pitch_weight = _mc_yaw_weight = _dtc_frozen_weight;
		_mc_throttle_weight = _dtc_frozen_throttle_weight;
		_pusher_throttle = _dtc_frozen_pusher;
		_v_att_sp->pitch_body = _dtc_frozen_pitch;
		_dtc_pitch = _dtc_frozen_pitch;
		const Quatf q_sp(Eulerf(_v_att_sp->roll_body, _v_att_sp->pitch_body, _v_att_sp->yaw_body));
		q_sp.copyTo(_v_att_sp->q_d);
		_v_att_sp->thrust_body[0] = _pusher_throttle;
		_last_time_pusher_transition_update = hrt_absolute_time();
	} else if (_dtc_safety.recovering()) {
		const float rate = _dtc_safety.config.output_rate;
		const float jerk = _dtc_safety.config.output_jerk;
		const float weight_rate = action == vtol_dtc::Action::HardMc ? 2.f : _dtc_safety.config.weight_rate;
		const float weight = _dtc_authority.update(1.f, dt, weight_rate, 4.f);
		_mc_roll_weight = _mc_pitch_weight = _mc_yaw_weight = weight;
		// Controller's vertical demand remains authoritative; never command rotor 100%.
		_mc_throttle_weight = math::max(_mc_throttle_weight, weight);
		_pusher_throttle = _dtc_pusher_failed ? 0.f : _dtc_pusher.update(0.f, dt, rate, jerk);
		if (_dtc_decision.timestamp > 0 && hrt_elapsed_time(&_dtc_decision.timestamp) < 500_ms) {
			_v_att_sp->pitch_body = _dtc_pitch;
		}
		const Quatf q_sp(Eulerf(_v_att_sp->roll_body, _v_att_sp->pitch_body, _v_att_sp->yaw_body));
		q_sp.copyTo(_v_att_sp->q_d);
		_v_att_sp->thrust_body[0] = _pusher_throttle;
	}
}

void Standard::apply_safety_actuator_outputs()
{
	if (!_dtc_enabled || _vtol_vehicle_status->fixed_wing_system_failure) {
		publish_transition_safety_status();
		return;
	}
	const hrt_abstime now = hrt_absolute_time();
	const float dt = _dtc_output_timestamp > 0 ? math::constrain((now - _dtc_output_timestamp) * 1e-6f, 0.001f, 0.05f) : 0.01f;
	_dtc_output_timestamp = now;
	if (_vtol_mode == vtol_mode::MC_MODE && !_dtc_safety.recovering()) {
		_dtc_lift.reset(math::constrain(-_thrust_setpoint_0->xyz[2], 0.f, 1.f));
		_dtc_pusher.reset(math::constrain(_thrust_setpoint_0->xyz[0], 0.f, 1.f));
		_dtc_output_initialized = true;
	}
	if (_dtc_surfaceless && _vtol_mode != vtol_mode::MC_MODE) {
		// FW attitude controller -> body rate targets -> MC rate controller -> lift motors.
		// Attitude authority is separate from collective lift share.
		for (int axis = 0; axis < 3; ++axis) {
			_torque_setpoint_0->xyz[axis] = _vehicle_torque_setpoint_virtual_mc->xyz[axis];
			_torque_setpoint_1->xyz[axis] = 0.f;
		}
		const bool model_fresh = _dtc_decision.timestamp > 0 && now - _dtc_decision.timestamp < 500_ms && _dtc_decision.data[13] > 0.5f;
		if (model_fresh) {
			const float collective = math::constrain(_dtc_decision.data[9], _dtc_collective_floor, 1.f);
			_thrust_setpoint_0->xyz[2] = -collective;
			if (_dtc_decision.data[10] > 0.5f) { _thrust_setpoint_0->xyz[0] = _dtc_decision.data[11]; }
		}
		_thrust_setpoint_0->xyz[2] = math::min(_thrust_setpoint_0->xyz[2], -_dtc_collective_floor);
	}
	const auto action = _dtc_safety.action();
	if (action == vtol_dtc::Action::Freeze || action == vtol_dtc::Action::Critical) {
		_thrust_setpoint_0->xyz[0] = _dtc_frozen_pusher;
		_thrust_setpoint_0->xyz[2] = -_dtc_frozen_collective;
	}
	if (!_dtc_output_initialized) {
		_dtc_lift.reset(math::constrain(-_thrust_setpoint_0->xyz[2], 0.f, 1.f));
		_dtc_pusher.reset(math::constrain(_thrust_setpoint_0->xyz[0], 0.f, 1.f));
		_dtc_output_initialized = true;
	}
	if ((_vtol_mode != vtol_mode::MC_MODE || _dtc_safety.recovering()) &&
	    action != vtol_dtc::Action::Freeze && action != vtol_dtc::Action::Critical) {
		const float collective = _dtc_lift.update(math::constrain(-_thrust_setpoint_0->xyz[2], 0.f, 1.f),dt,
						       _dtc_safety.config.output_rate,_dtc_safety.config.output_jerk);
		_thrust_setpoint_0->xyz[2] = -collective;
		if (!_dtc_safety.recovering()) {
			_thrust_setpoint_0->xyz[0] = _dtc_pusher_failed ? 0.f : _dtc_pusher.update(
				math::constrain(_thrust_setpoint_0->xyz[0],0.f,1.f),dt,
				_dtc_safety.config.output_rate,_dtc_safety.config.output_jerk);
		}
	}
	if (_dtc_safety.recovering() && _vtol_mode == vtol_mode::MC_MODE &&
	    Vector2f(_local_pos->vx,_local_pos->vy).norm() < 2.f && _dtc_authority.value() > 0.99f &&
	    _dtc_pusher.value() < 0.01f) {
		_dtc_safety.reset();
	}
	if (_dtc_pusher_failed) {
		// A faulty pusher is the exception to continuous ramp-down.
		_thrust_setpoint_0->xyz[0] = 0.f;
		_pusher_throttle = 0.f;
		_dtc_pusher.reset(0.f);
	}
	publish_transition_safety_status();
}

void Standard::publish_transition_safety_status()
{
	const hrt_abstime now = hrt_absolute_time();
	if (now - _dtc_last_status > 100_ms) {
		debug_array_s status{};
		status.timestamp = now;
		status.id = 38101;
		memcpy(status.name,"VT_DTC_OU",9);
		status.data[0] = 1.f;
		status.data[1] = static_cast<float>(_dtc_safety.action());
		status.data[2] = _mc_roll_weight;
		status.data[3] = _mc_throttle_weight;
		status.data[4] = _thrust_setpoint_0->xyz[0];
		status.data[5] = -_thrust_setpoint_0->xyz[2];
		status.data[6] = PX4_ISFINITE(_dtc_extra_g) ? _dtc_extra_g : -1.f;
		status.data[7] = static_cast<float>(_dtc_safety.reason());
		status.data[8] = _dtc_enabled ? 1.f : 0.f;
		status.data[9] = _dtc_surfaceless ? 1.f : 0.f;
		status.data[10] = _dtc_sequence;
		status.data[11] = static_cast<float>(_common_vtol_mode);
		status.data[12] = hrt_elapsed_time(&_vehicle_torque_setpoint_virtual_mc->timestamp) < 200_ms ? 1.f : 0.f;
		status.data[13] = _dtc_power_healthy ? 1.f : 0.f;
		status.data[14] = _dtc_allocator_healthy ? 1.f : 0.f;
		status.data[15] = static_cast<float>(_dtc_allocator.handled_motor_failure_mask);
		status.data[16] = _dtc_esc_healthy ? 1.f : 0.f;
		status.data[17] = dtc_param("MPC_THR_HOVER",0.5f);
		status.data[18] = _v_att_sp->pitch_body;
		status.data[19] = _dtc_lift.rate();
		status.data[20] = _dtc_pusher.rate();
		status.data[21] = _dtc_pusher_healthy ? 1.f : 0.f;
		status.data[22] = _dtc_safety.config.output_rate;
		status.data[23] = _dtc_safety.config.output_jerk;
		status.data[24] = _dtc_collective_floor;
		status.data[25] = _dtc_safety.config.freeze_time;
		status.data[26] = _dtc_safety.config.g_limit;
		status.data[27] = _dtc_safety.config.g_abort;
		status.data[28] = 0.1f;
		status.data[29] = _dtc_active_g_limit;
		status.data[30] = _dtc_active_g_abort;
		status.data[31] = _dtc_decision.data[3];
		_dtc_status_pub.publish(status);
		_dtc_last_status = now;
	}
}
