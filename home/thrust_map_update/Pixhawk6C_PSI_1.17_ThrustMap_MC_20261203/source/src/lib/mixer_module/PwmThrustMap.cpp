#include "PwmThrustMap.hpp"

#include <math.h>

bool PwmThrustCurve::configure(const Knots &knots)
{
	_valid = false;

	for (int index = 0; index < knot_count; ++index) {
		if (!isfinite(knots[index]) || knots[index] <= 0.f
		    || (index > 0 && knots[index] <= knots[index - 1])) {
			return false;
		}
	}

	for (int index = 0; index < knot_count; ++index) {
		_knots[index] = knots[index];
	}
	_valid = true;
	return true;
}

float PwmThrustCurve::thrustForPwm(float pwm) const
{
	if (!_valid || !isfinite(pwm) || pwm < idle_pwm || pwm > max_pwm) {
		return NAN;
	}

	if (pwm >= max_pwm) {
		return _knots[knot_count - 1];
	}

	// The unmeasured idle interval joins zero at the configured 1100 us minimum.
	if (pwm < min_pwm) {
		return _knots[0] * (pwm - idle_pwm) / (min_pwm - idle_pwm);
	}

	const float position = (pwm - min_pwm) / step_pwm;
	const int left = static_cast<int>(position);
	return _knots[left] + (position - left) * (_knots[left + 1] - _knots[left]);
}

float PwmThrustCurve::pwmForThrust(float thrust) const
{
	if (!_valid || !isfinite(thrust) || thrust < 0.f || thrust > _knots[knot_count - 1]) {
		return NAN;
	}

	float left_n = 0.f;
	int left_pwm = idle_pwm;

	for (int index = 0; index < knot_count; ++index) {
		if (thrust <= _knots[index]) {
			return left_pwm + step_pwm * (thrust - left_n) / (_knots[index] - left_n);
		}

		left_n = _knots[index];
		left_pwm += step_pwm;
	}

	return max_pwm;
}

bool PwmThrustCurve::supportsRange(int min, int max) const
{
	return _valid && min >= idle_pwm && max <= max_pwm && min < max
	       && thrustForPwm(min) < thrustForPwm(max);
}

float PwmThrustCurve::mapControl(float thrust, int min, int max) const
{
	if (!supportsRange(min, max) || !isfinite(thrust) || thrust < 0.f) {
		return NAN;
	}

	if (thrust <= 0.f) {
		return -1.f;
	}

	if (thrust >= 1.f) {
		return 1.f;
	}

	const float idle = thrustForPwm(min);
	const float full = thrustForPwm(max);
	const float target = fminf(full, idle + thrust * (full - idle));
	const float pwm = fmaxf(static_cast<float>(min), fminf(pwmForThrust(target), static_cast<float>(max)));
	return 2.f * (pwm - min) / (max - min) - 1.f;
}

bool PwmThrustMap::configure(uint32_t mc_mask, unsigned pusher_motor, const PwmThrustCurve::Knots &mc,
			     const PwmThrustCurve::Knots &pusher)
{
	_mc_mask = 0;
	unsigned num_mc = 0;

	for (unsigned index = 0; index < motor_count; ++index) {
		num_mc += (mc_mask >> index) & 1u;
	}

	if (num_mc != 4 || mc_mask >= (1u << motor_count) || pusher_motor == 0 || pusher_motor > motor_count
	    || (mc_mask & (1u << (pusher_motor - 1))) || !_mc.configure(mc) || !_pusher.configure(pusher)) {
		return false;
	}

	_mc_mask = mc_mask;
	_pusher_index = pusher_motor - 1;
	return true;
}

const PwmThrustCurve *PwmThrustMap::curveForMotor(unsigned motor_index) const
{
	if (!enabled() || motor_index >= motor_count) {
		return nullptr;
	}

	if (motor_index == _pusher_index) {
		return &_pusher;
	}

	return (_mc_mask & (1u << motor_index)) ? &_mc : nullptr;
}
