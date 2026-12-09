#pragma once

#include <stdint.h>

class PwmThrustCurve
{
public:
	static constexpr int knot_count = 16;
	static constexpr int min_pwm = 1150;
	static constexpr int step_pwm = 50;
	static constexpr int max_pwm = min_pwm + (knot_count - 1) * step_pwm;
	using Knots = float[knot_count];
	static constexpr int idle_pwm = 1100;

	bool configure(const Knots &knots);
	float thrustForPwm(float pwm) const;
	float pwmForThrust(float thrust) const;
	bool supportsRange(int min, int max) const;
	float mapControl(float thrust, int min, int max) const;

private:
	Knots _knots{};
	bool _valid{false};
};

class PwmThrustMap
{
public:
	static constexpr unsigned motor_count = 12;

	bool configure(uint32_t mc_mask, unsigned pusher_motor, const PwmThrustCurve::Knots &mc,
		       const PwmThrustCurve::Knots &pusher);
	const PwmThrustCurve *curveForMotor(unsigned motor_index) const;
	bool enabled() const { return _mc_mask != 0; }

private:
	PwmThrustCurve _mc;
	PwmThrustCurve _pusher;
	uint32_t _mc_mask{0};
	unsigned _pusher_index{motor_count};
};
