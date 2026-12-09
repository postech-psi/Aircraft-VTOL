#include "PwmThrustMap.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>

int main(int argc, char **argv)
{
	assert(argc == 2);
	std::ifstream input(argv[1]);
	assert(input.good());
	PwmThrustCurve::Knots mc{}, old_mc{}, frozen_pusher{}, reference_pusher{};

	for (int index = 0; index < PwmThrustCurve::knot_count; ++index) {
		input >> mc[index] >> old_mc[index] >> frozen_pusher[index];
		assert(input.good());
		reference_pusher[index] = 0.65f * old_mc[index];
		assert(std::memcmp(&reference_pusher[index], &frozen_pusher[index], sizeof(float)) == 0);
	}

	PwmThrustMap updated;
	assert(updated.configure(15, 5, mc, frozen_pusher));
	const auto *lift = updated.curveForMotor(0);
	const auto *pusher = updated.curveForMotor(4);
	assert(lift && pusher && lift != pusher);
	assert(lift == updated.curveForMotor(3));
	assert(updated.curveForMotor(5) == nullptr);
	PwmThrustCurve original_pusher;
	assert(original_pusher.configure(reference_pusher));

	for (int pwm = 1100; pwm <= 1900; ++pwm) {
		const int right_index = (pwm - 1100) / 50;
		const float left_n = right_index ? mc[right_index - 1] : 0.f;
		const float expected_n = right_index == 16 ? left_n :
					left_n + ((pwm - 1100) % 50) / 50.f * (mc[right_index] - left_n);
		assert(std::fabs(lift->thrustForPwm(pwm) - expected_n) < 1e-5f);
		assert(std::fabs(lift->pwmForThrust(expected_n) - pwm) < 0.001f);
		assert(pusher->thrustForPwm(pwm) == original_pusher.thrustForPwm(pwm));
	}

	for (int step = 0; step <= 100000; ++step) {
		const float control = step / 100000.f;
		assert(pusher->mapControl(control, 1100, 1900) == original_pusher.mapControl(control, 1100, 1900));
		assert(pusher->mapControl(control, 1150, 1800) == original_pusher.mapControl(control, 1150, 1800));
	}

	const float requested_before = pusher->mapControl(0.5f, 1100, 1900);
	mc[7] += 1.f;
	assert(updated.configure(15, 5, mc, frozen_pusher));
	assert(updated.curveForMotor(4)->mapControl(0.5f, 1100, 1900) == requested_before);
	assert(std::isnan(pusher->mapControl(NAN, 1100, 1900)));
	assert(std::isnan(pusher->mapControl(-0.1f, 1100, 1900)));
	assert(!updated.configure(15, 4, mc, frozen_pusher));
	std::puts("PASS: 801 PWM points, 200002 pusher commands, independent MC update, invalid inputs");
}
