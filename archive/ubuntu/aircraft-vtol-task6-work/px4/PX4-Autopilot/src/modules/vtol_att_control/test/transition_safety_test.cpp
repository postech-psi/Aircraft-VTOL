#include "../transition_safety.h"
#include <cassert>
#include <cmath>
#include <iostream>
using namespace vtol_dtc;
int main() {
	TransitionSafety s;
	Input in;
	in.active = in.sensors_fresh = in.decision_fresh = in.mc_viable = in.fw_viable = true;
	assert(s.update(in) == Action::Normal);
	in.g = 0.31f; assert(s.update(in) == Action::Freeze);
	in.g = 0.2f;
	for (int i = 0; i < 21; ++i) { s.update(in); }
	assert(s.action() == Action::Normal);
	in.g = 0.31f;
	for (int i = 0; i < 51; ++i) { s.update(in); }
	assert(s.action() == Action::SoftMc);
	in.g = 0.f; assert(s.update(in) == Action::SoftMc);
	s.reset(); in.g = 0.401f; assert(s.update(in) == Action::HardMc);
	s.reset(); in.mc_viable = false; assert(s.update(in) == Action::Critical);
	s.reset(); in.g = 0.f; in.requested = Action::Freeze;
	for (int i = 0; i < 51; ++i) { s.update(in); }
	assert(s.action() == Action::CommitFw);
	s.reset(); in.fw_viable = false;
	for (int i = 0; i < 51; ++i) { s.update(in); }
	assert(s.action() == Action::Critical);
	s.reset(); in.native_quadchute = true; assert(s.update(in) == Action::HardMc);
	s.reset(); in.native_quadchute = false; in.mc_viable = true; in.decision_fresh = false;
	assert(s.update(in) == Action::HardMc);
	in.mc_propulsion_failed = true; assert(s.update(in) == Action::Critical);
	s.reset(); in.mc_propulsion_failed = false; in.decision_fresh = true; in.mc_viable = false;
	in.fw_viable = true; in.g = 0.31f; in.requested = Action::Freeze;
	for (int i = 0; i < 51; ++i) { s.update(in); }
	assert(s.action() == Action::Critical); // FW commit cannot continue above 0.3G.
	SmoothOutput output; output.reset(0.8f);
	float previous = output.value(), previous_rate = 0.f;
	for (int i = 0; i < 1000; ++i) {
		const float value = output.update(0.f, 0.01f, 0.3f, 0.6f);
		assert(std::abs(value - previous) <= 0.003001f);
		assert(std::abs(output.rate() - previous_rate) <= 0.006001f);
		assert(value >= 0.f && value <= 1.f);
		previous = value; previous_rate = output.rate();
	}
	assert(output.value() < 0.001f);
	const float before = output.value();
	assert(output.update(1.f, 1.f, 0.3f, 0.6f) == before);
	std::cout << "C++ freeze/recovery/health/stale/quadchute/output continuity scenarios passed\n";
}
