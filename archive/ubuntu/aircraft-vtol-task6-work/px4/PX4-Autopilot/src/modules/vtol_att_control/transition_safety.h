// Standard lift+cruise safety supervisor. No tilt-wing numerical limits are reused.
// Reachability decisions come from a versioned, finite-horizon model in safety.py.
#pragma once
#include <cmath>
#include <cstdint>

namespace vtol_dtc {
enum class Action : uint8_t { Normal = 0, Freeze = 1, SoftMc = 2, HardMc = 3, CommitFw = 4, Critical = 5 };
enum class Reason : uint8_t { None = 0, GWarning, GAbort, Stale, FreezeTimeout, External, Propulsion, NativeQuadchute };
struct Config {
	float g_limit{0.3f}, g_abort{0.4f}, freeze_time{0.5f}, stable_time{0.2f};
	float output_rate{0.3f}, output_jerk{0.6f}, weight_rate{0.8f};
};
inline float clamp(float x, float lo, float hi) { return x < lo ? lo : x > hi ? hi : x; }
class SmoothOutput {
public:
	void reset(float value) { _value = value; _rate = 0.f; }
	float value() const { return _value; }
	float rate() const { return _rate; }
	float update(float target, float dt, float max_rate, float max_jerk) {
		if (!std::isfinite(target) || !std::isfinite(dt) || dt <= 0.f || dt > 0.1f) { return _value; }
		const float desired_rate = clamp((target - _value) / 0.5f, -max_rate, max_rate);
		_rate += clamp(desired_rate - _rate, -max_jerk * dt, max_jerk * dt);
		_value = clamp(_value + _rate * dt, 0.f, 1.f);
		return _value;
	}
private:
	float _value{0.f}, _rate{0.f};
};
struct Input {
	bool active{false}, sensors_fresh{false}, decision_fresh{false}, native_quadchute{false};
	bool mc_viable{false}, fw_viable{false}, pusher_failed{false}, mc_propulsion_failed{false};
	float g{0.f}, dt{0.01f};
	float g_limit{0.f}, g_abort{0.f};
	Action requested{Action::Normal};
};
class TransitionSafety {
public:
	Config config{};
	Action action() const { return _action; }
	Reason reason() const { return _reason; }
	bool recovering() const { return _action == Action::SoftMc || _action == Action::HardMc; }
	void reset() { _action = Action::Normal; _reason = Reason::None; _freeze_elapsed = _stable_elapsed = 0.f; }
	Action update(const Input &in) {
		if (!in.active) { reset(); return _action; }
		if (in.native_quadchute) { _action = Action::HardMc; _reason = Reason::NativeQuadchute; return _action; }
		if (in.mc_propulsion_failed) { _action = Action::Critical; _reason = Reason::Propulsion; return _action; }
		// Recovery/critical decisions latch until a confirmed MC+low-speed or disarm reset.
		if (recovering() && !in.mc_viable) { _action = Action::Critical; _reason = Reason::Propulsion; return _action; }
		if (recovering() || _action == Action::Critical) { return _action; }
		if (!in.sensors_fresh || !in.decision_fresh || !std::isfinite(in.g)) {
			_action = in.mc_viable ? Action::HardMc : Action::Critical; _reason = Reason::Stale; return _action;
		}
		const float g_limit = in.g_limit > 0.f ? in.g_limit : config.g_limit;
		const float g_abort = in.g_abort > 0.f ? in.g_abort : config.g_abort;
		if (in.g > g_abort || in.requested == Action::HardMc) {
			_action = in.mc_viable ? Action::HardMc : Action::Critical; _reason = Reason::GAbort; return _action;
		}
		if (in.pusher_failed || in.requested == Action::SoftMc) {
			_action = in.mc_viable ? Action::SoftMc : Action::Critical;
			_reason = in.pusher_failed ? Reason::Propulsion : Reason::External; return _action;
		}
		if (in.requested == Action::Critical) { _action = Action::Critical; _reason = Reason::External; return _action; }
		if (in.g > g_limit || in.requested == Action::Freeze) {
			if (_action != Action::Freeze) { _freeze_elapsed = 0.f; }
			_action = Action::Freeze; _stable_elapsed = 0.f; _reason = Reason::GWarning;
		}
		if (_action == Action::Freeze) {
			_freeze_elapsed += clamp(in.dt, 0.f, 0.1f);
			const bool stable = in.g < g_limit - 0.02f && in.requested != Action::Freeze;
			_stable_elapsed = stable ? _stable_elapsed + clamp(in.dt, 0.f, 0.1f) : 0.f;
			if (in.requested == Action::CommitFw && in.fw_viable && in.g <= g_limit) {
				_action = Action::CommitFw; _reason = Reason::External;
			} else if (_stable_elapsed >= config.stable_time) {
				_action = Action::Normal; _reason = Reason::None;
			} else if (_freeze_elapsed >= config.freeze_time) {
				// Unknown/unhealthy propulsion is never silently declared recoverable.
				_action = in.mc_viable ? Action::SoftMc : in.fw_viable && in.g <= g_limit ? Action::CommitFw : Action::Critical;
				_reason = Reason::FreezeTimeout;
			}
		} else if (in.requested == Action::CommitFw && in.fw_viable && in.g <= g_limit) {
			_action = Action::CommitFw; _reason = Reason::External;
		}
		return _action;
	}
private:
	Action _action{Action::Normal};
	Reason _reason{Reason::None};
	float _freeze_elapsed{0.f}, _stable_elapsed{0.f};
};
} // namespace vtol_dtc
