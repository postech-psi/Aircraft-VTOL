"""One bounded, nonblocking process for CPU-bound DTC witness searches."""
from concurrent.futures import ProcessPoolExecutor
import multiprocessing
import time

_engine = None

def search(model, state, require_validated, engine_type=None):
    from .dtc_reachability import DtcReachability
    engine_type = engine_type or DtcReachability
    started = time.monotonic()
    global _engine
    if type(_engine) is not engine_type or _engine.model != model:
        warmup(model, engine_type)
    result = _engine.classify(state, require_validated)
    return result, time.monotonic()-started

def warmup(model=None, engine_type=None):
    global _engine
    if model is not None:
        from .dtc_reachability import DtcReachability
        _engine = (engine_type or DtcReachability)(model)
        if model.aerodynamic_model == 'gazebo_advanced_lift_drag':
            _engine.model.advanced_pitch_table
    return True

class DtcAsyncSearch:
    def __init__(self, model=None, engine_type=None):
        self.pool = ProcessPoolExecutor(max_workers=1, mp_context=multiprocessing.get_context('spawn'))
        self.engine_type = engine_type
        self.warm = self.pool.submit(warmup, model, self.engine_type)
        self.pending = None

    def submit(self, model, state, validated, token, now):
        if self.pending is not None or not self.warm.done():
            return False
        self.warm.result()
        self.pending = (self.pool.submit(search, model, state, validated, self.engine_type), token, now, time.monotonic(), state)
        return True

    def poll(self, token, now, state):
        if self.pending is None:
            return None, 'DTC_COMPUTE_PENDING', None
        future, original_token, stamp, wall, original = self.pending
        if not future.done():
            return None, 'DTC_COMPUTE_PENDING', None
        self.pending = None
        try:
            result, duration = future.result()
        except Exception:
            return None, 'DTC_COMPUTE_FAILED', None
        if original_token != token or state is None or not 0 <= now-stamp <= .35 or time.monotonic()-wall > .35:
            return None, 'DTC_COMPUTE_RESULT_STALE', None
        if duration > .15:
            return None, 'DTC_COMPUTE_DEADLINE', None
        limits = {'true_airspeed_mps': .5, 'ground_speed_mps': .5, 'height_m': .5,
                  'vertical_speed_up_mps': .5, 'pitch_rad': .08,
                  'rotor_collective': .08, 'pusher_collective': .08,
                  'vertical_force_bias_n': 1.5, 'height_error_m': .5}
        if any(abs(getattr(state,k)-getattr(original,k)) > limit for k,limit in limits.items()) or state.remaining_m < original.remaining_m-3.:
            return None, 'DTC_COMPUTE_INPUT_CHANGED', None
        return result, '', stamp

    def close(self):
        self.pool.shutdown(wait=False, cancel_futures=True)
