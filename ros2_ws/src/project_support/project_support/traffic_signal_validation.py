"""Pure validation decisions and reversible CARLA signal overrides."""
import math
import time


class SignalOverride:
    """Save all lights: CARLA freeze semantics may affect a whole group/world."""
    def __init__(self, world, targets, red, green):
        self.world, self.targets = world, targets
        self.saved = [(a, a.get_state(), a.is_frozen())
                      for a in world.get_actors().filter('traffic.traffic_light*')]
        self.red, self.green = red, green
        self.started = False
        self.restore_errors = []

    def start(self):
        self.started = True
        try:
            for actor in self.targets.values():
                actor.freeze(True)
            self.targets['2413'].set_state(self.red)
            self.targets['2395'].set_state(self.green)
        except Exception:
            self.restore()
            raise

    def restore(self):
        if not self.started:
            return self.restore_errors
        errors = []
        # Capture affected objects before any unfreeze changes group flags.
        affected = [entry for entry in self.saved
                    if entry[0].id in {a.id for a in self.targets.values()}
                    or self._changed_freeze(entry)]
        for actor, state, _ in affected:
            try:
                actor.set_state(state)
            except Exception as error:
                errors.append(f'{actor.id} state: {error}')
        for actor, _, frozen in affected:
            try:
                actor.freeze(frozen)
            except Exception as error:
                errors.append(f'{actor.id} freeze: {error}')
        # is_frozen(), like get_state(), reads the last streamed CARLA frame.
        # Wait for restoration to become observable before comparing snapshots.
        if hasattr(self.world, 'wait_for_tick'):
            deadline = time.monotonic()+2.
            try:
                while any(actor.is_frozen() != frozen for actor, _, frozen in affected):
                    remaining = deadline-time.monotonic()
                    if remaining <= 0:
                        break
                    self.world.wait_for_tick(min(.5, remaining))
            except Exception as error:
                errors.append(f'restoration snapshot: {error}')
        for actor, _, frozen in affected:
            try:
                if actor.is_frozen() != frozen:
                    errors.append(f'{actor.id}: freeze restoration mismatch')
            except Exception as error:
                errors.append(f'{actor.id} verification: {error}')
        self.started = False
        self.restore_errors = errors
        return errors

    @staticmethod
    def _changed_freeze(entry):
        try:
            return entry[0].is_frozen() != entry[2]
        except Exception:
            return True


class Sequence:
    def __init__(self, stable_s=2.):
        self.phase = 'RED'
        self.stable_s = stable_s
        self.stopped_since = None
        self.events = {}
        self.minimum_remaining = math.inf
        self.overshoot = False

    def red_sample(self, t, remaining, speed, evidence):
        self.minimum_remaining = min(self.minimum_remaining, remaining)
        if remaining < 0:
            self.overshoot = True
            raise ValueError('RED stop-line crossing by front bumper')
        if evidence and 0 <= remaining <= 15 and speed < .15:
            if self.stopped_since is None:
                self.stopped_since = t
                self.events.update(stop_time=t, stop_speed_mps=speed,
                                   stop_line_remaining_m=remaining)
            if t-self.stopped_since >= self.stable_s:
                self.phase = 'GREEN'
                self.events.update(stable_stop_s=t-self.stopped_since, green_transition_time=t)
                return True
        else:
            self.stopped_since = None
        return False
