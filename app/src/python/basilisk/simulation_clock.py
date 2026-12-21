
import time


class SimulationClock:
    def __init__(self, time_scale: float = 1.0):
        self.epoch = None

        self.running = False
        self.time_scale = time_scale

        self.last_wall_time = None

        # Desired simulation time, in nanoseconds.
        # This is a pacing target, NOT the actual Basilisk time.
        self.target_time_ns = 0

        # Preserve fractional nanoseconds between updates.
        self._fractional_ns = 0.0

    def Start(self) -> bool:
        if self.epoch is None:
            return False

        if self.running:
            return True

        self.last_wall_time = time.monotonic()
        self.running = True

        return True

    def Stop(self) -> int:
        # Account for the wall time elapsed immediately before stopping.
        target = self.UpdateTarget()

        self.running = False
        self.last_wall_time = None

        return target

    def Reset(self, epoch: float):
        self.epoch = epoch

        self.running = False
        self.last_wall_time = None

        self.target_time_ns = 0
        self._fractional_ns = 0.0

    def SetTimeScale(self, scale: float) -> int:
        if scale < 0.0:
            raise ValueError("Time scale cannot be negative.")

        # Accumulate elapsed time using the previous scale first.
        target = self.UpdateTarget()

        self.time_scale = scale

        return target

    def UpdateTarget(self) -> int:
        if not self.running:
            return self.target_time_ns

        now = time.monotonic()

        if self.last_wall_time is None:
            self.last_wall_time = now
            return self.target_time_ns

        delta_wall = now - self.last_wall_time
        self.last_wall_time = now

        delta_sim_ns = (
            delta_wall * self.time_scale * 1_000_000_000
        )

        total_ns = delta_sim_ns + self._fractional_ns
        whole_ns = int(total_ns)

        self._fractional_ns = total_ns - whole_ns
        self.target_time_ns += whole_ns

        return self.target_time_ns
