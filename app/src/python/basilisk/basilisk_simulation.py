
from Basilisk.utilities import SimulationBaseClass


class BasiliskSimulation:
    def __init__(self, task_rate_ns: int = 10_000_000):
        self.task_rate_ns = task_rate_ns

        self.sim = None

        self.epoch = None
        self.initial_state = None

        self.initialized = False

    def Reset(self, epoch: float, initial_state: dict):
        """
        Construct a fresh Basilisk simulation from reset conditions.

        Epoch is retained as the UTC reference epoch.
        Basilisk's internal simulation time starts at zero.
        """

        self.epoch = epoch
        self.initial_state = initial_state

        # A reset creates a new simulation instance.
        self.sim = SimulationBaseClass.SimBaseClass()

        # Create a process and periodic task.
        dynamics_process = self.sim.CreateNewProcess(
            "dynamicsProcess"
        )

        dynamics_task = self.sim.CreateNewTask(
            "dynamicsTask",
            self.task_rate_ns,
        )

        dynamics_process.addTask(dynamics_task)

        # Future spacecraft and dynamics models will be added
        # to dynamics_task before initialization.

        self.sim.InitializeSimulation()

        self.initialized = True

        print("[Basilisk] Simulation initialized.")
        print(f"[Basilisk] UTC epoch: {self.epoch}")
        print(f"[Basilisk] Initial state: {self.initial_state}")

    def AdvanceTo(self, target_time_ns: int):
        """
        Advance Basilisk toward the requested simulation time.

        Basilisk remains the authority on actual simulation time.
        """

        if not self.initialized:
            return

        current_time_ns = self.GetSimulationTimeNs()

        if target_time_ns <= current_time_ns:
            return

        self.sim.ConfigureStopTime(target_time_ns)
        self.sim.ExecuteSimulation()

    def GetSimulationTimeNs(self) -> int:
        if not self.initialized:
            return 0

        return int(self.sim.TotalSim.CurrentNanos)

    def GetSimulationTime(self) -> float:
        return self.GetSimulationTimeNs() / 1_000_000_000.0
