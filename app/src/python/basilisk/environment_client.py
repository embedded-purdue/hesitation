
import time
from datetime import datetime, timedelta, timezone

import zmq
from google.protobuf.message import DecodeError

from generated import messaging_pb2
from generated import environment_pb2

from simulation_clock import SimulationClock
from basilisk_simulation import BasiliskSimulation


class EnvironmentClient:
    def __init__(
        self,
        publish_endpoint: str,
        subscribe_endpoint: str,
    ):
        self.publish_endpoint = publish_endpoint
        self.subscribe_endpoint = subscribe_endpoint

        self.context = zmq.Context.instance()

        self.clock = SimulationClock(time_scale=1.0)
        self.simulation = BasiliskSimulation()

        self.initial_state = None
        self.run_type = None

        self.running = False

        self.message_id = 0

        self.command_handlers = {
            "environment.simulation_start": self.HandleStart,
            "environment.simulation_stop": self.HandleStop,
            "environment.simulation_reset": self.HandleReset,
        }

    def Run(self):
        subscriber = self.context.socket(zmq.SUB)
        publisher = self.context.socket(zmq.PUB)

        subscriber.setsockopt(zmq.LINGER, 0)
        publisher.setsockopt(zmq.LINGER, 0)

        # Subscribe to all simulation lifecycle commands.
        for message_type in self.command_handlers:
            subscriber.setsockopt(
                zmq.SUBSCRIBE,
                (message_type + "|").encode(),
            )

        subscriber.connect(self.subscribe_endpoint)
        publisher.connect(self.publish_endpoint)

        poller = zmq.Poller()
        poller.register(subscriber, zmq.POLLIN)

        self.running = True

        print("[EnvironmentClient] Connected to messaging hub.")

        last_status_update = 0.0

        try:
            while self.running:

                # Receive commands without blocking propagation.
                events = dict(poller.poll(10))

                if subscriber in events:
                    self.ReceiveMessage(subscriber)

                # Advance the desired simulation time.
                target_time_ns = self.clock.UpdateTarget()

                # Let Basilisk advance toward that target.
                self.simulation.AdvanceTo(target_time_ns)

                # Publish status at 10 Hz.
                now = time.monotonic()

                if now - last_status_update >= 0.1:
                    self.PublishStatus(publisher)
                    last_status_update = now

        finally:
            subscriber.close()
            publisher.close()

            print("[EnvironmentClient] Disconnected.")

    def Stop(self):
        self.running = False

    def ReceiveMessage(self, subscriber):
        try:
            frames = subscriber.recv_multipart()

            if len(frames) != 2:
                return

            topic_frame, payload_frame = frames

            topic = topic_frame.decode()

            if not topic.endswith("|"):
                return

            message_type = topic[:-1]

            message = messaging_pb2.Message()
            message.ParseFromString(payload_frame)

            if message.type != message_type:
                return

            handler = self.command_handlers.get(message_type)

            if handler is not None:
                handler(message.payload)

        except (DecodeError, UnicodeDecodeError) as error:
            print(f"[EnvironmentClient] Invalid message: {error}")

        except Exception as error:
            print(f"[EnvironmentClient] Receive error: {error}")

    def HandleStart(self, payload: bytes):
        print("[EnvironmentClient] Simulation start received.")

        if not self.simulation.initialized:
            print("[EnvironmentClient] Cannot start: simulation has not been reset.")
            return

        if not self.clock.Start():
            print("[EnvironmentClient] Cannot start: no epoch loaded.")
            return

        print("[EnvironmentClient] Propagation started.")

    def HandleStop(self, payload: bytes):
        print("[EnvironmentClient] Simulation stop received.")

        target_time_ns = self.clock.Stop()

        # Finish propagating the time accumulated immediately
        # before the stop command was processed.
        self.simulation.AdvanceTo(target_time_ns)

        print("[EnvironmentClient] Propagation stopped.")

    def HandleReset(self, payload: bytes):
        print("[EnvironmentClient] Simulation reset received.")

        reset = environment_pb2.SimulationReset()

        try:
            reset.ParseFromString(payload)
        except DecodeError as error:
            print(f"[EnvironmentClient] Invalid reset payload: {error}")
            return

        try:
            # Preserve fractional seconds when converting the
            # protobuf calendar fields into a UTC Unix timestamp.
            epoch_datetime = (
                datetime(
                    year=reset.year,
                    month=reset.month,
                    day=reset.day,
                    hour=reset.hour,
                    minute=reset.minute,
                    second=0,
                    tzinfo=timezone.utc,
                )
                + timedelta(seconds=reset.second)
            )

            epoch = epoch_datetime.timestamp()

            self.initial_state = {
                "position": (
                    reset.position_x,
                    reset.position_y,
                    reset.position_z,
                ),
                "velocity": (
                    reset.velocity_x,
                    reset.velocity_y,
                    reset.velocity_z,
                ),
                "mrp": (
                    reset.mrp_x,
                    reset.mrp_y,
                    reset.mrp_z,
                ),
                "omega": (
                    reset.omega_x,
                    reset.omega_y,
                    reset.omega_z,
                ),
            }

            self.run_type = reset.run_type

            # Reset the pacing controller.
            self.clock.Reset(epoch)

            # Rebuild Basilisk from the new initial conditions.
            self.simulation.Reset(
                epoch,
                self.initial_state,
            )

            print(f"[EnvironmentClient] Run type: {self.run_type}")
            print(f"[EnvironmentClient] Epoch: {epoch}")
            print("[EnvironmentClient] Reset complete.")

        except Exception as error:
            print(f"[EnvironmentClient] Reset failed: {error}")

    def PublishStatus(self, publisher):
        telemetry = environment_pb2.SimulationTelemetry()

        # Simulation status and timing.
        telemetry.running = self.clock.running

        # Use Basilisk's actual propagated time.
        simulation_time = self.simulation.GetSimulationTime()

        telemetry.simulation_time = simulation_time
        telemetry.current_epoch = (
            self.clock.epoch + simulation_time
            if self.clock.epoch is not None
            else 0.0
        )

        # Current translational state.
        if self.initial_state is not None:
            position = self.initial_state["position"]
            velocity = self.initial_state["velocity"]
        else:
            position = (0.0, 0.0, 0.0)
            velocity = (0.0, 0.0, 0.0)

        acceleration = (0.0, 0.0, 0.0)

        telemetry.position_x = position[0]
        telemetry.position_y = position[1]
        telemetry.position_z = position[2]

        telemetry.velocity_x = velocity[0]
        telemetry.velocity_y = velocity[1]
        telemetry.velocity_z = velocity[2]

        telemetry.acceleration_x = acceleration[0]
        telemetry.acceleration_y = acceleration[1]
        telemetry.acceleration_z = acceleration[2]

        # Build message envelope.
        message = messaging_pb2.Message()

        self.message_id += 1

        message.message_id = self.message_id
        message.timestamp = time.time_ns()
        message.type = "environment.simulation_telemetry"
        message.payload = telemetry.SerializeToString()

        publisher.send_multipart([
            b"environment.simulation_telemetry|",
            message.SerializeToString(),
        ])