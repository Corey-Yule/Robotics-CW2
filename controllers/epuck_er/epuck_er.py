"""
epuck_er.py -- e-puck controller driven by an evolved recurrent network (ER).

The network (er_network.py) maps 6 proximity inputs + 1 ground input to the
left/right wheel speeds every 32 ms. Its parameters (the genome) are sent by
the supervisor:
  TM:GENOME v1,...,v91  use these parameters from the next RESET on
  TM:RESET              stop the wheels, zero the hidden state, reply TM:READY
  TM:START              start driving
Every step the robot reports "TM:S ER <left> <right> <h1> ... <h5>" so the
supervisor can log wheel effort and the hidden-unit activity.

Run without a supervisor, it loads ../supervisor_er/best_genome.npy (if
present) and starts straight away.

Only numpy, the standard library and the Webots controller module are used.
"""

import os

import numpy as np
from controller import Robot

import er_network as net

TIME_STEP = 32
HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_GENOME = os.path.join(HERE, "..", "supervisor_er", "best_genome.npy")


class ERController:
    def __init__(self, robot):
        self.robot = robot
        self.left_motor = robot.getDevice("left wheel motor")
        self.right_motor = robot.getDevice("right wheel motor")
        for motor in (self.left_motor, self.right_motor):
            motor.setPosition(float("inf"))
            motor.setVelocity(0.0)
        self.ps = [robot.getDevice("ps%d" % i) for i in range(8)]
        self.gs = [robot.getDevice("gs%d" % i) for i in range(3)]
        for sensor in self.ps + self.gs:
            sensor.enable(TIME_STEP)
        self.emitter = robot.getDevice("emitter")
        self.receiver = robot.getDevice("receiver")
        self.receiver.enable(TIME_STEP)

        self.network = None
        self.pending_genome = None
        self.running = False
        if os.path.exists(DEFAULT_GENOME):
            self.network = net.ElmanNet(np.load(DEFAULT_GENOME))
            self.running = True                  # standalone: drive straight away

    def stop(self):
        self.left_motor.setVelocity(0.0)
        self.right_motor.setVelocity(0.0)

    def send(self, text):
        self.emitter.send(("TM:" + text).encode("utf-8"))

    def handle_messages(self):
        while self.receiver.getQueueLength() > 0:
            message = self.receiver.getString()
            self.receiver.nextPacket()
            if message.startswith("TM:GENOME "):
                self.pending_genome = np.array([float(v) for v in message[10:].split(",")])
            elif message == "TM:RESET":
                self.running = False
                self.stop()
                if self.pending_genome is not None:
                    self.network = net.ElmanNet(self.pending_genome)
                    self.pending_genome = None
                if self.network is not None:
                    self.network.reset()
                self.send("READY")
            elif message == "TM:START":
                self.running = self.network is not None

    def run(self):
        while self.robot.step(TIME_STEP) != -1:
            self.handle_messages()
            if not self.running:
                continue
            x = net.sensor_inputs([s.getValue() for s in self.ps], [s.getValue() for s in self.gs])
            left, right = self.network.step(x)
            self.left_motor.setVelocity(left)
            self.right_motor.setVelocity(right)
            self.send("S ER %.3f %.3f %s" % (left, right,
                                              " ".join("%.3f" % v for v in self.network.h)))


if __name__ == "__main__":
    ERController(Robot()).run()
