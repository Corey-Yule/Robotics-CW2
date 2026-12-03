"""
epuck_snn.py -- e-puck driven by a leaky integrate-and-fire spiking network (snn_model.py).

Closed feedback loop, every 32 ms:
  sense (ps0..ps7, gs0..gs2) -> encode as input currents -> update the LIF
  network for 32 x 1 ms -> decode spike rates into bounded wheel speeds ->
  the robot moves -> sense again.
The turn direction exists only as neural activity (which memory population
is firing); there is no turn-direction variable.

Messages from the supervisor (prefix TM:):
  RESET           stop, return the network to its initial state, reply READY
  START           start driving
  PARAMS {json}   network parameters to use from the next RESET on ({} = defaults)
  LOG <path>      write a per-step log of the next trial (sensors, membrane
                  potentials, spikes, wheel speeds) to <path>; "LOG OFF" stops
Each step the robot reports "TM:S SNN <left> <right> <spikes ML MR1 J TL TR>".

Only numpy, the standard library and the Webots controller module are used.
"""

import csv
import json

from controller import Robot

import snn_model as snn

TIME_STEP = 32
REPORTED = ["ML", "MR1", "J", "TL", "TR"]


class SNNController:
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

        self.params = {}
        self.net = snn.LIFNetwork(self.params)
        self.running = True                      # standalone: drive straight away
        self.log_path = None
        self.log_file = self.log_writer = None
        self.step_count = 0

    def stop(self):
        self.left_motor.setVelocity(0.0)
        self.right_motor.setVelocity(0.0)

    def send(self, text):
        self.emitter.send(("TM:" + text).encode("utf-8"))

    def close_log(self):
        if self.log_file:
            self.log_file.close()
        self.log_file = self.log_writer = None

    def open_log(self):
        self.log_file = open(self.log_path, "w", newline="")
        self.log_writer = csv.writer(self.log_file)
        self.log_writer.writerow(["step", "t"] + ["ps%d" % i for i in range(8)]
                                 + ["gs%d" % i for i in range(3)] + ["left", "right"]
                                 + ["v_" + n for n in snn.NAMES] + ["spk_" + n for n in snn.NAMES])

    def handle_messages(self):
        while self.receiver.getQueueLength() > 0:
            message = self.receiver.getString()
            self.receiver.nextPacket()
            if message.startswith("TM:PARAMS "):
                self.params = json.loads(message[10:])
            elif message.startswith("TM:LOG "):
                arg = message[7:]
                self.log_path = None if arg == "OFF" else arg
            elif message == "TM:RESET":
                self.running = False
                self.stop()
                self.close_log()
                self.net = snn.LIFNetwork(self.params)   # initial controller state
                self.step_count = 0
                self.send("READY")
            elif message == "TM:START":
                self.running = True
                if self.log_path:
                    self.open_log()

    def run(self):
        while self.robot.step(TIME_STEP) != -1:
            self.handle_messages()
            if not self.running:
                continue
            ps = [s.getValue() for s in self.ps]
            gs = [s.getValue() for s in self.gs]
            left, right, counts, v = self.net.step(ps, gs)
            self.left_motor.setVelocity(left)
            self.right_motor.setVelocity(right)
            self.step_count += 1
            self.send("S SNN %.3f %.3f %s" % (left, right,
                                               " ".join(str(counts[snn.IDX[n]]) for n in REPORTED)))
            if self.log_writer:
                self.log_writer.writerow([self.step_count, "%.3f" % (self.step_count * TIME_STEP / 1000.0)]
                                         + [repr(x) for x in ps] + [repr(x) for x in gs]   # exact, for replay
                                         + ["%.4f" % left, "%.4f" % right]
                                         + ["%.5f" % x for x in v] + [int(c) for c in counts])


if __name__ == "__main__":
    SNNController(Robot()).run()
