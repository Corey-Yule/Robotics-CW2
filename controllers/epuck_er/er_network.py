"""
er_network.py -- the evolved controller: a small recurrent (Elman) network.

Why recurrent: the black marker is only under the robot for ~1.3 s, about
8 s before the junction, and at the junction the sensor readings are the
same in both mazes. A feed-forward network maps identical inputs to
identical outputs, so it could only solve both mazes by an embodied trick.
Recurrent hidden units give evolution a way to keep the cue as internal
state (e.g. a self-exciting unit that latches when the floor goes black).

Inputs (7, all scaled to 0..1):
  ps0, ps7  front-right / front-left      walls ahead
  ps1, ps6  diagonal right / left         corners, angle to the walls
  ps2, ps5  right / left side             walls alongside
  ground    mean of gs0..gs2 as darkness  1 = black marker, 0 = white floor
  (ps3/ps4 point backwards and carry nothing useful for this task; the three
  ground sensors see the same marker, so their mean is enough.)

  h(t) = tanh(W_in x(t) + W_rec h(t-1) + b_h)          5 hidden units
  y(t) = tanh(W_out h(t) + W_dir x(t) + b_o)           2 outputs
  wheel speed = MAX_WHEEL_SPEED * y                     bounded to +-3 rad/s

The direct input -> output weights (W_dir) let evolution find reactive
wall avoidance quickly, while the hidden layer is free to hold the cue.
The genome is the flat vector of all weights and biases (real values).

Only numpy and the standard library are used.
"""

import numpy as np

N_IN = 7
N_HID = 5
N_OUT = 2
MAX_WHEEL_SPEED = 3.0                     # rad/s, same bound for all approaches

SIZES = [
    ("W_in", (N_HID, N_IN)),
    ("W_rec", (N_HID, N_HID)),
    ("b_h", (N_HID,)),
    ("W_out", (N_OUT, N_HID)),
    ("W_dir", (N_OUT, N_IN)),
    ("b_o", (N_OUT,)),
]
GENOME_LENGTH = sum(int(np.prod(shape)) for _, shape in SIZES)   # 91

PS_AMBIENT = 70.0                         # proximity reading with nothing in range
PS_RANGE = 600.0                          # reading above ambient that maps to 1.0 (~1.5 cm)
GROUND_WHITE = 850.0                      # ground reading on the white floor
GROUND_SPAN = 500.0                       # white - black (black marker reads ~310)
PS_USED = [0, 7, 1, 6, 2, 5]


def sensor_inputs(ps, gs):
    """Raw sensor readings -> the 7 network inputs in 0..1."""
    x = np.empty(N_IN)
    for k, i in enumerate(PS_USED):
        x[k] = (ps[i] - PS_AMBIENT) / PS_RANGE
    x[6] = (GROUND_WHITE - sum(gs) / 3.0) / GROUND_SPAN
    return np.clip(x, 0.0, 1.0)


class ElmanNet:
    def __init__(self, genome):
        genome = np.asarray(genome, dtype=float)
        if genome.size != GENOME_LENGTH:
            raise ValueError("genome has %d values, expected %d" % (genome.size, GENOME_LENGTH))
        pos = 0
        for name, shape in SIZES:
            n = int(np.prod(shape))
            setattr(self, name, genome[pos:pos + n].reshape(shape))
            pos += n
        self.h = np.zeros(N_HID)

    def reset(self):
        """Initial controller state: hidden activations back to zero."""
        self.h = np.zeros(N_HID)

    def step(self, x):
        """One control step: inputs (7) -> wheel speeds (left, right) in rad/s."""
        self.h = np.tanh(self.W_in @ x + self.W_rec @ self.h + self.b_h)
        y = np.tanh(self.W_out @ self.h + self.W_dir @ x + self.b_o)
        return MAX_WHEEL_SPEED * y[0], MAX_WHEEL_SPEED * y[1]
