"""
snn_model.py -- a small leaky integrate-and-fire (LIF) spiking network for the T-maze.

Every neuron has an explicit membrane potential V that leaks toward rest,
integrates input current, fires a spike when V reaches the threshold and is
then reset (and held for a short refractory period):

    tau_m * dV/dt = -(V - V_rest) + I(t)          (Euler, dt = 1 ms)
    if V >= V_th:  spike, V <- V_reset, refractory for t_ref

Input current I = sensor current (encoding) + bias + synaptic currents.
Synaptic currents jump by the weight at each presynaptic spike and decay
exponentially: fast synapses (tau 5 ms) and slow, NMDA-like synapses (tau 60 ms)
that make sustained firing possible.

Network (14 neurons):
  sensory   G            ground darkness (black marker)
            FL FR        front-left (ps7) / front-right (ps0) proximity
            DL DR        diagonal left (ps6) / right (ps1)
            SL SR        side left (ps5) / right (ps2)
  junction  J            wall ahead: excited by FL, FR (and, weakly, DL, DR)
  memory    ML           "no marker" - tonically active (bias), silenced by MR
            MR1 MR2      "marker seen" - excited by G, excite EACH OTHER through
                         slow synapses: once on, they keep each other firing
                         (persistent activity) and inhibit ML. This bistable
                         flip-flop is the directional memory; there is no flag.
  decision  TL TR        turn left / right: both excited by J; TL also by ML,
                         TR also by MR; they inhibit each other (winner-take-all)
  motor     GO           forward drive (bias), inhibited by J, TL and TR

Decoding: each neuron's spikes are low-pass filtered into a rate trace r (Hz).
    forward = r_GO
    turn    = r_TR - r_TL
    avoid   = (r_FL + r_DL + r_SL) - (r_FR + r_DR + r_SR)   (wall on the left -> steer right)
    wheel_L = clip(K * (forward + beta*turn + alpha*avoid), +-3 rad/s)
    wheel_R = clip(K * (forward - beta*turn - alpha*avoid), +-3 rad/s)
K is the spike-to-motor gain.

Only numpy and the standard library are used.
"""

import numpy as np

NAMES = ["G", "FL", "FR", "DL", "DR", "SL", "SR", "J", "ML", "MR1", "MR2", "TL", "TR", "GO"]
IDX = dict((n, i) for i, n in enumerate(NAMES))
N = len(NAMES)
MAX_WHEEL_SPEED = 3.0

DEFAULTS = {
    "dt_ms": 1.0,              # neural integration step
    "substeps": 32,            # neural steps per 32 ms control step
    "tau_m_ms": 20.0,          # membrane time constant
    "v_rest": 0.0,
    "v_th": 1.0,               # threshold
    "v_reset": 0.0,
    "t_ref_ms": 2.0,           # refractory period
    "tau_fast_ms": 5.0,        # fast synapses
    "tau_slow_ms": 60.0,       # slow (persistent-activity) synapses
    "tau_rate_ms": 30.0,       # spike-rate filter used for decoding
    "sensor_gain": 1.0,        # multiplies every sensory input current
    "ground_gain": 2.5,        # current per unit of ground darkness
    "prox_gain": 4.0,          # current per unit of proximity
    "bias_ML": 1.5,            # tonic drive of the "no marker" neuron
    "bias_GO": 2.4,            # tonic drive of the forward neuron
    "w_FJ": 5.0,               # front -> junction
    "w_DJ": 2.0,               # diagonal -> junction (only a very close diagonal wall is enough)
    "w_GM": 5.0,               # ground -> marker memory
    "w_MM": 0.6,               # marker memory <-> marker memory (slow, recurrent)
    "w_MinhL": -6.0,           # marker memory -| no-marker
    "w_LinhM": -0.3,           # no-marker -| marker memory (keeps the off state clean)
    "w_JT": 2.0,               # junction -> turn neurons
    "w_MLT": 3.0,              # no-marker (~40 Hz) -> turn left; alone stays below threshold
    "w_MRT": 0.3,              # marker memory (2 x ~200 Hz) -> turn right; alone below threshold
    "w_TT": -8.0,              # turn neurons inhibit each other
    "w_JinhGO": -12.0,         # junction -| forward
    "w_TinhGO": -6.0,          # turning -| forward (spin on the spot)
    "motor_gain": 0.03,        # K: rad/s per Hz
    "beta_turn": 1.5,          # weight of the turn command
    "alpha_avoid": 0.35,       # weight of wall avoidance
}

PS_AMBIENT = 70.0
PS_RANGE = 600.0
GROUND_WHITE = 850.0
GROUND_SPAN = 500.0


def encode(ps, gs):
    """Raw sensors -> normalised features in 0..1 (proximity: 1 = ~1.5 cm, ground: 1 = black)."""
    p = np.clip((np.asarray(ps, dtype=float) - PS_AMBIENT) / PS_RANGE, 0.0, 1.0)
    dark = float(np.clip((GROUND_WHITE - np.mean(gs)) / GROUND_SPAN, 0.0, 1.0))
    return p, dark


class LIFNetwork:
    def __init__(self, params=None):
        self.p = dict(DEFAULTS)
        if params:
            unknown = set(params) - set(DEFAULTS)
            if unknown:
                raise ValueError("unknown SNN parameters: %s" % sorted(unknown))
            self.p.update(params)
        self._build()
        self.reset()

    def _build(self):
        p = self.p
        wf = np.zeros((N, N))           # fast synapses: wf[post, pre]
        ws = np.zeros((N, N))           # slow synapses
        J, ML, MR1, MR2, TL, TR, GO = (IDX[n] for n in ("J", "ML", "MR1", "MR2", "TL", "TR", "GO"))
        wf[J, IDX["FL"]] = wf[J, IDX["FR"]] = p["w_FJ"]
        wf[J, IDX["DL"]] = wf[J, IDX["DR"]] = p["w_DJ"]
        for m in (MR1, MR2):
            wf[m, IDX["G"]] = p["w_GM"]
            wf[ML, m] = p["w_MinhL"]
            wf[m, ML] = p["w_LinhM"]
            wf[TR, m] = p["w_MRT"]
        ws[MR1, MR2] = ws[MR2, MR1] = p["w_MM"]
        wf[TL, ML] = p["w_MLT"]
        wf[TL, J] = wf[TR, J] = p["w_JT"]
        wf[TL, TR] = wf[TR, TL] = p["w_TT"]
        wf[GO, J] = p["w_JinhGO"]
        wf[GO, TL] = wf[GO, TR] = p["w_TinhGO"]
        self.w_fast, self.w_slow = wf, ws
        self.bias = np.zeros(N)
        self.bias[ML] = p["bias_ML"]
        self.bias[GO] = p["bias_GO"]
        dt = p["dt_ms"]
        self.decay_fast = np.exp(-dt / p["tau_fast_ms"])
        self.decay_slow = np.exp(-dt / p["tau_slow_ms"])
        self.decay_rate = np.exp(-dt / p["tau_rate_ms"])
        self.rate_kick = 1000.0 / p["tau_rate_ms"]      # so a steady train of f Hz gives r ~ f
        self.leak = dt / p["tau_m_ms"]
        self.ref_steps = int(round(p["t_ref_ms"] / dt))

    def reset(self):
        """Initial state: all neurons at rest, no synaptic current, no spikes."""
        self.v = np.full(N, self.p["v_rest"])
        self.i_fast = np.zeros(N)
        self.i_slow = np.zeros(N)
        self.ref = np.zeros(N, dtype=int)
        self.rate = np.zeros(N)

    def sensor_current(self, p_prox, dark):
        """Encoding: sensor features -> input current of the sensory neurons."""
        g = self.p["sensor_gain"]
        i = np.zeros(N)
        i[IDX["G"]] = g * self.p["ground_gain"] * dark
        for name, ps_index in (("FL", 7), ("FR", 0), ("DL", 6), ("DR", 1), ("SL", 5), ("SR", 2)):
            i[IDX[name]] = g * self.p["prox_gain"] * p_prox[ps_index]
        return i

    def step(self, ps, gs, record_ms=False):
        """
        One 32 ms control step: encode the sensors, integrate the network for
        `substeps` x 1 ms, decode the wheel speeds.
        Returns (left, right, spike_counts, v_end[, v_ms, spikes_ms]).
        """
        p_prox, dark = encode(ps, gs)
        i_ext = self.sensor_current(p_prox, dark) + self.bias
        counts = np.zeros(N, dtype=int)
        v_th, v_reset, v_rest = self.p["v_th"], self.p["v_reset"], self.p["v_rest"]
        v_ms, s_ms = [], []
        for _ in range(self.p["substeps"]):
            current = i_ext + self.i_fast + self.i_slow
            active = self.ref <= 0
            self.v = np.where(active, self.v + self.leak * (v_rest - self.v + current), self.v)
            spikes = self.v >= v_th
            self.v[spikes] = v_reset
            self.ref = np.where(spikes, self.ref_steps, self.ref - 1)
            s = spikes.astype(float)
            counts += spikes
            self.i_fast = self.i_fast * self.decay_fast + self.w_fast @ s
            self.i_slow = self.i_slow * self.decay_slow + self.w_slow @ s
            self.rate = self.rate * self.decay_rate + self.rate_kick * s
            if record_ms:
                v_ms.append(self.v.copy())
                s_ms.append(spikes.copy())
        left, right = self.decode()
        if record_ms:
            return left, right, counts, self.v.copy(), np.array(v_ms), np.array(s_ms)
        return left, right, counts, self.v.copy()

    def decode(self):
        """Spike-rate traces -> bounded left/right wheel speeds (rad/s)."""
        r = self.rate
        p = self.p
        forward = r[IDX["GO"]]
        turn = r[IDX["TR"]] - r[IDX["TL"]]
        avoid = (r[IDX["FL"]] + r[IDX["DL"]] + r[IDX["SL"]]) - (r[IDX["FR"]] + r[IDX["DR"]] + r[IDX["SR"]])
        k = p["motor_gain"]
        left = k * (forward + p["beta_turn"] * turn + p["alpha_avoid"] * avoid)
        right = k * (forward - p["beta_turn"] * turn - p["alpha_avoid"] * avoid)
        return (float(np.clip(left, -MAX_WHEEL_SPEED, MAX_WHEEL_SPEED)),
                float(np.clip(right, -MAX_WHEEL_SPEED, MAX_WHEEL_SPEED)))
