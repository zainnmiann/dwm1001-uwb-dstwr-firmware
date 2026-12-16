"""Physical models for the simulator: time base, crystal clocks, the DW1000 PHY
air-time, propagation, link budget and receive-timestamp error.

All of these are written from the DW1000 datasheet / user manual and kept
independent of the firmware's own timing.c, so that a wrong air-time model in
the firmware shows up in the simulation instead of agreeing with itself.

Global time is an integer count of device time units (1 DTU = 15.65 ps,
1/(128 x 499.2 MHz)), which is also the DW1000 timestamp unit.
"""
import math
import random

DTU_S = 1.0 / (128 * 499.2e6)       # 15.65 ps
DTU_PER_US = 1e-6 / DTU_S           # 63897.6
C_M_S = 299702547.0                 # speed of light in air
MASK40 = (1 << 40) - 1


def us(x):
    """Microseconds -> integer DTU."""
    return int(round(x * DTU_PER_US))


def to_us(d):
    return d / DTU_PER_US


def to_s(d):
    return d * DTU_S


# --------------------------------------------------------------------------- #
# Crystal clocks
# --------------------------------------------------------------------------- #
class Clock:
    """A node's crystal: a fixed offset (ppm), a slow sinusoidal wander on top
    (temperature), and an arbitrary phase so the 40-bit counter wraps at a
    different moment on every node (every 17.2 s)."""

    def __init__(self, ppm=0.0, drift_ppm=0.0, drift_period_s=120.0, phase=0):
        self.ppm = ppm
        self.drift_ppm = drift_ppm
        self.w = 2 * math.pi / drift_period_s if drift_period_s else 0.0
        self.phase = phase

    def rate_ppm(self, g):
        return self.ppm + self.drift_ppm * math.sin(self.w * to_s(g))

    def _disp(self, g):
        t = to_s(g)
        d = self.ppm * 1e-6 * t
        if self.drift_ppm and self.w:
            d += self.drift_ppm * 1e-6 * (1 - math.cos(self.w * t)) / self.w
        return d / DTU_S

    def local(self, g):
        """Full-width local count at global time g."""
        return self.phase + g + int(round(self._disp(g)))

    def global_at(self, l):
        """Global time at which the local count reads l (Newton, 3 steps)."""
        g = l - self.phase
        for _ in range(3):
            g -= (self.local(g) - l) / (1 + self.rate_ppm(g) * 1e-6)
        return int(round(g))

    def unwrap(self, g_now, v40):
        """Full local count for a 40-bit value v40, taken nearest the node's
        current reading (within half the 17.2 s wrap)."""
        ln = self.local(g_now)
        base = ln & ~MASK40
        l = base | (v40 & MASK40)
        if l - ln > (1 << 39):
            l -= 1 << 40
        elif ln - l > (1 << 39):
            l += 1 << 40
        return l


# --------------------------------------------------------------------------- #
# DW1000 PHY air time (user manual 9.3, IEEE 802.15.4-2011 HRP UWB)
# --------------------------------------------------------------------------- #
RATE_110, RATE_850, RATE_6800 = 0, 1, 2
PRF_16, PRF_64 = 0, 1


class Phy:
    """Air-time of a frame for one radio configuration."""

    def __init__(self, conf):
        self.key = (conf["channel"], conf["prf"], conf["preamble_code"],
                    conf["datarate"], conf["sfd_mode"])
        self.channel = conf["channel"]
        self.rate = conf["datarate"]
        # Preamble symbol: 993.59 ns at PRF16, 1017.63 ns at PRF64.
        self.sym_ns = 1017.63 if conf["prf"] == PRF_64 else 993.59
        self.plen = conf["preamble_len"]
        if self.rate == RATE_110:
            sfd = 64
        elif conf["sfd_mode"] == 1:
            sfd = 16 if self.rate == RATE_850 else 8
        else:
            sfd = 8
        self.sfd_sym = sfd
        self.pre_ns = self.plen * self.sym_ns
        self.sfd_ns = sfd * self.sym_ns
        # PHR: 21 bits, at 850 kb/s for the 850k and 6.8M modes, 110 kb/s at 110k.
        self.phr_ns = 21 * (8205.13 if self.rate == RATE_110 else 1025.64)
        # Data: Reed-Solomon adds 48 parity bits per 330 data bits; the coded
        # rate is 7.8/0.975/0.122 Mb/s for 6.8M/850k/110k.
        self.bit_ns = {RATE_6800: 128.205, RATE_850: 1025.64, RATE_110: 8205.13}[self.rate]
        # For the carrier-integrator conversion (deca_device_api.h).
        fm = 998.4e6 / 2.0 / (8192.0 if self.rate == RATE_110 else 1024.0) / 131072.0
        f_c = {1: 3494.4e6, 2: 3993.6e6, 3: 4492.8e6, 4: 3993.6e6,
               5: 6489.6e6, 7: 6489.6e6}.get(self.channel, 6489.6e6)
        self.ppm_per_integ = fm * (-1.0e6 / f_c)

    def lead_ns(self):
        """Preamble + SFD: from the start of the frame to its RMARKER."""
        return self.pre_ns + self.sfd_ns

    def tail_ns(self, length):
        """PHR + data (length includes the 2-byte FCS): RMARKER to frame end."""
        bits = 8 * length
        coded = bits + 48 * math.ceil(bits / 330)
        return self.phr_ns + coded * self.bit_ns


# --------------------------------------------------------------------------- #
# Link model
# --------------------------------------------------------------------------- #
class LinkModel:
    """Log-distance path loss with per-frame shadowing, a logistic packet-error
    curve around the receiver sensitivity, optional NLOS links, and Gaussian
    receive-timestamp noise."""

    def __init__(self, p):
        self.p1m = p.get("p1m_dbm", -60.0)          # RX level at 1 m, LOS
        self.n = p.get("path_exp", 2.0)
        self.fade_db = p.get("fade_db", 1.5)        # per-frame shadowing sigma
        self.sens = p.get("sens_dbm", -94.0)        # 50 % frame error
        self.per_slope = p.get("per_slope_db", 0.8)
        self.capture_db = p.get("capture_db", 6.0)
        self.ts_sigma = p.get("ts_sigma_dtu", 6.0)  # per RX timestamp, ~2.8 cm
        self.base_loss = p.get("base_loss", 0.0)    # extra random frame loss
        self.links = {}                             # (a, b) -> overrides
        for k, v in p.get("links", {}).items():
            a, b = k.split("-")
            self.links[(a, b)] = v
            self.links[(b, a)] = v
        self.rng = random.Random(p.get("seed", 1) * 7919)

    def link(self, a, b):
        return self.links.get((a, b), {})

    def mean_dbm(self, a, b, d_m):
        lk = self.link(a, b)
        if lk.get("blocked"):
            return -200.0
        d = max(d_m, 0.1)
        return self.p1m - 10 * self.n * math.log10(d) - lk.get("loss_db", 0.0) \
            - (lk.get("nlos_db", 0.0) if lk.get("nlos") else 0.0)

    def rx_dbm(self, a, b, d_m):
        return self.mean_dbm(a, b, d_m) + self.rng.gauss(0, self.fade_db)

    def ok_prob(self, dbm):
        return (1.0 - self.base_loss) / (1.0 + math.exp(-(dbm - self.sens) / self.per_slope))

    def visible(self, dbm):
        """Below this the preamble is not even detected."""
        return dbm > self.sens - 4 * self.per_slope

    def ts_error_dtu(self, a, b):
        """Error added to one RX timestamp, in DTU (positive = late)."""
        lk = self.link(a, b)
        e = self.rng.gauss(0, self.ts_sigma)
        if lk.get("nlos"):
            # NLOS: the first path is attenuated, the leading edge is found on
            # a later, stronger path -- a positive, noisier bias.
            e += lk.get("bias_m", 0.25) / (C_M_S * DTU_S) \
                + abs(self.rng.gauss(0, lk.get("bias_sigma_m", 0.10) / (C_M_S * DTU_S)))
        return e

    def in_range(self, a, b, d_m):
        """Ground truth for 'can hear each other' (mean level, both ways)."""
        return self.ok_prob(self.mean_dbm(a, b, d_m)) > 0.5


# --------------------------------------------------------------------------- #
# Mobility
# --------------------------------------------------------------------------- #
class Mobility:
    """A node's position over simulated time: fixed, a waypoint track
    (linear between points, held after the last), or a circle."""

    def __init__(self, spec):
        self.spec = spec

    def pos(self, t):
        s = self.spec
        if isinstance(s, (list, tuple)) and len(s) == 3 and not isinstance(s[0], (list, tuple)):
            return tuple(float(v) for v in s)
        kind = s.get("kind")
        if kind == "track":
            pts = s["points"]                    # [[t, x, y, z], ...]
            if t <= pts[0][0]:
                return tuple(pts[0][1:])
            for (t0, *p0), (t1, *p1) in zip(pts, pts[1:]):
                if t0 <= t <= t1:
                    f = (t - t0) / (t1 - t0) if t1 > t0 else 0.0
                    return tuple(a + f * (b - a) for a, b in zip(p0, p1))
            return tuple(pts[-1][1:])
        if kind == "circle":
            cx, cy, cz = s["center"]
            r, per = s["radius"], s["period"]
            a = 2 * math.pi * t / per + s.get("phase", 0.0)
            return (cx + r * math.cos(a), cy + r * math.sin(a), cz)
        raise ValueError(f"unknown mobility {s!r}")

    def vel(self, t, dt=0.05):
        a, b = self.pos(t - dt), self.pos(t + dt)
        return tuple((y - x) / (2 * dt) for x, y in zip(a, b))


def dist(a, b):
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b)))
