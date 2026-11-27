#!/usr/bin/env python3
"""One run through all four tools, no ROS and no simulator: simulated time, deterministic.

  armchaos  shapes a UR5e-like joint stream with freeze, noise, spoof and squeeze faults
  armdoc    judges the stream that arrived, window by window, and must name every fault
  trajlens  scores the motion the stack received against the clean motion (smoothness, jerk)
  forcetrace reads the effort of the squeezed joint as a force channel (a proxy, not a contact sensor)

Needs numpy, pyyaml, and armdoc, trajlens, forcetrace importable (put their repos on PYTHONPATH):

  PYTHONPATH=.:../armdoc:../trajlens:../forcetrace python3 examples/pipeline_demo.py
"""
import math
import sys

import numpy as np

from armchaos.faults import Sample
from armchaos.scenario import Engine, Step, make_fault
from armdoc import core
from trajlens import metrics as tl_metrics
from trajlens.io import Trajectory
from forcetrace import metrics as ft_metrics

NAMES = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]
Q0 = np.array([0.0, -1.45, 1.6, -1.7, -1.57, 0.0])
AMP = np.array([0.9, 0.35, 0.45, 0.5, 0.5, 0.9])
PERIOD, HZ, END = 8.0, 50.0, 60.0
LIM = dict(lower=-2 * math.pi, upper=2 * math.pi, velocity=math.pi, effort=150.0, continuous=False)
# (at, for, fault, params, armdoc codes that must appear in that window)
PLAN = [
    (4, 6, "freeze", {}, {"JOINT_STATES_STALE"}),
    (16, 6, "noise", {"sigma": 0.02}, {"NOISY_JOINTS"}),
    (28, 6, "spoof", {"joint": "shoulder_pan_joint", "offset": 7.0}, {"LIMIT_POS"}),
    (40, 6, "squeeze", {"joint": "elbow_joint", "effort": 148.0}, {"EFFORT_SAT"}),
]


def truth(t):
    ph = 2 * math.pi * t / PERIOD + np.arange(6) * 0.5
    return Q0 + AMP * np.sin(ph), AMP * (2 * math.pi / PERIOD) * np.cos(ph)


def main():
    engine = Engine(sorted((Step(at, d, make_fault(n, **kw)) for at, d, n, kw, _ in PLAN), key=lambda s: s.at))
    state = core.State(t0=0.0)
    state.limits = {n: dict(LIM) for n in NAMES}
    cfg = core.Config(grace=0.0)
    seen = [set() for _ in PLAN]                   # armdoc codes per fault window
    clean_seen = set()                             # armdoc codes outside every window (should stay empty)
    rec_t, rec_q, rec_e = [], [], []               # what arrived
    clean_t, clean_q = [], []
    n, t, dt = 0, 0.0, 1.0 / HZ
    while t < END:
        engine.update(t)
        q, v = truth(t)
        clean_t.append(t), clean_q.append(q)
        out = engine.process(t, Sample(list(NAMES), list(map(float, q)), list(map(float, v)), [0.0] * 6, t)) + engine.tick(t)
        for o in out:
            core.feed_joints(state, t, o.names, o.pos, o.vel, o.eff, lag=t - o.stamp)
            if all(math.isfinite(x) for x in o.pos):
                rec_t.append(t), rec_q.append(list(o.pos)), rec_e.append(o.eff[2] if o.eff else 0.0)
        if n % 10 == 0 and t > 2.0:
            codes = {f.code for f in core.evaluate(state, t, cfg) if f.level in (core.WARN, core.ERROR)}
            hit = [i for i, (at, d, *_) in enumerate(PLAN) if at <= t <= at + d + 2.0]   # +2 s for the doctor to settle
            for i in hit:
                seen[i] |= codes
            if not hit:
                clean_seen |= codes
        t += dt
        n += 1

    print("armdoc, per fault window")
    ok = True
    for (at, d, name, _, want), got in zip(PLAN, seen):
        good = bool(want & got)
        ok &= good
        print(f"  t={at:>2}-{at + d:<2}s {name:<8} expect {'/'.join(sorted(want)):<34} {'named' if good else 'MISSED'}   saw {sorted(got)}")
    print(f"  outside the windows: {sorted(clean_seen) or 'nothing flagged'}")

    def score(t_, q_):
        tr = Trajectory(np.array(t_), np.array(q_), list(NAMES), "pipeline")
        m = tl_metrics.analyze(tr)
        return m["normalized_jerk"], m["max_jerk_norm"], m["sparc"]

    cj, cm, cs = score(clean_t, clean_q)
    fj, fm, fs = score(rec_t, rec_q)
    print("\ntrajlens, clean motion vs what the stack received")
    print(f"  normalized jerk  {cj:10.1f}  ->  {fj:10.1f}  (nan: trajlens gives no value for this stream)")
    print(f"  max jerk norm    {cm:10.1f}  ->  {fm:10.1f}")
    print(f"  SPARC            {cs:10.2f}  ->  {fs:10.2f}")
    worse = fm > 5 * cm
    ok &= worse
    print(f"  fault stream is rougher: {'yes' if worse else 'NO'}")

    te, ee = np.array(rec_t), np.abs(np.array(rec_e))
    d = {"t": te, "f_axial": ee, "force": ee, "_kind": "measured"}
    m = ft_metrics.analyze(d, ft_metrics.Params(contact_n=50.0))
    print("\nforcetrace, elbow effort as a force channel (proxy, N*m read as N)")
    print(f"  peak {m['peak_force_n']:.0f}, time over 50: {m['time_in_contact_s']:.1f} s, "
          f"first at t={m['first_contact_t']}  (squeeze window is t=40-46 s)")
    ok &= m["first_contact_t"] is not None and 39.5 <= m["first_contact_t"] <= 41.0
    print("\nPIPELINE", "OK" if ok else "FAILED")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
