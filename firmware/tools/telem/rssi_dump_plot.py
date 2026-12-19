"""Record 'R <us> <dBm>' lines from board 1, regrid like rssi_heading.cpp, plot."""
import sys, time, serial, numpy as np
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
port, secs, out = sys.argv[1], float(sys.argv[2]), sys.argv[3]
s = serial.Serial(port, 115200, timeout=0.2); s.dtr = True; s.rts = True
s.reset_input_buffer()
t0 = time.time(); ts, rs, sq, stat = [], [], [], []
buf = b""
while time.time() - t0 < secs:
    buf += s.read(65536)
    *lines, buf = buf.split(b"\n")
    for ln in lines:
        p = ln.split()
        if len(p) in (3, 4) and p[0] == b"R":
            try: ts.append(int(p[1])); rs.append(int(p[2])); sq.append(int(p[3]) if len(p) == 4 else -1)
            except ValueError: pass
        elif p[:1] == [b"D"]: stat.append(ln.decode(errors="replace"))
ts = np.array(ts, dtype=np.int64); rs = np.array(rs, dtype=float)
print(f"raw frames {len(ts)} in {secs:.0f} s -> {len(ts)/secs:.0f}/s; last stats: {stat[-1] if stat else 'none'}")
if len(ts) < 10: sys.exit("too few frames")
t = (ts - ts[0]) / 1e6
sq = np.array(sq); dt = np.diff(ts)
if (sq >= 0).all():
    ds = np.diff(sq); gaps = dt > 5000
    print(f"seq loss overall {int((ds-1)[ds>0].sum())} of {sq[-1]-sq[0]} sent ({100*(ds-1)[ds>0].sum()/max(1,sq[-1]-sq[0]):.1f} %)")
    print(f"during the {gaps.sum()} gaps >5 ms: {int((ds[gaps]-1).sum())} seq numbers skipped vs {int(gaps.sum())} if the dongle had simply paused;"
          f" gaps where seq jumped by >1: {int((ds[gaps]>1).sum())}, gaps with seq continuous: {int((ds[gaps]==1).sum())}")
print(f"inter-arrival us: median {np.median(dt):.0f} p90 {np.percentile(dt,90):.0f} max {dt.max()} ; rssi min/mean/max {rs.min():.0f}/{rs.mean():.1f}/{rs.max():.0f}")
# regrid exactly like onRecv: linear interpolation onto a 100 us grid, restart on >100 ms gap
GRID = 100; gt, gv = [], []
head = ts[0]; gt.append(head); gv.append(rs[0])
for i in range(1, len(ts)):
    if ts[i] - ts[i-1] > 100000 or ts[i] <= ts[i-1]:
        head = ts[i]; gt.append(head); gv.append(rs[i]); continue
    target = head + GRID; span = ts[i] - ts[i-1]
    while target <= ts[i]:
        gt.append(target); gv.append(rs[i-1] + (rs[i] - rs[i-1]) * (target - ts[i-1]) / span); head = target; target += GRID
gt = (np.array(gt) - ts[0]) / 1e6; gv = np.round(np.array(gv))
fig, ax = plt.subplots(3, 1, figsize=(14, 10))
ax[0].plot(t, rs, ".", ms=2, label="raw frames"); ax[0].set_ylabel("RSSI [dBm]"); ax[0].set_title(f"raw beacon RSSI at the robot, {len(ts)/secs:.0f} frames/s, {secs:.0f} s"); ax[0].grid(alpha=.3)
ax[1].plot(gt, gv, lw=0.6, label="100 us grid (what the SAD sees)"); ax[1].set_ylabel("RSSI [dBm]"); ax[1].legend(loc="upper left"); ax[1].grid(alpha=.3)
mid = t[-1] / 2; m = (t > mid) & (t < mid + 0.3); mg = (gt > mid) & (gt < mid + 0.3)
ax[2].plot(t[m], rs[m], "o", ms=3, label="raw"); ax[2].step(gt[mg], gv[mg], where="post", lw=0.8, label="grid"); ax[2].set_xlabel("s"); ax[2].set_ylabel("RSSI [dBm]"); ax[2].set_title("300 ms zoom"); ax[2].legend(loc="upper left"); ax[2].grid(alpha=.3)
plt.tight_layout(); plt.savefig(out, dpi=90); print("saved", out)
np.savetxt(out.replace(".png", ".csv"), np.c_[ts, rs, sq], fmt="%d", delimiter=",", header="ts_us,rssi_dbm,seq", comments="")
