"""Review of stair_20270101_171615.csv (ST09). Run from the project root:
    python -B stair_records/review_171615/analyse.py
Writes timeline.png next to this script and prints the key numbers used in the report."""
import csv
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties

R = 0.0635
root = Path(__file__).resolve().parent
rows = list(csv.DictReader((root.parent / 'stair_20270101_171615.csv').open(encoding='utf8')))
d = {k: np.array([float(r[k]) for r in rows]) for k in rows[0] if k != 'version'}
st = d['stage'].astype(int)
c = np.where(st == 2)[0]
i0, i1 = c[0], min(c[-1] + 40, len(st) - 1)          # contact + ~100 ms of fault tail
S = lambda k: d[k][i0:i1 + 1]
ms = S('ms'); t = ms - ms[0]
al, ar = S('angle_l'), S('angle_r'); ll, lr = S('length_l'), S('length_r')
a = 0.5 * (al + ar); L = 0.5 * (ll + lr)

# Kinematic hip estimate: wheel centre = motor-relative roll + leg world rotation,
# hip = wheel centre + d(L sin a). Valid only while the wheels are on the ground.
vrel = 0.5 * (-S('wheel_left_rad_s') + S('wheel_right_rad_s')) * R
da = np.gradient(a, ms * 1e-3)
v_wc = vrel + R * da
hip_v = v_wc + np.gradient(L * np.sin(a), ms * 1e-3)
dt = np.diff(ms) * 1e-3
cum = lambda v: np.concatenate([[0.], np.cumsum(0.5 * (v[1:] + v[:-1]) * dt)])
hip = cum(hip_v); kf_int = cum(S('kf_dx')); wc = cum(v_wc)
edge = np.clip(min(ll[0] * np.sin(al[0]), lr[0] * np.sin(ar[0])), -.02, .02)
rear = np.maximum(ll * np.sin(al), lr * np.sin(ar))
margin_kin = hip - R + edge - 0.25 * np.maximum(rear, 0.)
margin_raw = S('raw_forward_m') - R + edge - 0.25 * np.maximum(rear, 0.)
tc = S('transfer_checks').astype(int)
ground = np.abs(vrel) < 0.5                            # wheels not free-spinning

base = (tc & (1 | 2 | 16 | 64)) == (1 | 2 | 16 | 64)   # level, loaded, length, spread
ok = base & (margin_kin > 0) & (hip_v >= -.02) & ground & (st[i0:i1 + 1] == 2)
print('edge_offset %.4f m' % edge)
print('kinematic transfer window: %s' % (f'{t[ok][0]:.0f}-{t[ok][-1]:.0f} ms, {ok.sum()} frames' if ok.any() else 'none'))
for tt in (0, 100, 183, 250, 287, 303, 400):
    k = np.searchsorted(t, tt)
    print(f't={t[k]:4.0f}  forward={S("forward")[k]*1e3:+5.0f}  kf_int={kf_int[k]*1e3:+5.0f}  '
          f'raw={S("raw_forward_m")[k]*1e3:+5.0f}  hip_kin={hip[k]*1e3:+5.0f}  wheel_c={wc[k]*1e3:+4.0f} mm  '
          f'margin ctl/kin={S("transfer_margin_m")[k]*1e3:+5.0f}/{margin_kin[k]*1e3:+5.0f}  tc={tc[k]}')

plt.rcParams.update({'font.family': FontProperties(fname='C:/Windows/Fonts/msyh.ttc').get_name(),
                     'axes.unicode_minus': False})
fig, ax = plt.subplots(5, 1, figsize=(12, 15), sharex=True, layout='constrained')
ev = [(82, '不确定度>40mm'), (183, '间距>80mm'), (287, 'hold 冻结'), (315, '姿态失稳'), (851, '超时')]
for x in ax:
    for e, lab in ev:
        x.axvline(e, color='gray', ls=':', lw=.8)
    x.grid(alpha=.2)
for e, lab in ev:
    ax[0].text(e + 4, 52, lab, fontsize=8, rotation=90, va='top')

ax[0].plot(t, np.degrees(S('pitch_down')), label='低头角')
ax[0].plot(t, np.degrees(a), label='平均腿角 a')
ax[0].plot(t, np.degrees(S('angle_ref')), label='angle_ref')
ax[0].axhline(np.degrees(0.7907), color='k', ls='--', lw=.8, label='lean 目标 0.79 rad')
ax[0].set_ylabel('角度 (°)'); ax[0].legend(ncol=5, fontsize=8, loc='lower right')

ax[1].plot(t, 1e3 * S('forward'), lw=2, label='控制用 forward（motion_valid 才积分）')
ax[1].plot(t, 1e3 * kf_int, label='kf_dx 全程积分')
ax[1].plot(t, 1e3 * S('raw_forward_m'), label='惯性积分 raw_forward')
ax[1].plot(t[ground], 1e3 * hip[ground], label='腿运动学髋位（轮着地）')
ax[1].plot(t[ground], 1e3 * wc[ground], label='轮心位移')
ax[1].set_ylabel('接触后前移 (mm)'); ax[1].legend(fontsize=8, ncol=2)

ax[2].plot(t, 1e3 * S('transfer_margin_m'), lw=2, label='控制 transfer_margin')
ax[2].plot(t[ground], 1e3 * margin_kin[ground], label='运动学髋位重算余量')
ax[2].plot(t, 1e3 * margin_raw, label='惯性前移重算余量', alpha=.7)
ax[2].axhline(0, color='k', lw=.8)
ax[2].set_ylabel('转移余量 (mm)'); ax[2].legend(fontsize=8)

names = ['level', 'loaded', 'position_ok', 'margin>0', 'length>285', 'speed≥-0.02', 'spread>80', 'transfer']
for b in range(8):
    on = (tc >> b) & 1
    ax[3].fill_between(t, b + .1, b + .1 + .8 * on, step='post', color='tab:green' if b != 7 else 'tab:red')
ax[3].set_yticks(np.arange(8) + .5, names); ax[3].set_ylim(0, 8)
ax[3].set_title('transfer_checks 各位（绿=满足）', fontsize=10)

ax[4].plot(t, S('stance_l_nm'), label='左支撑力矩差')
ax[4].plot(t, S('stance_r_nm'), label='右支撑力矩差')
ax[4].axhline(1, color='gray', ls=':')
ax4 = ax[4].twinx()
ax4.plot(t, vrel, 'k', lw=.8, label='轮速（电机相对）m/s')
ax4.plot(t, S('kf_dx'), 'm', lw=.8, label='kf_dx m/s')
ax4.set_ylabel('m/s')
ax[4].set_ylabel('N·m'); ax[4].set_xlabel('KNN 触发后时间 (ms)')
h1, l1 = ax[4].get_legend_handles_labels(); h2, l2 = ax4.get_legend_handles_labels()
ax[4].legend(h1 + h2, l1 + l2, fontsize=8, ncol=2)
fig.suptitle('stair_20270101_171615 接触阶段：转移条件与位移估计', fontsize=14)
fig.savefig(root / 'timeline.png', dpi=140)
