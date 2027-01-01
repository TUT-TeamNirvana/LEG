"""Generate plots from the user's MN01 hand-moved leg recording."""
import csv
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties

root=Path(__file__).resolve().parent
rows=list(csv.DictReader((root.parent/'manual_20270101_165358.csv').open(encoding='utf8')))
d={k:np.array([float(r[k]) if r[k] else np.nan for r in rows]) for k in rows[0] if k!='version'}
t=(d['ms']-d['ms'][0])/1000
plt.rcParams.update({'font.family':FontProperties(fname='C:/Windows/Fonts/msyh.ttc').get_name(),'axes.unicode_minus':False})
fig,ax=plt.subplots(4,1,figsize=(11,10),sharex=True,layout='constrained')
for q in ax:q.grid(alpha=.2);q.axvline(23.3,color='#777',ls=':');q.axvline(24.28,color='#a42',ls=':');q.set_xlim(22.8,26.5)
ax[0].plot(t,np.degrees(d['world_angle_r']),label='右腿世界角')
ax[0].plot(t,np.degrees(d['pitch_down']),label='车身低头')
ax[0].set_ylabel('角度 (°)')
ax[1].plot(t,d['length_r']*1000,label='右腿')
ax[1].plot(t,d['length_l']*1000,label='左腿')
ax[1].axhline(320,color='#888',ls=':',label='自动长腿目标')
ax[1].axhline(210,color='#b33',ls=':',label='自动短腿目标')
ax[1].set_ylabel('腿长 (mm)')
for k,name in [('q_ra','右前'),('q_rb','右后')]:ax[2].plot(t,d[k],label=name)
ax[2].set_ylabel('原始编码角 (rad)')
for k,name in [('torque_ra','右前反馈'),('torque_rb','右后反馈'),('support_proxy_r','半差')]:ax[3].plot(t,d[k],label=name)
ax[3].set_ylabel('力矩 (N·m)');ax[3].set_xlabel('采集后时间 (s)')
for q in ax:q.legend(loc='best',ncol=3,fontsize=8)
fig.suptitle('手动右腿动作 | 输出为零，阶段按时间推断',fontsize=15)
fig.savefig(root/'timeline.png',dpi=160)
fig,ax=plt.subplots(figsize=(9,7),layout='constrained')
mask=(t>=23.25)&(t<=26.2)
sc=ax.scatter(np.degrees(d['world_angle_r'][mask]),1000*d['length_r'][mask],c=t[mask],s=12,cmap='viridis')
targets=[(.787,320,'接触目标'),(1.65,320,'后摆'),(1.72,320,'后抬'),(1.77,210,'收腿'),(1.39,210,'落轮')]
for a,l,name in targets:ax.scatter(np.degrees(a),l,marker='x',s=80,color='#ba3720');ax.annotate(name,(np.degrees(a),l),xytext=(5,5),textcoords='offset points')
ax.axhline(150,color='#b33',ls=':',label='原腿长诊断阈值')
ax.set_xlabel('右腿世界角 (°)');ax.set_ylabel('右腿长度 (mm)');ax.grid(alpha=.2);ax.legend()
fig.colorbar(sc,ax=ax,label='采集后时间 (s)')
ax.set_title('右腿手动轨迹与当前目标点')
fig.savefig(root/'trajectory.png',dpi=160)
