import csv
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties

root=Path(__file__).resolve().parent
rows=list(csv.DictReader((root.parent/'stair_20270101_161943.csv').open(encoding='utf8')))
plt.rcParams.update({'font.family':FontProperties(fname='C:/Windows/Fonts/msyh.ttc').get_name(),'axes.unicode_minus':False})
fig,axes=plt.subplots(4,2,figsize=(14,10),sharex='col',layout='constrained')
for j,(start,end) in enumerate(((101190,101736),(152592,153443))):
    rs=[r for r in rows if start<=int(r['ms'])<=end]
    d={k:np.array([float(r[k]) for r in rs]) for k in rs[0] if k!='version'}
    t=d['ms']-start
    a=axes[:,j]
    a[0].set_title(['第一轮 · 跟踪故障','第二轮 · 接触超时'][j])
    a[0].plot(t,np.degrees(d['pitch_down']),label='俯仰角')
    a[0].plot(t,np.degrees((d['angle_l']+d['angle_r'])/2),label='平均腿角')
    a[0].plot(t,np.degrees(d['angle_ref']),label='腿角参考')
    a[0].set_ylabel('角度 (°)')
    a[1].plot(t,1000*d['forward'],label='控制积分')
    a[1].plot(t,1000*d['raw_forward_m'],label='原惯性积分')
    a[1].plot(t,1000*d['transfer_margin_m'],label='转移余量')
    a[1].set_ylabel('估计距离 (mm)')
    a[2].plot(t,d['kf_dx'],label='kf_dx')
    a[2].plot(t,(d['left_mps']+d['right_mps'])/2,label='轮速均值')
    a[2].plot(t,d['motion_valid']*.4,label='速度一致标志 ×0.4')
    a[2].set_ylabel('速度 (m/s)')
    a[3].plot(t,d['stance_l_nm'],label='左支撑反馈差')
    a[3].plot(t,d['stance_r_nm'],label='右支撑反馈差')
    a[3].axhline(1,color='gray',ls=':')
    a[3].set_ylabel('力矩差 (N·m)')
    a[3].set_xlabel('接触后时间 (ms)')
    for x in a:
        x.grid(alpha=.2)
        x.legend(loc='best',fontsize=8,ncol=3)
fig.suptitle('两轮 ST07 接触阶段对照',fontsize=15)
fig.savefig(root/'timeline.png',dpi=160)
