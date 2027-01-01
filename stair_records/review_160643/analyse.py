import csv
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties

root=Path(__file__).resolve().parent
rows=list(csv.DictReader(open(root.parent/'stair_20270101_160643.csv',encoding='utf8')))
rows=[r for r in rows if 141700<=int(r['ms'])<=142600]
d={k:np.array([float(r[k]) for r in rows]) for k in rows[0] if k!='version'}
t=d['ms']-141813
plt.rcParams.update({'font.family':FontProperties(fname='C:/Windows/Fonts/msyh.ttc').get_name(),'axes.unicode_minus':False})
fig,ax=plt.subplots(4,1,figsize=(11,10),sharex=True,layout='constrained')
for a in ax:
    a.axvline(550,color='#178166',ls=':')
    a.axvline(570,color='#db5726',ls=':')
    a.axvline(571,color='#a52124',ls='--')
    a.grid(alpha=.2)
    a.set_xlim(-50,650)
ax[0].plot(t,np.degrees(d['pitch_down']),label='实测低头')
ax[0].plot(t,np.degrees(d['pitch_pred']),label='预测低头')
ax[0].set_ylabel('俯仰 (°)')
ax[1].plot(t,1000*d['length_l'],label='左腿长')
ax[1].plot(t,1000*d['length_r'],label='右腿长')
ax[1].plot(t,1000*d['leg_pred_l_m'],label='左预测',alpha=.7)
ax[1].plot(t,1000*d['leg_pred_r_m'],label='右预测',alpha=.7)
ax[1].axhline(320,color='gray',ls=':')
ax[1].set_ylabel('长度 (mm)')
ax[2].plot(t,1000*d['forward'],label='积分前移')
ax[2].plot(t,1000*d['wheel_x'],label='估计轮心位置')
ax[2].plot(t,1000*d['clearance'],label='估计轮底净空')
ax[2].axhline(-43.5,color='#a52124',ls=':')
ax[2].axhline(0,color='gray',ls=':')
ax[2].set_ylabel('距离 (mm)')
ax[3].plot(t,d['support_req_l_nm'],label='左支撑需求')
ax[3].plot(t,d['support_out_l_nm'],label='左支撑输出',ls='--')
ax[3].plot(t,d['support_req_r_nm'],label='右支撑需求')
ax[3].plot(t,d['support_out_r_nm'],label='右支撑输出',ls='--')
ax[3].set_ylabel('半差 (N·m)')
ax[3].set_xlabel('接触后时间 (ms) | 绿线支撑，橙线后摆，红线故障')
for a in ax:a.legend(loc='upper left',ncol=4,fontsize=8)
fig.suptitle('ST06 上台阶过程 | 故障后控制诊断字段冻结',fontsize=14)
fig.savefig(root/'timeline.png',dpi=160)
