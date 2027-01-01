"""Figures for contact_review.py. Run from project root after the simulation."""
import csv
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
plt.rcParams.update({'font.family':FontProperties(fname='C:/Windows/Fonts/msyh.ttc').get_name(),
                     'axes.unicode_minus':False,'axes.spines.top':False,'axes.spines.right':False,
                     'axes.edgecolor':'#bdc6cf','axes.labelcolor':'#30445a','text.color':'#203449',
                     'axes.prop_cycle':plt.cycler(color=['#126898','#db5726','#178166','#8347af'])})
b=Path('stair_records/review_204141')
rows=list(csv.DictReader(open(b.parent/'stair_20261230_204141.csv')))
r={k:np.array([float(row[k]) for row in rows]) for k in rows[0] if k!='version'}
t=r['ms']-r['ms'][r['stage']==2][0]
p=r['pitch_down']
a=(r['angle_l']+r['angle_r'])/2
c=(t>=0)&(t<=376)
def panel(title):
    fig,ax=plt.subplots(4,1,figsize=(11,10),layout='constrained')
    fig.suptitle(title,fontsize=16,fontweight='bold')
    for h in ax:h.grid(True,alpha=.20)
    return fig,ax
def finish(fig,axes,name):
    for h in axes:
        h.legend(loc='upper left',ncol=4,fontsize=9,framealpha=.85)
        h.margins(x=.01,y=.16)
    fig.savefig(b/(name+'.png'),dpi=165)
fig,ax=panel('实车  |  200 mm 台阶 · KNN 触发为 0 ms · 376 ms 跟踪保护卸力')
for h in ax[:3]:
    h.axvspan(267,376,color='#feeada',alpha=.65)
    h.axvline(376,ls=':',color='#ac3925')
for lab,y in zip(['实测低头','40 ms 预测','逆解采用','参考'],[p,r['pitch_pred'],r['pitch_used'],r['pitch_ref']]):
    ax[0].plot(t[c],np.degrees(y[c]),label=lab)
ax[0].set_ylabel('俯仰 (°)')
ax[0].axhline(23,color='gray',ls=':',lw=1)
e=a-r['angle_ref']
diff=p-r['pitch_used']
for lab,y in zip(['世界腿角误差','俯仰差','相对腿角残差'],[e,diff,e-diff]):
    ax[1].plot(t[c],y[c],label=lab)
ax[1].axhline(.35,ls=':',label='保护线',color='#ac3925')
ax[1].set_ylabel('角度 (rad)')
for k,lab in zip(['support_tau_left_nm','support_tau_right_nm','preload_left_nm','preload_right_nm'],['左反馈半差','右反馈半差','左偏置绝对值','右偏置绝对值']):
    ax[2].plot(t[c],abs(r[k][c]) if 'preload' in k else r[k][c],label=lab)
ax[2].set_ylabel('力矩 (N·m)')
ax[2].set_xlabel('接触后时间 (ms)   |   浅橙色为参考冻结区间')
mask=t>=0
ax[3].plot(t[mask],np.degrees(p[mask]),label='实测俯仰')
ax[3].axvline(376,color='#ac3925',ls=':',label='卸力')
ax[3].axhline(0,color='gray',ls=':')
ax[3].set_ylabel('俯仰 (°)')
ax[3].set_xlabel('接触后时间 (ms)   |   正值为低头')
finish(fig,ax,'measured')
fig,ax=panel('自由车身仿真  |  0.344 m/s · 200 mm 台阶 · 下两图为长腿限进度方案')
for name,lab in [('current','当前控制'),('floor_push','只加前推下限'),('level','缩短 50 mm'),('paced','长腿限进度')]:
    y=np.genfromtxt(b/(name+'_0.344_0.8_0_4.csv'),delimiter=',',names=True)
    ax[0].plot(y['ms'],np.degrees(y['pitch']),label=lab)
    ax[1].plot(y['ms'],1000*y['com_x'],label=lab)
ax[0].set_ylabel('低头 (°)')
ax[1].set_ylabel('质心位置 (mm)')
ax[1].axhline(0,ls=':',color='gray')
for k,lab in zip(['left_N','right_N','BA','body_Fz'],['左轮地面','右轮地面','BA 连杆组','车体']):
    ax[2].plot(y['ms'],y[k],label=lab)
ax[2].set_ylim(-5,115)
ax[2].set_ylabel('竖向支承 (N)')
for k,lab in zip(['floor_Fx','wall_Fx'],['地面水平力','立面水平力']):
    ax[3].plot(y['ms'],y[k],label=lab)
ax[3].set_ylim(-65,65)
ax[3].set_ylabel('水平力 (N)')
for h in ax:
    h.axvline(159,color='#178166',ls=':')
    h.axvline(255,color='#ac3925',ls=':')
ax[3].set_xlabel('时间 (ms)   |   绿线 159 ms 质心越棱，红线 255 ms 轮载持续下降。力图截去瞬态峰值。')
finish(fig,ax,'simulation')
