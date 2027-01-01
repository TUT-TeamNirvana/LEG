from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
plt.rcParams.update({'font.family':FontProperties(fname='C:/Windows/Fonts/msyh.ttc').get_name(),'axes.unicode_minus':False,
'axes.spines.top':False,'axes.spines.right':False,'axes.edgecolor':'#9eafc5','text.color':'#203449',
'axes.prop_cycle':plt.cycler(color=['#126898','#db5726','#178166','#8347af'])})
dest=Path(__file__).resolve().parent
fig,plots=plt.subplots(5,2,figsize=(14,13),layout='constrained',sharex='col')
fig.suptitle('两轮上台阶实测  |  以 KNN 触发为 0 ms，低头为正',fontsize=18,fontweight='bold')
import csv,numpy as np
b=Path('stair_records')
rr=list(csv.DictReader(open(b/'stair_20270101_152508_combined.csv')))
def get(rs):
 d={k:np.array([float(x[k]) for x in rs]) for k in rs[0] if k!='version'}
 globals().update(d)
 t=ms-ms[stage==2][0]
 i0=np.where(stage==2)[0][0]; j=np.where(stage==9)[0][0]
 c=stage==2; w=(t>=26)&c
 p=np.degrees(pitch_down);rate=-wy
 a=(angle_l+angle_r)/2
 xl=length_l*np.sin(angle_l)*1000;xr=length_r*np.sin(angle_r)*1000
 gate=gate_mask.astype(int)
 sl=(cmd4-cmd3)/2;sr=(cmd2-cmd1)/2
 swl=(cmd4+cmd3)/2;swr=-(cmd2+cmd1)/2
 return locals()
for run,rs in enumerate([rr[:445],rr[445:]],1):
 globals().update(get(rs))
 def ix(x):return abs(t-x).argmin()
 def show(vs,times):
  for x in times: print(*[round(float(y[ix(x)]),3) for y in [t]+vs])
 print('RUN',run,'t',t[j],t[-1])
 import sys
 sys.path.insert(0,'tests/stair_sim')
 from planar_ik import sample
 raw=np.zeros((len(t),4));qerr=np.zeros_like(raw)
 for i in np.where(c)[0]:
  for k in range(2):
   v=[0]*22
   sample(k,length_ref[i]*1000,-np.pi/2+(1-2*k)*(angle_ref[i]-pitch_used[i]),v)
   for m,num in enumerate(('34','21')[k]):
    er=(v[m]-d['q'+num][i]+np.pi)%(2*np.pi)-np.pi
    qerr[i,int(num)-1]=er
    raw[i,int(num)-1]=60*er-1.8*d['dq'+num][i]+(1-2*m)*(preload_left_nm if k==0 else preload_right_nm)[i]
 clip=np.clip(raw,-22,22)
 rsup=(clip[:,1]-clip[:,0])/2;lsup=(clip[:,3]-clip[:,2])/2
 rrot=-(clip[:,1]+clip[:,0])/2;lrot=(clip[:,3]+clip[:,2])/2
 def spans(m):
  ids=np.flatnonzero(m&c)
  return [(int(t[h[0]]),int(t[h[-1]])) for h in np.split(ids,np.where(np.diff(ids)>1)[0]+1) if len(h)]
 dt=np.r_[np.diff(t),0]
 axes=plots[:,run-1]
 axes[0].set_title(['第一轮  ·  297 ms 右腿超长','第二轮  ·  222 ms 后仰越界'][run-1],fontsize=14)
 x=c|(t==t[j])
 def curves(n,lab,mask,*lines):
  h=axes[n];h.set_ylabel(lab)
  for name,v in lines:h.plot(t[mask],v[mask],label=name,lw=1.7)
  h.axvline(0,ls=':',color='#778899')
  h.axvline(t[j],color='#ac3925',ls='--')
  h.grid(alpha=.19)
  h.legend(ncol=3,loc='upper left',fontsize=9,framealpha=.85)
  h.margins(y=.22)
  h.set_xlim(-50,t[j]+3)
 curves(0,'俯仰 (°)',t<=t[j],('实测',p),('40 ms 预测',np.degrees(pitch_pred)))
 axes[0].axhline(-np.degrees(.2),color='#ac3925',ls=':')
 curves(1,'腿长 (mm)',t<=t[j],('左腿',length_l*1000),('右腿',length_r*1000),('目标',np.where(c,length_ref*1000,np.nan)))
 axes[1].axhline(332,color='#ac3925',ls=':')
 curves(2,'右腿支撑半差 (N·m)',c,('变化率限制前估算',rsup),('指令',sr),('反馈',support_tau_right_nm))
 curves(3,'右腿摆动半和 (N·m)',c,('变化率限制前估算',rrot),('指令',swr),('反馈',swing_tau_right_nm))
 curves(4,'距离 (mm)',c,('积分髋位',1000*hip_x_m),('转移余量',1000*transfer_margin_m),('两侧较小髋轮间距',np.minimum(xl,xr)))
 axes[4].axhline(100,ls=':',color='#178166')
 axes[4].axhline(6,ls=':',color='#db5726')
 axes[4].set_xlabel('相对触发时间 (ms)   |   红色虚线为保护时刻')
 with (dest/f'run{run}.csv').open('w',newline='') as f:
  out=csv.writer(f)
  out.writerow('t_ms,pitch_deg,pitch_rate,pred_deg,L_mm,R_mm,hip_mm,transfer_mm,xL_mm,xR_mm,gate_mask,world_err,relative_err,stance_req_L,stance_cmd_L,stance_fb_L,stance_req_R,stance_cmd_R,stance_fb_R,swing_req_L,swing_cmd_L,swing_fb_L,swing_req_R,swing_cmd_R,swing_fb_R,cmd_wheel_nm,left_nm,right_nm,pre_slew_1,pre_slew_2,pre_slew_3,pre_slew_4'.split(','))
  out.writerows(np.round(np.column_stack([t,p,rate,np.degrees(pitch_pred),length_l*1000,length_r*1000,hip_x_m*1000,transfer_margin_m*1000,xl,xr,gate,world_error_rad,relative_error_rad,lsup,sl,support_tau_left_nm,rsup,sr,support_tau_right_nm,lrot,swl,swing_tau_left_nm,rrot,swr,swing_tau_right_nm,contact_wheel_mNm*.001,left_forward_nm,right_forward_nm,clip])[c],6))
fig.savefig(dest/'contact.png',dpi=155)
