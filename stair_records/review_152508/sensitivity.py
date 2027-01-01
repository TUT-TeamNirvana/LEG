"""No-build sagittal validation. Python controller mirror, no firmware DLL."""
import os
os.environ['STAIR_PY_ONLY']='1'
import contact_review as cr
from contact_review import mj,sim,sign,r,i0,p,a,L,initial,pose,ik,R,root
from math import sin,cos,pi,acos
import numpy as np
import csv
dest=root/'stair_records'/'review_152508'
dest.mkdir(exist_ok=True)
def ease(t):
    x=min(1,max(0,t))
    return x**3*(10-15*x+6*x*x)

def run(m,h=.2,v=.344,sub=4,gas=0,slide=260,seed=None,push=.45,wait=20,land=1.39,lag=0,soft=False):
    d=mj.MjData(m)
    pose(m,d,i0)
    idx=[m.joint(g+str(k)).id for k in (0,1) for g in ('OK','OB')]
    wheels=[m.body('wheel'+str(k)).id for k in (0,1)]
    wid=[m.joint('wheel'+str(k)).id for k in (0,1)]
    d.ctrl[:]=gas
    d.qvel[0]=v
    d.qvel[2]=-r['wy'][i0]
    d.qvel[wid]=np.array([r['left_mps'][i0],r['right_mps'][i0]])/R-d.qvel[2]
    tau=initial.copy()
    applied=tau.copy()
    stage=2
    start=stable=0
    length0=L[i0]
    angle0=a[i0]
    speed=v if seed is None else seed
    dx=0.
    edge=np.clip(min(r['length_l'][i0]*sin(r['angle_l'][i0]),r['length_r'][i0]*sin(r['angle_r'][i0])),-.020,.020)
    oldL=np.array([r['length_l'][i0],r['length_r'][i0]])
    take=0
    ref=angle0
    length=length0
    tuck=0
    last=d.qvel[:2].copy()
    out=np.zeros(12)
    trace=[]
    floor=m.geom('floor').id
    step=m.geom('step').id
    for ms in range(4001):
        mj.mj_forward(m,d)
        x,z,theta=d.qpos[:3]
        rate=d.qvel[2]
        acc=sim.rot(theta)@((d.qvel[:2]-last)*1000)
        last=d.qvel[:2].copy()
        obs=np.r_[sim.raw+sign*d.qpos[idx],sign*d.qvel[idx],tau,theta,rate,acc]
        w=d.xpos[wheels][:,[0,2]]
        angles=np.arctan2(x-w[:,0],z-w[:,1])
        lengths=np.linalg.norm(w-[x,z],axis=1)
        elapsed=ms-start
        dl=1000*(lengths-oldL)
        oldL=lengths.copy()
        angle=angles.mean()
        fault=0
        ax=acc[0]*cos(theta)+acc[1]*sin(theta)
        dx+=(speed+.0005*ax)*.001
        speed+=ax*.001
        rear=max(lengths*np.sin(angles))
        hip=dx-R
        margin=hip+.08*min(speed,0)-.37*max(rear,0)
        approach_margin=hip+edge+.08*min(speed,0)-.25*max(rear,0)
        drop=max(.086933+.109*abs(theta),.257741*sin(theta)+.079178*cos(theta))
        clearance=drop-max(lengths*np.cos(angles))-R
        ba=R+min(lengths*np.cos(angles))-h-(.173-.072*angle)
        load=(applied[1::2]-applied[::2])*np.array([1,-1])
        down=(applied[::2]+applied[1::2])*np.array([-1,1])
        pred=theta+.04*rate
        level=abs(theta)<.075 and abs(pred)<.075 and abs(rate)<.8
        inside=margin>.120 and clearance>.025 and hip+.08*min(speed,0)>.235 and level
        if theta<-.2 or theta>.60 or min(lengths)<.15 or max(lengths)>.332 or abs(np.diff(angles)[0])>.16 or abs(np.diff(lengths)[0])>.025:fault=3
        if dx<-.05 or dx>.46 or (stage==4 and hip-rear>-R+.02 and clearance<0):fault=4
        nm=0.
        bias=np.zeros(4)
        used=theta
        trans=False
        if stage in (2,3):
            u=ease(ms/300)
            goal=acos((h+.086933-R)/length0)
            hold=(min(load)<=1 and ms>40) or (not take and angle>.48)
            ref=min(angle0+(goal-angle0)*u,angle+(0 if hold else .16))
            used=p[i0]*(1-u)-np.clip(2*pred+.14*rate,-.16,.16)
            if soft:
                used=p[i0]*(1-u)-np.clip(1.0*theta+.065*rate,-.09,.09)
            nm=min(ms/25,1)*np.clip(push+.20*rate+1.2*pred,push,.50)
            bias=np.array([-1,1,1,-1])*3.85*cos(ref)*ease(ms/25)+(initial-initial[[1,0,3,2]])*.5*(1-ease(ms/25))
            good=approach_margin>.006 and level and min(load)>1 and min(lengths)>.295 and speed>0 and min(lengths*np.sin(angles))>.1
            if stage==2:
                stable=stable+1 if good else 0
                trans=stable>=21
                if trans:take=1
            else:
                trans=elapsed>=wait and good and approach_margin>.010 and ba<.022
            timeout=850 if stage==2 else 450
        elif stage==4:
            u=ease(elapsed/slide)
            ref=min(angle+.30,from_a+(1.65-from_a)*u)
            length=from_l+(.320-from_l)*u
            nm=push*(1-ease(elapsed/70))
            bias=np.array([-1,1,1,-1])*3.85*cos(from_a)*(1-ease(elapsed/70))
            stable=stable+1 if inside and max(abs(angles-1.65))<.07 and max(abs(lengths-.32))<.012 and dx>.29 and elapsed>=slide else 0
            trans=stable>=36
            timeout=slide+450
        elif stage==5:
            lift=from_a+(1.72-from_a)*ease(elapsed/120)
            if inside and elapsed>=120 and min(angles)>1.68 and max(angles)<1.81:tuck=min(tuck+1,260)
            ref=lift+.05*ease(tuck/260)
            length=from_l+(.21-from_l)*ease(tuck/260)
            stable=stable+1 if inside and tuck>=260 and max(abs(angles-1.77))<.07 and max(abs(lengths-.21))<.012 and hip-rear>.015 else 0
            trans=stable>=16
            timeout=830
        else:
            goal=land
            ref=from_a+(goal-from_a)*ease(elapsed/220)
            length=.21
            stable=stable+1 if elapsed>=220 and max(abs(angles-goal))<.07 and max(abs(lengths-.21))<.012 and level and hip-rear>.04 and max(abs(drop-lengths*np.cos(angles)-R))<.014 and min(down)>2 and max(abs(dl))<.12 else 0
            trans=stable>=41
            timeout=670
        if elapsed>timeout:fault=5
        if abs(angle-ref)>.35 or abs(lengths.mean()-length)>.05 or (stage>=4 and abs(theta)>.14):fault=4
        if trans and not fault:
            stage+=1
            start=ms
            stable=0
            from_a,from_l=ref,length
        targets=[ik(k,length,ref-used) for k in (0,1)]
        delta=(np.r_[targets[0][:2],targets[1][:2]]-obs[:4]+pi)%(2*pi)-pi
        if max(abs(delta))>.55 or max(abs(obs[4:8]))>25:fault=4
        tau+=np.clip(np.clip(60*delta-1.8*obs[4:8]+bias,-22,22)-tau,-.4,.4)
        if fault or stage==7:tau[:]=0;nm=0
        applied+=(tau-applied)/(1+lag)
        d.qfrc_applied[idx]=applied*sign
        d.qfrc_applied[wid]=nm
        forces=np.zeros(6)
        top=0.
        tires=[0.,0.]
        link_load=np.zeros(6)
        for ci,c in enumerate(d.contact):
            if floor not in c.geom and step not in c.geom:continue
            env=floor if floor in c.geom else step
            name=m.geom(sum(c.geom)-env).name
            force=np.empty(6)
            mj.mj_contactForce(m,d,ci,force)
            F=force[:3]@c.frame.reshape(3,3)*(1 if c.geom[0]==env else -1)
            if name.startswith('wheel'):
                if env==floor:
                    forces[int(name[-1])]+=F[2]
                    forces[2]+=F[0]
                else:
                    forces[3]+=F[0]
                    if c.pos[2]>=h-.002:
                        top+=F[2]
                        tires[int(name[-1])]+=F[2]
            elif env==step:
                forces[4 if name.startswith('body') else 5]+=F[2]
                if not name.startswith('body'):
                    link_load[['OK','OB','EA','BA','CD','KW'].index(name[:2])]+=F[2]
        trace.append([ms,theta,x,z,d.subtree_com[1,0],*forces,nm,angles.mean(),ref,lengths.mean(),stage,fault,max(abs(d.efc_pos[:12])),*w[:,1],max(abs(tau)),*link_load,dx,margin,clearance,ba,load[0],load[1],take,rate,w[0,0],w[1,0],top,*down,*tires,approach_margin])
        if fault or stage==7:break
        mj.mj_step(m,d,nstep=sub)
    return np.array(trace),lengths

header='ms,pitch,hip_x,hip_z,com_x,left_N,right_N,floor_Fx,wall_Fx,body_Fz,link_Fz,wheel_nm,angle,ref,length,stage,fault,closure,wheel_zL,wheel_zR,peak_tau,OK,OB,EA,BA,CD,KW,dx,margin,gap,ba,load_l,load_r,transfer,rate,wx_l,wx_r,top_N,down_l,down_r,top_l,top_r,transfer_margin'

rows=list(csv.DictReader((dest.parent/'stair_20270101_152508_combined.csv').open()))
m=sim.model(200)
with (dest/'sensitivity.csv').open('w',newline='') as f:
    writer=csv.writer(f)
    writer.writerow('run,v,seed,lag,soft,end_ms,stage,fault,first_transfer,theta_min_deg,theta_max_deg,max_rate,max_mean_length_mm,hip_max_mm,first_BA,peak_tau,end_L_mm,end_R_mm'.split(','))
    for case,rs in enumerate([rows[:445],rows[445:]],1):
        r=cr.r={k:np.array([float(row[k]) for row in rs]) for k in rs[0] if k!='version'}
        i0=np.flatnonzero(r['stage']==2)[0]
        p=cr.p=r['pitch_down']
        a=(r['angle_l']+r['angle_r'])/2
        L=(r['length_l']+r['length_r'])/2
        initial=np.array([r['cmd'+j][i0] for j in '3421'])
        seed=r['filtered_speed'][i0]
        for v in (seed,r['kf_dx'][i0]):
            for lag in (0,5,10):
                for soft in (False,True):
                    y,last=run(m,v=v,seed=seed,lag=lag,soft=soft)
                    t=y[y[:,15]<=3]
                    def first(v):
                        return int(y[v,0][0]) if np.any(v) else -1
                    writer.writerow([case,round(v,3),round(seed,3),lag,int(soft),*map(int,y[-1,[0,15,16]]),
                        first(y[:,33]>0),*np.round([np.degrees(min(t[:,1])),np.degrees(max(t[:,1])),
                        max(abs(t[:,34])),1000*max(t[:,14]),1000*max(t[:,2]),first(y[:,24]>1),max(t[:,20]),*last*1000],3)])
                    f.flush()
