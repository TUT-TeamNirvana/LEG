"""Offline 200 mm contact study. Run from project root. No MCU or flash access."""
from pathlib import Path
import csv, ctypes as ct
import numpy as np
import dynamics as sim
from dynamics import mj, R, s, host
from math import sin,cos,atan2,pi

root=Path(__file__).resolve().parents[2]
dest=root/'stair_records'/'review_204141'
dest.mkdir(exist_ok=True)
rows=list(csv.DictReader((dest.parent/'stair_20261230_204141.csv').open()))
r={k:np.array([float(row[k]) for row in rows]) for k in rows[0] if k!='version'}
i0=np.flatnonzero(r['stage']==2)[0]
t=r['ms']-r['ms'][i0]
p=r['pitch_down']
a=(r['angle_l']+r['angle_r'])/2
L=(r['length_l']+r['length_r'])/2
q=np.stack([r['q'+j] for j in '3421'],axis=1)
initial=np.array([r['cmd'+j][i0] for j in '3421'])
sign=np.array([1,1,-1,-1])
if host is not None:
    host.seed_contact.argtypes=[ct.c_double]*3
    host.seed_contact.restype=None

def ik(k,l,a_rel):
    b=(ct.c_double*22)(*sim.raw[2*k:2*k+2])
    if s.lib.sample(k,1000*l,-pi/2+(1-2*k)*a_rel,b):raise ValueError('IK')
    return np.array(b)

def pose(m,d,i):
    d.qpos[:3]=[0,0,p[i]]
    for k,side in enumerate('lr'):
        b=ik(k,r['length_'+side][i],r['angle_'+side][i]-p[i])
        n=b[6:].reshape(8,2)*[2*k-1,1]*.001
        angles={}
        for g,u,v,par in [('OK',0,2,None),('OB',0,3,None),('EA',1,4,'OK'),('BA',3,4,'OB'),('CD',5,6,'EA'),('KW',2,7,'OK')]:
            def orient(x):
                dx,dz=x[v]-x[u]
                return atan2(dz,dx)
            delta=orient(sim.nodes[k])-orient(n)
            angles[g]=delta
            d.joint(g+str(k)).qpos[0]=(delta-angles.get(par,0)+pi)%(2*pi)-pi
    mj.mj_forward(m,d)
    w=np.array([d.body('wheel'+str(k)).xpos.copy() for k in (0,1)])
    d.qpos[:2]=[-R-w[:,0].max(),R-w[:,2].min()]
    mj.mj_forward(m,d)

def replay(m):
    d=mj.MjData(m)
    idx=[m.joint(g+str(k)).id for k in (0,1) for g in ('OK','OB')]
    fixed=np.vstack(sim.clouds['body'])
    out=[]
    for i in np.flatnonzero((t>=0)&(t<=376)):
        pose(m,d,i)
        x,z,_=d.qpos[:3]
        # Assume the foremost wheel still touches the wall and the lower wheel the floor.
        plate=fixed@sim.rot(p[i])+[x,z]
        err=np.max(abs((sim.raw+sign*d.qpos[idx]-q[i]+pi)%(2*pi)-pi))
        rel=r['angle_ref'][i]-r['pitch_used'][i]
        goal=np.concatenate([ik(k,r['length_ref'][i],rel)[:2] for k in (0,1)])
        out.append([t[i],x,z,d.subtree_com[1,0],plate[plate[:,0]>=0,1].min()-.200,err,
                    max(abs(d.efc_pos[:12])),a[i]-r['angle_ref'][i],p[i]-r['pitch_used'][i],
                    *((goal-q[i]+pi)%(2*pi)-pi)])
    np.savetxt(dest/'geometry.csv',out,delimiter=',',header='ms,hip_x,hip_z,com_x,body_gap,q_error,closure,world_err,coupling,e3,e4,e2,e1',comments='')
    print('replay',np.array(out)[-1],np.max(np.array(out)[:,5:7],axis=0))

def run(m,mode,v=.344,sub=4,gas=0,push=.25,T=500,kp=.35,kd=.09,shorten=.05):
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
    host.begin(200,v,tau)
    host.seed_contact(p[i0],a[i0],L[i0])
    last=d.qvel[:2].copy()
    out=np.zeros(12)
    trace=[]
    floor=m.geom('floor').id
    step=m.geom('step').id
    for ms in range(851):
        mj.mj_forward(m,d)
        x,z,theta=d.qpos[:3]
        rate=d.qvel[2]
        acc=sim.rot(theta)@((d.qvel[:2]-last)*1000)
        last=d.qvel[:2].copy()
        obs=np.r_[sim.raw+sign*d.qpos[idx],sign*d.qvel[idx],tau,theta,rate,acc]
        w=d.xpos[wheels][:,[0,2]]
        angles=np.arctan2(x-w[:,0],z-w[:,1])
        lengths=np.linalg.norm(w-[x,z],axis=1)
        if mode in ('current','floor_push'):
            host.tick(ms,obs,out)
            tau=out[:4].copy()
            nm=out[11]
            if mode=='floor_push' and out[4]==2:nm=max(nm,push*min(ms/25,1))
            ref=out[7]
        else:
            # Offline alternative. Advance hip relative to wheels, not by pitching the body.
            u=min(ms/T,1)
            f=u**3*(10-15*u+6*u*u)
            length=L[i0]-shorten*f
            final=np.arccos((.2+sim.support(0)[0]*.001-R)/(L[i0]-shorten))
            ref=a[i0]+(final-a[i0])*f
            if mode=='paced':
                ref=min(ref,angles.mean()+.16)
            target=ref-p[i0]*(1-f)+np.clip(kp*theta+kd*rate,-.16,.16)
            goals=[ik(k,length,target) for k in (0,1)]
            delta=(np.r_[goals[0][:2],goals[1][:2]]-obs[:4]+pi)%(2*pi)-pi
            bias=-np.r_[goals[0][4:6],goals[1][4:6]]*35*cos(ref)
            cmd=60*delta-1.8*obs[4:8]+bias
            tau+=np.clip(np.clip(cmd,-22,22)-tau,-.4,.4)
            nm=min(ms/25,1)*np.clip(push+.20*rate+1.2*(theta+.04*rate),push,.50)
            out[4:6]=[2,0]
            if theta<-.2 or theta>.60 or min(lengths)<.15 or max(lengths)>.332 or abs(np.diff(angles)[0])>.16 or abs(np.diff(lengths)[0])>.025: out[4:6]=[9,3]
            if abs(angles.mean()-ref)>.35 or abs(lengths.mean()-length)>.05 or max(abs(delta))>.55 or max(abs(obs[4:8]))>25:out[4:6]=[9,4]
        d.qfrc_applied[idx]=tau*sign
        d.qfrc_applied[wid]=nm
        forces=np.zeros(6)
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
                else:forces[3]+=F[0]
            elif env==step:
                forces[4 if name.startswith('body') else 5]+=F[2]
                if not name.startswith('body'):
                    link_load[['OK','OB','EA','BA','CD','KW'].index(name[:2])]+=F[2]
        trace.append([ms,theta,x,z,d.subtree_com[1,0],*forces,nm,angles.mean(),ref,lengths.mean(),*out[4:6],max(abs(d.efc_pos[:12])),*w[:,1],max(abs(tau)),*link_load])
        if out[4]>=7:break
        mj.mj_step(m,d,nstep=sub)
    return np.array(trace)

header='ms,pitch,hip_x,hip_z,com_x,left_N,right_N,floor_Fx,wall_Fx,body_Fz,link_Fz,wheel_nm,angle,ref,length,stage,fault,closure,wheel_zL,wheel_zR,peak_tau,OK,OB,EA,BA,CD,KW'
def summary(y):
    def first(mask,n=1):
        it=np.flatnonzero(np.convolve(mask.astype(int),np.ones(n),mode='valid')>=n)
        return int(it[0]) if len(it) else -1
    cross=first(y[:,4]>=0,10)
    loss=first(y[:,5:7].min(axis=1)<1,10)
    end=cross+1 if cross>=0 else len(y)
    pre=y[:end]
    return [len(y)-1,int(y[-1,16]),round(np.degrees(y[:,1]).min(),2),round(np.degrees(y[:,1]).max(),2),
            round(1000*y[:,4].max(),1),cross,loss,first(y[:,9]>5,10),round(np.degrees(abs(pre[:,1])).max(),2),
            round(np.mean(pre[:,7]>0)*100,1),round(pre[:,7].mean(),2),round(pre[:,8].mean(),2),round(1000*y[:,17].max(),3)]
def coast(m):
    # Reconstruct fault posture, varying the unknown horizontal position.
    # Raise the hip just enough to clear all rigid contacts. Release without
    # motors; stop before interpreting out-of-range linkage motion as valid.
    idx=np.flatnonzero(r['stage']==9)[0]
    with (dest/'coast.csv').open('w',newline='') as f:
        wr=csv.writer(f)
        wr.writerow('offset_mm,vx,ms,pitch_deg,hip_x,hip_z,com_x,min_length,min_wheel_z,contact_x'.split(','))
        for dx in [0,-.04,-.08]:
            for vx in [0,.15]:
                d=mj.MjData(m)
                pose(m,d,idx)
                d.qpos[0]+=dx
                lo,hi=d.qpos[1],d.qpos[1]+.12
                for _ in range(20):
                    d.qpos[1]=(lo+hi)/2
                    mj.mj_forward(m,d)
                    if any(c.dist< -1e-6 for c in d.contact):lo=d.qpos[1]
                    else:hi=d.qpos[1]
                d.qpos[1]=hi
                d.qvel[0]=vx
                d.qvel[2]=-r['wy'][idx]
                for ms in range(601):
                    mj.mj_forward(m,d)
                    w=np.array([d.body('wheel'+str(k)).xpos[[0,2]] for k in (0,1)])
                    length=min(np.linalg.norm(w-d.qpos[:2],axis=1))
                    support=[c.pos[0] for c in d.contact if m.geom('step').id in c.geom]
                    wr.writerow([round(dx*1000),vx,ms,np.degrees(d.qpos[2]),*d.qpos[:2],d.subtree_com[1,0],length,w[:,1].min(),min(support,default=np.nan)])
                    if length<.15 or abs(d.qpos[2])>1.5:break
                    mj.mj_step(m,d,nstep=4)

def main():
    with (dest/'cases.csv').open('w',newline='') as f:
        writer=csv.writer(f)
        writer.writerow('case,mode,v,mu,gas,sub,push,T,kp,kd,shorten,end_ms,fault,min_deg,max_deg,max_com_mm,cross_ms,loss_ms,body_ms,pre_deg,positive_pct,avg_floor_N,avg_wall_N,closure_mm'.split(','))
        for mu,gas,sub in [(.8,0,4),(.4,0,4),(1.2,0,4),(.8,40,4),(.8,0,8)]:
            m=sim.model(200,mu=mu,sub=sub)
            base=mu==.8 and gas==0 and sub==4
            if base:
                replay(m)
                coast(m)
            for v in ([.223,.344,.4] if base else [.344]):
                for mode in ['current','floor_push','level','long_level','paced']:
                    for push,T,kp,kd,shorten in [(.25,300,2.,.22,0.) if mode in ('long_level','paced') else (.25,500,.35,.09,.05)]:
                        y=run(m,mode,v,sub,gas,push,T,kp,kd,shorten)
                        tag=f'{mode}_{v}_{mu}_{gas}_{sub}'
                        z=summary(y)
                        writer.writerow([tag,mode,v,mu,gas,sub,push,T,kp,kd,shorten,*z])
                        f.flush()
                        print(tag,z,flush=True)
                        np.savetxt(dest/(tag+'.csv'),y,delimiter=',',header=header,comments='',fmt='%.8g')
if __name__=='__main__':
    try:main()
    finally:
        s.FreeLibrary(host._handle)
        s.FreeLibrary(s.lib._handle)
        s.tmp.cleanup()
