"""No-build planar CAD envelope and selected self-collision review."""
import os,csv,ctypes as ct
os.environ['STAIR_PY_ONLY']='1'
import numpy as np
import solid as s
import contacts as c
from pathlib import Path

out=Path(__file__).resolve().parents[2]/'stair_records'/'level_geometry'
out.mkdir(exist_ok=True)
def ease(t):
    t=min(1,max(0,t))
    return t*t*t*(10+t*(-15+6*t))
def pose(side,L,a):
    seed=(-1.43347076,-3.027261) if side==0 else (3.06258522,.40008256)
    b=(ct.c_double*22)(*seed)
    assert s.s.lib.sample(side,L,-np.pi/2+(1-2*side)*a,b)==0
    return s.poses(side,np.array(b[6:]).reshape(8,2)*[2*side-1,1])[0]
def gap(poly,h):
    x,z=poly.T
    values=list(z[x>=0]-h)
    for i in range(len(x)):
        j=(i-1)%len(x)
        if (x[i]>=0)!=(x[j]>=0):
            values.append(z[j]+(z[i]-z[j])*(-x[j])/(x[i]-x[j])-h)
    return min(values,default=float('inf'))
collision_cache={}
def self_pairs(side,L,a):
    ff=pose(side,L,a)
    if side not in collision_cache:
        collision_cache[side]=collision_objects(side)
    objs,pairs=collision_cache[side]
    for i,o in objs.items():o.setTransform(c.transform(ff[s.groups[i]]))
    return '|'.join(s.tag(i)+'/'+s.tag(j) for i,j in pairs
                    if s.fcl.collide(objs[i],objs[j],s.fcl.CollisionRequest(),s.fcl.CollisionResult()))
def collision_objects(side):
    main=[s.find(side,t) for t in s.keys]
    ext=[i for i in s.ids if s.side(i)==side and '减速箱_' in s.parts[i][0] and i not in main]
    objs={i:c.mesh(i) for i in main+ext}
    pairs=[]
    for i,j in s.combinations(objs,2):
        if s.groups[i]==s.groups[j] or {s.groups[i],s.groups[j]} in [{'wheel','KW'},{'rod','gas'},{'pad','rod'},{'pad','KW'}]:continue
        if min(s.xyz[i][:,2].max(),s.xyz[j][:,2].max())-max(s.xyz[i][:,2].min(),s.xyz[j][:,2].min())<0:continue
        pairs.append((i,j))
    return objs,pairs

def main():
    phases=[('swing',.787,1.65,320,320),('lift',1.65,1.72,320,320),
            ('tuck',1.72,1.77,320,210),('land',1.77,1.39,210,210)]
    with (out/'terrain.csv').open('w',newline='',encoding='utf8') as file:
        w=csv.writer(file);w.writerow('step_mm,phase,u,hip_x_mm,angle_rad,length_mm,body_gap_mm,moving_gap_mm,part,group,wheel_x_mm,wheel_bottom_mm'.split(','))
        for h in (150,200):
            for name,a0,a1,l0,l1 in phases:
                for u in np.linspace(0,1,21):
                    a=a0+(a1-a0)*ease(u);L=l0+(l1-l0)*ease(u)
                    ff=[pose(k,L,a) for k in (0,1)]
                    for hipx in (200,250,300,350,400):
                        hip=np.array([hipx,h+86.933])
                        best=[(float('inf'),None,None),(float('inf'),None,None)]
                        for i in s.ids:
                            group=s.groups[i]
                            if group=='wheel' or s.tag(i)=='LL1.0':continue
                            m,t=(np.eye(2),np.zeros(2)) if group=='body' else ff[s.side(i)][group]
                            g=gap(s.hulls[i]@m.T+t+hip,h)
                            n=0 if group=='body' else 1
                            if g<best[n][0]:best[n]=(g,s.tag(i),group)
                        wheelx=hipx-L*np.sin(a);bottom=hip[1]-L*np.cos(a)-63.5
                        w.writerow([h,name,round(u,3),hipx,round(a,6),round(L,3),round(best[0][0],3),round(best[1][0],3),best[1][1],best[1][2],round(wheelx,2),round(bottom,2)])
    with (out/'self_collision.csv').open('w',newline='',encoding='utf8') as file:
        w=csv.writer(file);w.writerow(['phase','u','length_mm','left_pairs','right_pairs'])
        for name,a0,a1,l0,l1 in phases:
            for u in np.linspace(0,1,11):
                a=a0+(a1-a0)*ease(u);L=l0+(l1-l0)*ease(u)
                w.writerow([name,round(u,2),round(L,2),self_pairs(0,L,a),self_pairs(1,L,a)])
if __name__=='__main__':main()
