"""Pure Python closed-chain geometry for the RM26 nominal assembly branch."""
from math import acos, atan2, sin, cos, pi
from cmath import rect, phase

def inverse(k,l,theta):
    side=2*k-1
    bend=side*acos((l*l-.185**2-.225**2)/(2*.185*.225))
    alpha=theta-atan2(.225*sin(bend),.185+.225*cos(bend))
    phi=alpha+bend
    A=rect(.085,alpha)+rect(.103,phi)
    beta=2*phase(A)-alpha
    return alpha,beta,phi

def sample(k,mm,theta,v):
    l=mm*.001
    alpha,beta,phi=inverse(k,l,theta)
    offsets=(.89200589622,-1.21599598678) if k else (.62047230003,-5.58160353735)
    for j,angle in enumerate((alpha,beta)):
        v[j]+= (angle-offsets[j]-v[j]+pi)%(2*pi)-pi
    # Invert d(q1,q2)/d(L,theta), whose second column is [1,1].
    up=inverse(k,l+1e-6,theta)
    dn=inverse(k,l-1e-6,theta)
    da,db=[((up[i]-dn[i]+pi)%(2*pi)-pi)/2e-6 for i in (0,1)]
    w=rect(l,theta)
    for i,(rad,tan) in enumerate(((1,-db),(-1,da))):
        j=(rect(rad,theta)+1j*w*tan)/(da-db)
        v[i+2],v[i+4]=j.real,j.imag
    E,K=rect(85,alpha),rect(185,alpha)
    ec=rect(50,phi+(2*k-1)*2.70526034059)
    for i,node in enumerate((0j,E,K,rect(85,beta),E+rect(103,phi),E+ec,K+ec,w*1000)):
        v[6+2*i],v[7+2*i]=node.real,node.imag
    return 0
