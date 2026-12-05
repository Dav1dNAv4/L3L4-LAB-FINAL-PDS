import numpy as np, json
from scipy.optimize import least_squares
from p1 import *
n=np.arange(512)
wp=np.linspace(0,np.pi/32,160)
ws=np.linspace(np.pi/32*1.12,np.pi,500)
Ep=np.exp(-1j*np.outer(wp,n)); Ew=np.exp(-1j*np.outer(np.pi/32-wp,n)); Es=np.exp(-1j*np.outer(ws,n))
def h_of(p):
    return np.concatenate([p,p[::-1]])
def res(p,wst):
    h=h_of(p)
    a=np.abs(Ep@h)**2+np.abs(Ew@h)**2-1
    s=np.abs(Es@h)*wst
    return np.concatenate([a,s,[ (np.sum(h)-1)*5 ]])
h0=proto(0.0078,9); p0=h0[:256]
best=None
for wst in (3,10,30):
    r=least_squares(res,p0,args=(wst,),method='trf',max_nfev=60)
    p0=r.x
    h=h_of(p0); C=C_from_h(h); rng=np.random.default_rng(1); x=rng.standard_normal(32*300)*0.3
    S=analysis(x,C); y=synthesis(S,C,32*C)
    print(wst,r.cost,ser(x,y))
np.save('h_opt.npy',h_of(p0))
