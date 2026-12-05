import numpy as np, json
out={}
rng=np.random.default_rng(7)
# (a) cuantizacion |x|^(3/4) - 0.0946 sobre Laplaciana
x=rng.laplace(0,1.0,2_000_000)
def q(x,delta,off):
    a=np.abs(x)/delta
    i=np.floor(a**0.75-off+0.5)   # nint
    i=np.maximum(i,0)
    return np.sign(x)*i**(4/3)*delta
res={}
for delta in (0.25,0.5,1.0):
    m0=np.mean((x-q(x,delta,0.0))**2); m1=np.mean((x-q(x,delta,0.0946))**2)
    mu=np.mean((x-np.round(x/delta)*delta)**2)
    res[str(delta)]={'mse_off0':m0,'mse_0946':m1,'reduccion_pct':100*(1-m1/m0),'mse_uniforme':mu}
out['mse']=res
# mejor offset
offs=np.linspace(-0.1,0.25,36); d=0.5
mses=[np.mean((x-q(x,d,o))**2) for o in offs]
out['mejor_offset']=float(offs[int(np.argmin(mses))])
# error relativo por amplitud (compresion 3/4)
a=np.linspace(0.5,60,2000); d=1.0
step=np.array([ (np.floor((v/d)**.75+0.5+1e-12)+0.5)**(4/3)-(np.floor((v/d)**.75+0.5+1e-12)-0.5)**(4/3) for v in a])
out['paso_efectivo']={'amp_1':float(step[np.argmin(abs(a-1))]),'amp_10':float(step[np.argmin(abs(a-10))]),'amp_50':float(step[np.argmin(abs(a-50))])}
# (b) busqueda de global_gain: binaria vs lineal sobre 0..255 con bits monotonos
xr=np.abs(rng.laplace(0,200,576))
def bits(gg):
    delta=2**((gg-210)/4); i=np.round((xr/delta)**.75-0.0946); i=np.maximum(i,0)
    return float(np.sum(np.log2(1+i)*2+ (i>0)))
budget=1200
def ok(gg): return bits(gg)<=budget
lo,hi=0,255; it=0
while lo<hi:
    mid=(lo+hi)//2; it+=1
    if ok(mid): hi=mid
    else: lo=mid+1
out['gg_binaria']={'gg':lo,'iter':it}
lin=next(g for g in range(256) if ok(g)); out['gg_lineal']={'gg':lin,'iter':lin+1}
json.dump(out,open('p4.json','w'),indent=1,default=float)
print(json.dumps(out,indent=1,default=float))
