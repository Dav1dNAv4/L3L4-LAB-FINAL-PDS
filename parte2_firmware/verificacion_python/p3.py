# P3: MDCT 18/6 con conmutacion de ventanas (TDAC) y mariposas de alias.
import numpy as np, json
N_LONG=18
def win(t):
    i=np.arange(36)
    if t==0: return np.sin(np.pi/36*(i+.5))
    if t==1:
        w=np.zeros(36); w[:18]=np.sin(np.pi/36*(i[:18]+.5)); w[18:24]=1; w[24:30]=np.sin(np.pi/12*(i[24:30]-18+.5)); return w
    if t==3:
        w=np.zeros(36); w[6:12]=np.sin(np.pi/12*(i[6:12]-6+.5)); w[12:18]=1; w[18:]=np.sin(np.pi/36*(i[18:]+.5)); return w
def wshort(): return np.sin(np.pi/12*(np.arange(12)+.5))
def mdct(z,N):          # Eq.(6) sin ventana: z de 2N, X de N
    n=np.arange(2*N); k=np.arange(N)
    return (np.cos(np.pi/(4*N)*(2*n[None,:]+1+N)*(2*k[:,None]+1))@z)
def imdct(X,N):
    n=np.arange(2*N); k=np.arange(N)
    return (np.cos(np.pi/(4*N)*(2*n[:,None]+1+N)*(2*k[None,:]+1))@X)
def fwd_block(z36,t):
    if t!=2: return mdct(z36*win(t),18)
    ws=wshort(); return np.concatenate([mdct(z36[6+6*j:18+6*j]*ws,6) for j in range(3)])
def inv_block(X,t):
    if t!=2: return imdct(X,18)*win(t)*(2/18)
    y=np.zeros(36); ws=wshort()
    for j in range(3): y[6+6*j:18+6*j]+=imdct(X[6*j:6*j+6],6)*ws*(2/6)
    return y
def run(seq,x=None,seed=0):
    nb=len(seq); rng=np.random.default_rng(seed)
    if x is None: x=rng.standard_normal(18*(nb+1))
    out=np.zeros(18*(nb+1))
    for b,t in enumerate(seq):
        z=x[18*b:18*b+36]; X=fwd_block(z,t); out[18*b:18*b+36]+=inv_block(X,t)
    return x,out
def err_db(x,y,a,b):
    e=y[a:b]-x[a:b]; return 10*np.log10(np.sum(e**2)/np.sum(x[a:b]**2)+1e-300)
def cond8(wa,wb):
    n=np.arange(18)
    c1=np.max(np.abs(wa[18+n]**2+wb[n]**2-1))
    c2=np.max(np.abs(wa[18+n]*wa[35-n]-wb[n]*wb[17-n]))
    return c1,c2
if __name__=="__main__":
    out={}
    # (a) TDAC con ventana seno, 20 bloques largos
    x,y=run([0]*20); out['tdac_long_db']=err_db(x,y,18,18*20)
    # escala: comprobar 2/N
    # (b) condicion (8) en fronteras legales (bloques de ventana unica)
    W={0:win(0),1:win(1),3:win(3)}
    for a,b in ((0,0),(0,1),(3,0),(3,1)):
        out['c8_%d_%d'%(a,b)]=cond8(W[a],W[b])
    # secuencias legales con cortos: reconstruccion
    seqs={'L-L-S-S-P-L':[0,0,1,2,2,3,0,0],'L-I-S-P-I-S-P-L':[0,1,2,3,1,2,3,0,0],'solo cortos largos':[0,1,2,2,2,2,3,0]}
    for k,s in seqs.items():
        x,y=run(s); out['seq_'+k]=err_db(x,y,18,18*len(s)); 
    # ilegal: larga seguida directamente de corta
    x,y=run([0,0,2,2,0,0]); out['ilegal_L-C']=err_db(x,y,18,18*5)
    # ilegal: sin parada despues de corta
    x,y=run([0,1,2,2,0,0]); out['ilegal_C-L']=err_db(x,y,18,18*5)
    # (d) mariposas
    ci=np.array([-0.6,-0.535,-0.33,-0.185,-0.095,-0.041,-0.0142,-0.0037])
    cs=1/np.sqrt(1+ci**2); ca=ci/np.sqrt(1+ci**2)
    out['bfly_cs2_ca2']=float(np.max(np.abs(cs**2+ca**2-1)))
    rng=np.random.default_rng(3); xr=rng.standard_normal(576)
    def fly(xr,sign):
        y=xr.copy()
        for s in range(1,32):
            for i in range(8):
                a=xr[18*s-1-i]; b=xr[18*s+i]
                y[18*s-1-i]=a*cs[i]+sign*b*ca[i]; y[18*s+i]=b*cs[i]-sign*a*ca[i]
        return y
    y=fly(xr,+1); z=fly(y,-1)
    out['bfly_roundtrip']=float(np.max(np.abs(z-xr)))
    out['bfly_energy_ratio']=float(np.sum(y**2)/np.sum(xr**2))
    # (e) resolucion
    fs=44100.0
    out['long']={'df_hz':fs/2/576,'dt_ms':1000*36/ (fs/ 32) *1.0}
    out['res']={'df_long_Hz':fs/2/576,'df_short_Hz':fs/2/192,'win_long_ms':1000*(512+ 36*32 -32)/fs,'granule_ms':576/fs*1000}
    json.dump(out,open('p3.json','w'),indent=1,default=float)
    for k,v in out.items(): print(k,v)
