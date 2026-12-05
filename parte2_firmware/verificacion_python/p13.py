import numpy as np, json, subprocess
from scipy import signal
C='/home/claude/work/m417/c/dwt_cli'
def cdwt(x,w,J=5,inv=False):
    x.astype(np.float32).tofile('/tmp/in.f32')
    subprocess.run([C,'inv' if inv else 'fwd',w,str(J),str(x.shape[-1]),'/tmp/in.f32','/tmp/out.f32'],check=True)
    return np.fromfile('/tmp/out.f32',np.float32).astype(float)
s3=np.sqrt(3); h_db2=np.array([1+s3,3+s3,3-s3,1-s3])/(4*np.sqrt(2)); h_haar=np.array([1,1])/np.sqrt(2)
def conv_level(x,h):
    """convolucion periodica: a[n]=sum h[k] x[2n+k], d[n]=sum g[k] x[2n+k], g[k]=(-1)^k h[L-1-k]"""
    L=len(h); g=np.array([(-1)**(k+1)*h[L-1-k] for k in range(L)]); n=len(x); idx=(2*np.arange(n//2)[:,None]+np.arange(L)[None,:])%n
    sh=2 if L==4 else 0
    idg=(2*np.arange(n//2)[:,None]+np.arange(L)[None,:]-sh)%n
    if L==2: g=np.array([1,-1])/np.sqrt(2)
    return x[idx]@h, x[idg]@g
def conv_dwt(x,h,J):
    out=np.zeros_like(x); m=len(x); a=x.copy(); ds=[]
    for j in range(J): a,d=conv_level(a,h); ds.append(d)
    out[:len(a)]=a; pos=len(a)
    for d in ds[::-1]: out[pos:pos+len(d)]=d; pos+=len(d)
    return out
if __name__=="__main__":
    out={}; rng=np.random.default_rng(2); x=rng.standard_normal(1024)
    for w,h in (('haar',h_haar),('db2',h_db2)):
        y=cdwt(x,w); xr=cdwt(y,w,inv=True)
        yc=conv_dwt(x,h,5)
        out[w]={'pr_max_err':float(np.max(abs(xr-x))),'energia_ratio':float(np.sum(y**2)/np.sum(x**2)),
                'vs_conv_max_abs':float(np.max(abs(y-yc))),'vs_conv_max_abs_signo':float(np.min([np.max(abs(y-yc)),np.max(abs(y+yc))]))}
        # coeficiente a coeficiente: concuerda hasta signo por nivel
        sg=[]; pos=0
        L=1024; seg=[(0,32)]; 
        p=32
        for lvl in range(5,0,-1):
            seg.append((p,p+(1024>>lvl))); p+=1024>>lvl
        out[w]['por_banda_max_abs_dif']=[float(np.min([np.max(abs(y[a:b]-yc[a:b])),np.max(abs(y[a:b]+yc[a:b]))])) for a,b in seg]
    # bandas con fs=16 kHz
    fs=16000.0; out['bandas_hz']={'d1':[fs/4,fs/2],'d2':[fs/8,fs/4],'d3':[fs/16,fs/8],'d4':[fs/32,fs/16],'d5':[fs/64,fs/32],'a5':[0,fs/64]}
    # Donoho-Johnstone en tramas de 1024 con db2, J=5, solape 50% y ventana de Hann (OLA) vs LPF lineal de Butterworth
    from numpy import hanning
    fs=16000; t=np.arange(fs*4)/fs; rng=np.random.default_rng(4)
    clean=0.5*np.sin(2*np.pi*440*t)+0.25*np.sin(2*np.pi*880*t)*(np.sin(2*np.pi*2*t)>0)
    clean+=0.6*np.exp(-((t%0.5)/0.002))*np.sin(2*np.pi*3000*t)      # transitorios
    sig=0.06
    noisy=clean+sig*rng.standard_normal(len(t))
    def snr(a,b): return 10*np.log10(np.sum(a**2)/np.sum((a-b)**2))
    def soft(d,l): return np.sign(d)*np.maximum(abs(d)-l,0)
    def den(xn,w,J=5,N=1024):
        hop=N//2; win=np.sin(np.pi*(np.arange(N)+.5)/N)   # seno: suma 1 con solape 50 % (Princen-Bradley)
        y=np.zeros(len(xn)+N); 
        for i in range(0,len(xn)-N,hop):
            f=xn[i:i+N]*1.0; c=cdwt(f,w,J); d1=c[N//2:]
            sh=np.median(abs(d1))/0.6745; lam=sh*np.sqrt(2*np.log(N))
            c2=c.copy(); c2[N>>J:]=soft(c[N>>J:],lam); r=cdwt(c2,w,J,inv=True)
            y[i:i+N]+=r*win*win if False else r*win   # analisis sin ventana; sintesis ventana (Hann^2 compensada)
        return y[:len(xn)]
    # version correcta: ventana de analisis y de sintesis seno -> suma de cuadrados =1
    def den2(xn,w,J=5,N=1024,niv=5):
        hop=N//2; win=np.sin(np.pi*(np.arange(N)+.5)/N); y=np.zeros(len(xn)+N)
        for i in range(0,len(xn)-N,hop):
            f=xn[i:i+N]*win; c=cdwt(f,w,J); sh=np.median(abs(c[N//2:]))/0.6745; lam=sh*np.sqrt(2*np.log(N))
            c[N>>niv:]=soft(c[N>>niv:],lam); y[i:i+N]+=cdwt(c,w,J,inv=True)*win
        return y[:len(xn)]
    sl=slice(2048,len(t)-2048)
    res={'snr_ruidoso':snr(clean[sl],noisy[sl])}
    for w in ('haar','db2'):
        res['dwt_'+w]=snr(clean[sl],den2(noisy,w)[sl])
        res['dwt_%s_d1d2'%w]=snr(clean[sl],den2(noisy,w,niv=2)[sl])
        res['dwt_%s_d1d2d3'%w]=snr(clean[sl],den2(noisy,w,niv=3)[sl])
    best=None
    for fc in (1000,1500,2000,3000,4000,5000):
        b,a=signal.butter(2,fc/(fs/2)); y=signal.filtfilt(b,a,noisy); s=snr(clean[sl],y[sl]); res['lpf_%d'%fc]=s
    out['denoise']=res
    # curva tasa-distorsion: umbralado + cuantizacion uniforme + entropia empirica (bits/muestra), voz sintetica 16 kHz
    from p10 import voz
    v=voz(16000,6,1).astype(float)/32768
    def rd(thr_rel,qstep,w='db2',N=1024,J=5):
        n=len(v)//N*N; cs=[]; 
        for i in range(0,n,N): cs.append(cdwt(v[i:i+N],w,J))
        cs=np.array(cs); allc=cs.copy(); lam=thr_rel; allc[abs(allc)<lam]=0
        qi=np.round(allc/qstep); rec=qi*qstep
        vals,cnt=np.unique(qi,return_counts=True); p=cnt/cnt.sum(); H=-(p*np.log2(p)).sum()
        y=np.concatenate([cdwt(r,w,J,inv=True) for r in rec]); return H, snr(v[:n],y)
    pts=[]
    for q in (0.002,0.004,0.008,0.016,0.032,0.064):
        H,s=rd(q*0.5,q); pts.append((q,float(H),float(s)))
    out['rd_wavelet_db2']=pts
    json.dump(out,open('p13.json','w'),indent=1,default=float); print(json.dumps(out,indent=1,default=float))
