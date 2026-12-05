# P1: banco polifasico (Eq. 1 de la guia) con prototipo PROVISIONAL (Kaiser), no normativo.
import numpy as np, json
from numpy import kaiser; from scipy.signal import freqz
from scipy.optimize import minimize

def proto(fc, beta):
    n=np.arange(512)
    h=np.sinc(2*fc*(n-255.5))*2*fc*kaiser(512,beta)
    return h

def C_from_h(h):
    q=(np.arange(512)//64)
    return h*((-1.0)**q)

def analysis(x, C):
    """Eq. (1): FIFO de 512, 32 muestras nuevas por paso. Devuelve S[t,m]."""
    nt=len(x)//32
    X=np.zeros(512); S=np.zeros((nt,32))
    k=np.arange(64); m=np.arange(32)
    M=np.cos((2*m[:,None]+1)*(k[None,:]-16)*np.pi/64)
    for t in range(nt):
        X[32:]=X[:-32]; X[:32]=x[32*t:32*t+32][::-1]
        Z=C*X
        Y=Z.reshape(8,64).sum(0)
        S[t]=M@Y
    return S

def direct(x,h):
    """Filtrado directo con h_m[n]=h[n]cos((2m+1)(n-16)pi/64) y diezmado por 32."""
    n=np.arange(512); nt=len(x)//32
    S=np.zeros((nt,32))
    xp=np.concatenate([np.zeros(511),x])
    for m in range(32):
        hm=h*np.cos((2*m+1)*(n-16)*np.pi/64)
        y=np.convolve(xp,hm)[511:511+len(x)]
        S[:,m]=y[31::32][:nt]
    return S

def synthesis(S, C, D):
    nt=S.shape[0]; V=np.zeros(1024); out=np.zeros(nt*32)
    i=np.arange(64); k=np.arange(32)
    N=np.cos((16+i[:,None])*(2*k[None,:]+1)*np.pi/64)
    for t in range(nt):
        V[64:]=V[:-64]; V[:64]=N@S[t]
        U=np.zeros(512)
        for a in range(8):
            U[64*a:64*a+32]=V[128*a:128*a+32]
            U[64*a+32:64*a+64]=V[128*a+96:128*a+128]
        W=U*D
        out[32*t:32*t+32]=W.reshape(16,32).sum(0)
    return out

def ser(x,y,maxd=1200):
    best=None
    N=len(x)
    for d in range(400,600):
        a=x[:N-d]; b=y[d:N]
        e=np.sum((b-a)**2); 
        if best is None or e<best[0]: best=(e,d)
    d=best[1]; a=x[300:N-d-300]; b=y[d+300:N-300]
    g=np.dot(a,b)/np.dot(a,a)
    return d, 10*np.log10(np.sum((g*a)**2)/np.sum((b-g*a)**2)), g

if __name__=="__main__":
    rng=np.random.default_rng(1)
    x=rng.standard_normal(32*400)*0.3
    # sintonia del prototipo por reconstruccion
    def cost(p):
        fc,beta=p
        if not (0.005<fc<0.0105): return 1e3
        h=proto(fc,beta); C=C_from_h(h); D=32*C
        # normalizar ganancia
        S=analysis(x[:32*200],C); y=synthesis(S,C,D)
        d,s,g=ser(x[:32*200],y); return -s
    best=None
    for fc in (0.0065,0.0070,0.0075,0.0078,0.0082,0.0086,0.0090):
        for beta in (3,4,5,6,7,8,9,10,12):
            c=cost((fc,beta))
            if best is None or c<best[0]: best=(c,fc,beta)
    print(best)
    # refinar
    r=minimize(lambda p:cost(p),[best[1],best[2]],method='Nelder-Mead',options={'xatol':1e-5,'fatol':1e-3,'maxiter':80})
    fc,beta=r.x; print(r.x,-r.fun)
    json.dump({'fc':float(fc),'beta':float(beta)},open('proto.json','w'))
