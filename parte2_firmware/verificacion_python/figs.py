import numpy as np, json, matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from scipy import signal
import p1, p3, p89
plt.rcParams.update({'font.size':9,'axes.grid':True,'grid.alpha':.3,'figure.dpi':120,'savefig.bbox':'tight'})
GU='#7A1830'; NA='#D66600'; GR='#555555'
F='/home/claude/work/m417/figs/'; R={}
# ---- P2a: Bark y Tq
f=np.logspace(np.log10(20),np.log10(20000),600)
z=13*np.arctan(0.00076*f)+3.5*np.arctan((f/7500)**2)
fk=f/1000; Tq=3.64*fk**-0.8-6.5*np.exp(-0.6*(fk-3.3)**2)+1e-3*fk**4
fig,ax=plt.subplots(1,2,figsize=(7.2,2.6))
ax[0].semilogx(f,z,color=GU); ax[0].set_xlabel('f [Hz]'); ax[0].set_ylabel('z [Bark]'); ax[0].set_title('(a) Tasa de bandas críticas, Ec. (2)')
ax[1].semilogx(f,Tq,color=GU); ax[1].set_ylim(-10,80); ax[1].set_xlabel('f [Hz]'); ax[1].set_ylabel('T_q [dB SPL]'); ax[1].set_title('(b) Umbral absoluto, Ec. (3)')
fig.tight_layout(); fig.savefig(F+'p2_bark_tq.pdf'); plt.close(fig)
i3k=np.argmin(abs(f-3500)); R['p2']={'z_20Hz':float(z[0]),'z_20kHz':float(z[-1]),'Tq_min_dB':float(Tq.min()),'f_Tq_min':float(f[np.argmin(Tq)]),'Tq_at_1k':float(np.interp(1000,f,Tq)),'Tq_at_20k':float(Tq[-1])}
# ---- P1: prototipo
h=np.load('h_opt.npy'); C=p1.C_from_h(h)
w=np.linspace(0,np.pi,16384); n=np.arange(512)
H=np.exp(-1j*np.outer(w,n))@h; Hd=20*np.log10(abs(H)+1e-12)
fs=44100.0
fig,ax=plt.subplots(1,2,figsize=(7.2,2.8))
ax[0].plot(w/np.pi*fs/2/1000,Hd,color=GU); ax[0].set_xlim(0,3); ax[0].set_ylim(-120,5); ax[0].set_xlabel('f [kHz]'); ax[0].set_ylabel('|H| [dB]'); ax[0].set_title('(a) Prototipo h[n] (512 coef.)')
for m in range(32):
    Hm=np.exp(-1j*np.outer(w,n))@(h*np.cos((2*m+1)*(n-16)*np.pi/64)); ax[1].plot(w/np.pi*fs/2/1000,20*np.log10(abs(Hm)+1e-12)+0*m,lw=.7,color=GU if m%2==0 else NA)
ax[1].set_ylim(-80,10); ax[1].set_xlim(0,22.05); ax[1].set_xlabel('f [kHz]'); ax[1].set_ylabel('|H_m| [dB]'); ax[1].set_title('(b) 32 subbandas superpuestas')
fig.tight_layout(); fig.savefig(F+'p1_proto_bandas.pdf'); plt.close(fig)
# metricas
wsb=w[Hd<=Hd.max()-3]; 
f3=w[np.where(Hd>=Hd.max()-3)[0][-1]]
fstop=np.pi/32*1.12
att=Hd[w>=fstop].max()
# transicion: de -3 dB a -60 dB
i3=np.where(Hd>=-3)[0][-1]; i60=np.where(Hd>=-60)[0][-1]
tw=(w[i60]-w[i3])/np.pi*fs/2
# cruce de bandas adyacentes
Hm0=np.exp(-1j*np.outer(w,n))@(h*np.cos(1*(n-16)*np.pi/64)); Hm1=np.exp(-1j*np.outer(w,n))@(h*np.cos(3*(n-16)*np.pi/64))
d=20*np.log10(abs(Hm0)+1e-12)-20*np.log10(abs(Hm1)+1e-12); k=np.argmin(abs(d[100:2000]))+100
R['p1c']={'att_stop_dB':float(att),'ancho_transicion_Hz_3a60dB':float(tw),'cruce_adyacentes_dB':float(20*np.log10(abs(Hm0[k]))-20*np.log10(abs(Hm0).max())),'f_cruce_Hz':float(w[k]/np.pi*fs/2),'ancho_banda_Hz':fs/2/32}
# (d) tonos
nsa=44100*2; t=np.arange(nsa)/fs; tones={'1 kHz':np.sin(2*np.pi*1000*t),'5 kHz':np.sin(2*np.pi*5000*t),'10.5 kHz':np.sin(2*np.pi*10500*t)}
tones['suma']=sum(tones.values())/3
fig,ax=plt.subplots(1,4,figsize=(7.4,2.2),sharey=True); R['p1d']={}
for a,(k,xx) in zip(ax,tones.items()):
    S=p1.analysis(xx[:32*600],C); E=np.sum(S[40:]**2,0); Ed=10*np.log10(E/E.max()+1e-15)
    a.stem(range(32),np.maximum(Ed,-120),bottom=-120,basefmt=' ',linefmt=GU,markerfmt='o'); a.set_title(k); a.set_xlabel('subbanda m'); a.set_ylim(-120,5)
    R['p1d'][k]={'max_m':int(np.argmax(E)),'fuga_adyacentes_dB':float(10*np.log10(np.sort(E)[-2]/E.max())) if k!='suma' else None}
ax[0].set_ylabel('Energía [dB rel.]'); fig.tight_layout(); fig.savefig(F+'p1_tonos.pdf'); plt.close(fig)
# (e) retardo y SER
rng=np.random.default_rng(1); x=rng.standard_normal(32*400)*0.3
S=p1.analysis(x,C); y=p1.synthesis(S,C,32*C); d,sr,g=p1.ser(x,y)
R['p1e']={'retardo':int(d),'SER_dB':float(sr),'ganancia':float(g),'retardo_teorico':481}
# P1a conteo operaciones
R['p1a']={'directo_mult_por_muestra':32*512/32,'polifasico_mult_por_muestra':(512+32*64)/32,'razon':(32*512/32)/((512+32*64)/32)}
tdir=32*512/32  # 512 por muestra de entrada (32 filtros x 512 / 32 muestras)
# ---- P3
fig,ax=plt.subplots(1,2,figsize=(7.2,2.6))
for t_,nm,c in ((0,'larga',GU),(1,'inicio',NA),(3,'parada',GR)): ax[0].plot(p3.win(t_),label=nm,color=c)
ax[0].plot(np.arange(6,18),p3.wshort(),'--',color='k',label='corta (1.ª de 3)'); ax[0].set_xlabel('n'); ax[0].set_ylabel('w[n]'); ax[0].legend(fontsize=7); ax[0].set_title('(a) Ventanas de la norma (36 muestras)')
seq=[0,0,1,2,2,3,0,0]; xx,yy=p3.run(seq); ax[1].semilogy(range(18,18*len(seq)),abs(yy[18:18*len(seq)]-xx[18:18*len(seq)])+1e-17,color=GU)
ax[1].set_xlabel('n'); ax[1].set_ylabel('|error|'); ax[1].set_title('(b) Reconstrucción L,L,I,C,C,P,L,L'); fig.tight_layout(); fig.savefig(F+'p3_ventanas.pdf'); plt.close(fig)
# ---- P4
p4=json.load(open('p4.json')); ds=sorted(p4['mse2'],key=float)
fig,ax=plt.subplots(1,2,figsize=(7.2,2.6))
dv=[float(k) for k in ds]
ax[0].plot(dv,[p4['mse2'][k]['off0'] for k in ds],'o-',color=GR,label='umbral 0.5')
ax[0].plot(dv,[p4['mse2'][k]['off0946'] for k in ds],'s-',color=GU,label='umbral 0.5946 (−0.0946)')
ax[0].plot(dv,[p4['mse2'][k]['nn'] for k in ds],'^--',color=NA,label='vecino más cercano'); ax[0].set_xlabel('Δ (laplaciana, escala 1)'); ax[0].set_ylabel('ECM en el dominio reconstruido'); ax[0].legend(fontsize=7); ax[0].set_title('(a) ECM según el umbral')
a=np.linspace(0.5,60,2000); i=np.floor(a**.75+.5); st=(i+.5)**(4/3)-np.maximum(i-.5,0)**(4/3); ax[1].plot(a,st,color=GU); ax[1].set_xlabel('|x|/Δ'); ax[1].set_ylabel('paso efectivo / Δ'); ax[1].set_title('(b) Paso efectivo de la compresión 3/4'); fig.tight_layout(); fig.savefig(F+'p4_cuantizacion.pdf'); plt.close(fig)
# ---- P9 EQ
fs=44100.0; ww=np.logspace(np.log10(20),np.log10(20000),1500); fig,ax=plt.subplots(1,2,figsize=(7.2,2.8))
for name,g,c in (('graves +12 dB',(12,0,0),GU),('medios −12 dB',(0,-12,0),NA),('agudos +12 dB',(0,0,12),GR),('(+6,−6,+6)',(6,-6,6),'k')):
    sos=p89.eq_sos(g,fs); _,Hh=signal.sosfreqz(sos,ww*2*np.pi/fs); ax[0].semilogx(ww,20*np.log10(abs(Hh)),label=name,color=c)
for fq in (200,1000,8000): ax[0].axvline(fq,color='k',lw=.5,ls=':')
ax[0].set_xlabel('f [Hz]'); ax[0].set_ylabel('|H| [dB]'); ax[0].legend(fontsize=6.5); ax[0].set_title('(a) Cascada a f_s = 44.1 kHz')
wq=np.linspace(0.01,0.995*np.pi,500)
for f0_,c_,l_ in ((8000,GU,'f0 = 8 kHz (Nyquist): plana'),(7500,GR,'f0 = 7.5 kHz'),(6000,NA,'f0 = 6 kHz')):
    b_,a_=p89.rbj('hs',f0_,16000.0,.7071,12); _,Hq=signal.freqz(b_,a_,wq); ax[1].plot(wq/np.pi*8000,20*np.log10(abs(Hq)),color=c_,label=l_); ax[1].set_xlabel('f [Hz]'); ax[1].set_ylabel('|H| [dB]'); ax[1].legend(fontsize=7); ax[1].set_title('(b) High-shelf a f_s = 16 kHz'); fig.tight_layout(); fig.savefig(F+'p9_eq.pdf'); plt.close(fig)
# ---- P10
p10=json.load(open('p10.json')); rr=np.linspace(0.01,0.995,300)
fig,ax=plt.subplots(1,2,figsize=(7.2,2.5))
ax[0].plot(rr,-10*np.log10(2*(1-rr)),color=GU,label='a = 1 (IMA)'); ax[0].plot(rr,-10*np.log10(1-rr**2),color=NA,label='a = ρ1 (óptimo)'); ax[0].axvline(.5,color='k',ls=':')
for nm,mk in (('voz16k','o'),('voz44k','s'),('musica44k','^')): ax[0].plot(p10[nm]['rho1'],p10[nm]['Gp_a1_db'],mk,color='k',ms=4)
ax[0].set_ylim(-5,25); ax[0].set_xlabel('ρ1'); ax[0].set_ylabel('G_p [dB]'); ax[0].legend(fontsize=7); ax[0].set_title('(a) Ganancia de predicción')
x=(__import__('p10').voz(16000,1,1)); y=__import__('p10').dec(__import__('p10').enc(x))[:len(x)]
ax[1].plot(x[:3000],lw=.5,color=GR,label='original'); ax[1].plot((x.astype(int)-y)[:3000],lw=.5,color=GU,label='error'); ax[1].set_xlabel('n'); ax[1].set_ylabel('amplitud'); ax[1].legend(fontsize=7); ax[1].set_title('(b) ADPCM, voz sintética 16 kHz'); fig.tight_layout(); fig.savefig(F+'p10_adpcm.pdf'); plt.close(fig)
# ---- P13
p13=json.load(open('p13.json')); pts=np.array(p13['rd_wavelet_db2'])
fig,ax=plt.subplots(1,2,figsize=(7.2,2.6))
ax[0].plot(pts[:,1],pts[:,2],'o-',color=GU,label='DWT db2 + umbral + Q uniforme + entropía')
v=p10['voz16k']; ax[0].plot(4.0554,v['snr_db'],'s',color=NA,label='IMA ADPCM (4.06 b/muestra)'); ax[0].set_xlabel('bits por muestra'); ax[0].set_ylabel('SNR [dB]'); ax[0].legend(fontsize=7); ax[0].set_title('(a) Tasa-distorsión, voz sintética 16 kHz')
dn=p13['denoise']; keys=['snr_ruidoso','dwt_haar','dwt_haar_d1d2','dwt_db2','dwt_db2_d1d2','lpf_2000']; lab=['ruidosa','Haar\n(d1-d5)','Haar\n(d1-d2)','db2\n(d1-d5)','db2\n(d1-d2)','LPF\n2 kHz']
ax[1].bar(range(6),[dn[k] for k in keys],color=[GR,GU,GU,NA,NA,'k']); ax[1].set_xticks(range(6)); ax[1].set_xticklabels(lab,fontsize=6.5); ax[1].set_ylabel('SNR [dB]'); ax[1].set_title('(b) Reducción de ruido, señal sintética'); fig.tight_layout(); fig.savefig(F+'p13_wavelet.pdf'); plt.close(fig)
json.dump(R,open('figs.json','w'),indent=1,default=float); print(json.dumps(R,indent=1,default=float))
