import numpy as np, json
from scipy import signal
import p1
out={}
# P3c: inversion de frecuencia en subbandas impares
h=np.load('h_opt.npy'); C=p1.C_from_h(h); fs=44100.0; bw=fs/2/32
def dom(S,m,fsub):
    s=S[40:,m]; sp=abs(np.fft.rfft(s*np.hanning(len(s)),8192)); return float(np.argmax(sp)/8192*fsub)
fsub=fs/32; res={}
for f,m in ((400,0),(1000,1),(1700,2),(2100,3)):
    x=np.sin(2*np.pi*f/fs*np.arange(32*1024)); S=p1.analysis(x,C)
    d0=dom(S,m,fsub); S2=S.copy(); S2[1::2,m]*=-1 if m%2==1 else 1; d1=dom(S2,m,fsub)
    res['f=%d Hz banda %d'%(f,m)]={'f_en_subbanda_Hz':d0,'tras_invertir_impares_Hz':d1,'esperado_sin_inv':(f-m*bw) if m%2==0 else ((m+1)*bw-f),'esperado_con_inv':(f-m*bw)}
out['p3c']=res
# P8d: FIR 64 (Hamming) vs biquad Butterworth, fs=16k, fc=4k
fs=16000.0; N=64
b_fir=signal.firwin(N+1,4000,window='hamming',fs=fs)       # orden 64 => 65 coeficientes
sos=signal.butter(2,4000,fs=fs,output='sos'); bb,aa=signal.butter(2,4000,fs=fs)
w=np.array([100,1000,3000,4000,5000,6000,7000.]); 
_,Hf=signal.freqz(b_fir,1,w,fs=fs); _,Hb=signal.freqz(bb,aa,w,fs=fs)
out['p8d']={'f':w.tolist(),'FIR_dB':(20*np.log10(abs(Hf))).tolist(),'IIR_dB':(20*np.log10(abs(Hb))).tolist()}
wg,gf=signal.group_delay((b_fir,[1]),w=np.array([100,1000,3000,3800]),fs=fs); wg2,gb=signal.group_delay((bb,aa),w=np.array([100,1000,3000,3800]),fs=fs)
out['p8d']['gd_f']=[100,1000,3000,3800]; out['p8d']['gd_FIR_muestras']=gf.tolist(); out['p8d']['gd_IIR_muestras']=gb.tolist()
out['p8d']['mult_por_muestra']={'FIR':65,'IIR_biquad':5}
# cabecera C
with open('/home/claude/work/m417/c/coef_p8d.h','w') as f:
    f.write('/* Generado por verif/p3c_p8d.py: fs=16 kHz, fc=4 kHz. Precision simple. */\n#ifndef COEF_P8D_H\n#define COEF_P8D_H\n')
    f.write('#define FIR64_LEN %d\nstatic const float fir64_lp4k[FIR64_LEN] = {\n'%len(b_fir))
    f.write(',\n'.join('  %.9ef'%v for v in b_fir)); f.write('\n};\n')
    f.write('/* biquad Butterworth: {b0, b1, b2, a1, a2}, H = (b0+b1 z^-1+b2 z^-2)/(1+a1 z^-1+a2 z^-2) */\n')
    f.write('static const float biq_lp4k[5] = {%s};\n#endif\n'%', '.join('%.9ef'%v for v in (bb[0],bb[1],bb[2],aa[1],aa[2])))
json.dump(out,open('p3c_p8d.json','w'),indent=1,default=float); print(json.dumps(out,indent=1,default=float))
