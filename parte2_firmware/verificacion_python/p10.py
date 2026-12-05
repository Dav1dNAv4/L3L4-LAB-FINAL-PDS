import numpy as np, json, struct, subprocess, os
IDX=[-1,-1,-1,-1,2,4,6,8]*2
STEP=[7,8,9,10,11,12,13,14,16,17,19,21,23,25,28,31,34,37,41,45,50,55,60,66,73,80,88,97,107,118,130,143,157,173,190,209,230,253,279,307,337,371,408,449,494,544,598,658,724,796,876,963,1060,1166,1282,1411,1552,1707,1878,2066,2272,2499,2749,3024,3327,3660,4026,4428,4871,5358,5894,6484,7132,7845,8630,9493,10442,11487,12635,13899,15289,16818,18500,20350,22385,24623,27086,29794,32767]
def enc(pcm):
    n=len(pcm); nb=-(-n//505); pcm=np.concatenate([pcm,np.zeros(nb*505-n,np.int16)]).astype(int)
    out=bytearray(); index=0
    for b in range(nb):
        x=pcm[b*505:(b+1)*505]; pred=int(x[0])
        out+=struct.pack('<hBB',pred,index,0); codes=[]
        for s in x[1:]:
            step=STEP[index]; diff=int(s)-pred; c=0
            if diff<0: c=8; diff=-diff
            t=step
            if diff>=t: c|=4; diff-=t
            t>>=1
            if diff>=t: c|=2; diff-=t
            t>>=1
            if diff>=t: c|=1
            vp=((2*(c&7)+1)*step)>>3
            pred+= -vp if c&8 else vp; pred=max(-32768,min(32767,pred))
            index=max(0,min(88,index+IDX[c])); codes.append(c)
        for g in range(63):
            w=0
            for k in range(8): w|=codes[8*g+k]<<(4*k)
            out+=struct.pack('<I',w)
    return bytes(out)
def dec(buf):
    out=[]
    for b in range(len(buf)//256):
        blk=buf[b*256:(b+1)*256]; pred,index,_=struct.unpack('<hBB',blk[:4]); out.append(pred)
        index=min(index,88)
        for n in range(504):
            c=(blk[4+n//2]>>(4*(n&1)))&15; step=STEP[index]; vp=((2*(c&7)+1)*step)>>3
            pred+= -vp if c&8 else vp; pred=max(-32768,min(32767,pred)); index=max(0,min(88,index+IDX[c])); out.append(pred)
    return np.array(out,np.int16)
def wav_adpcm(path,blocks,fs,nsamples):
    nb=len(blocks)//256; fmt=struct.pack('<HHIIHHHH',0x0011,1,fs,fs*256//505,256,4,2,505)
    fact=struct.pack('<I',nsamples)
    body=b'WAVE'+b'fmt '+struct.pack('<I',len(fmt))+fmt+b'fact'+struct.pack('<I',4)+fact+b'data'+struct.pack('<I',len(blocks))+blocks
    open(path,'wb').write(b'RIFF'+struct.pack('<I',len(body))+body)
def snr(x,y): x=x.astype(float); y=y.astype(float); return 10*np.log10(np.sum(x**2)/np.sum((x-y)**2))
def segsnr(x,y,L=256):
    x=x.astype(float); y=y.astype(float); v=[]
    for i in range(0,len(x)-L,L):
        a=x[i:i+L]; b=y[i:i+L]; e=np.sum((a-b)**2)
        if np.sum(a**2)>0 and e>0: v.append(10*np.log10(np.sum(a**2)/e))
    return float(np.mean(v))
def voz(fs,seg,seed):
    rng=np.random.default_rng(seed); n=int(fs*seg); e=rng.standard_normal(n)
    from scipy import signal
    b,a=signal.butter(2,[200/(fs/2),3400/(fs/2)],'band'); x=signal.lfilter(b,a,e)
    env=np.abs(np.sin(2*np.pi*3*np.arange(n)/fs))**1.5*0.9+0.05
    f0=120+30*np.sin(2*np.pi*0.7*np.arange(n)/fs); ph=2*np.pi*np.cumsum(f0)/fs
    h=sum(np.sin(k*ph)/k for k in range(1,12)); h=signal.lfilter(b,a,h)
    y=(0.6*x/np.std(x)+1.4*h/np.std(h))*env; y=y/np.max(abs(y))*0.7
    return (y*32767).astype(np.int16)
def musica(fs,seg,seed):
    rng=np.random.default_rng(seed); n=int(fs*seg); t=np.arange(n)/fs; y=np.zeros(n)
    for f,a in ((220,.3),(277.2,.25),(329.6,.25),(440,.2),(880,.1),(1760,.05),(3520,.03)): y+=a*np.sin(2*np.pi*f*t)
    y*= (0.6+0.4*np.sin(2*np.pi*0.5*t)); y+=0.01*rng.standard_normal(n); y=y/np.max(abs(y))*0.7
    return (y*32767).astype(np.int16)
def rho1(x): x=x.astype(float); x-=x.mean(); return float(np.dot(x[1:],x[:-1])/np.dot(x,x))
if __name__=="__main__":
    out={}; os.makedirs('/tmp/ad',exist_ok=True)
    cases={'voz16k':(voz(16000,8,1),16000),'musica44k':(musica(44100,8,2),44100),'voz44k':(voz(44100,8,3),44100)}
    for name,(x,fs) in cases.items():
        x.tofile('/tmp/ad/%s.raw'%name)
        bp=enc(x); y=dec(bp)[:len(x)]
        subprocess.run(['/home/claude/work/m417/c/adpcm_cli','enc','/tmp/ad/%s.raw'%name,'/tmp/ad/%s_c.bin'%name],check=True)
        bc=open('/tmp/ad/%s_c.bin'%name,'rb').read()
        subprocess.run(['/home/claude/work/m417/c/adpcm_cli','dec','/tmp/ad/%s_c.bin'%name,'/tmp/ad/%s_c.raw'%name],check=True)
        yc=np.fromfile('/tmp/ad/%s_c.raw'%name,np.int16)[:len(x)]
        wav_adpcm('/tmp/ad/%s.wav'%name,bp,fs,len(x))
        subprocess.run(['ffmpeg','-v','error','-y','-i','/tmp/ad/%s.wav'%name,'-f','s16le','-acodec','pcm_s16le','/tmp/ad/%s_ff.raw'%name],check=True)
        yf=np.fromfile('/tmp/ad/%s_ff.raw'%name,np.int16)[:len(x)]
        # ffmpeg como codificador, decodificado con el nuestro
        subprocess.run(['ffmpeg','-v','error','-y','-f','s16le','-ar',str(fs),'-ac','1','-i','/tmp/ad/%s.raw'%name,'-acodec','adpcm_ima_wav','-block_size','256','/tmp/ad/%s_ffenc.wav'%name],check=True)
        raw=open('/tmp/ad/%s_ffenc.wav'%name,'rb').read(); i=raw.find(b'data'); dsz=struct.unpack('<I',raw[i+4:i+8])[0]; data=raw[i+8:i+8+dsz]
        yd=dec(data)[:len(x)]
        out[name]={'fs':fs,'n':len(x),'bloques':len(bp)//256,'bytes':len(bp),'ratio_pcm':2*len(x)/len(bp),
          'py_eq_c_bytes':bp==bc,'py_eq_c_pcm':bool(np.array_equal(y,yc)),'nuestro_eq_ffmpeg_dec':bool(np.array_equal(y,yf)),
          'ffmpeg_enc_bytes_iguales':bool(data[:len(bp)]==bp),'ffmpeg_enc_dec_nuestro_snr':snr(x,yd),
          'snr_db':snr(x,y),'segsnr_db':segsnr(x,y),'rho1':rho1(x),
          'Gp_a1_db':float(-10*np.log10(2*(1-rho1(x)))), 'Gp_opt_db':float(-10*np.log10(1-rho1(x)**2))}
    out['razon_exacta']={'muestras_por_bloque':505,'bytes':256,'ratio':2*505/256,'bits_por_muestra':256*8/505}
    # AR(1): ganancia de IMA (a=1) segun rho1
    rng=np.random.default_rng(5); tab=[]
    for rho in (0.2,0.5,0.7,0.9,0.99):
        e=rng.standard_normal(400000); x=np.zeros_like(e)
        for n in range(1,len(e)): x[n]=rho*x[n-1]+e[n]
        d1=x[1:]-x[:-1]; dop=x[1:]-rho*x[:-1]
        tab.append({'rho':rho,'Gp_a1_teo_db':float(-10*np.log10(2*(1-rho))),'Gp_a1_med_db':float(10*np.log10(np.var(x)/np.var(d1))),
                    'Gp_opt_teo_db':float(-10*np.log10(1-rho**2)),'Gp_opt_med_db':float(10*np.log10(np.var(x)/np.var(dop)))})
    out['ar1']=tab
    json.dump(out,open('p10.json','w'),indent=1,default=float)
    print(json.dumps(out,indent=1,default=float))
