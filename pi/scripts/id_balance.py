#!/usr/bin/env python3
"""Phân tích bản ghi của excite_balance.py: θ/a (cây thân xe) tại các tần số kích thích, khớp a = (g + d·s − L·s²)·θ."""
import numpy as np, sys
D=np.pi/180
FREQS=[0.9,1.2,2.0,2.5,3.0]
def load(f):
    a=np.array([[float(x) for x in l.split(",")[1:14]] for l in open(f) if l.startswith("I,")])
    t=a[:,0]; th=a[:,1]*D; gy=a[:,3]*D; x=(a[:,5]+a[:,6])/2/15670.6; r=a[:,8]
    return t,th,gy,x,r,a
def frf(f, show=True):
    t,th,gy,x,r,a=load(f)
    i0=np.argmax(np.abs(r)>1e-4); ts=t[i0]+2.0
    m=(t>=ts)&(t<ts+30.0)
    tt=t[m]; v=np.gradient(x,t)[m]; acc=np.gradient(np.gradient(x,t),t)[m]
    out=[]
    for fr in FREQS:
        E=np.exp(-2j*np.pi*fr*(tt-ts))
        R=np.mean(r[m]*E); TH=np.mean(th[m]*E); A=np.mean(acc*E); GY=np.mean(gy[m]*E); V=np.mean(v*E)
        # độ tin cậy: so với nhiễu ở tần số lân cận (±0.05 Hz, không kích thích)
        nz=np.mean([abs(np.mean(th[m]*np.exp(-2j*np.pi*(fr+d)*(tt-ts)))) for d in (-0.05,0.05,-0.15,0.15)])
        out.append((fr,TH/A,V/R,abs(TH)/max(nz,1e-12),GY/(2j*np.pi*fr*TH)))
    if show:
        print(" f Hz | θ/a (rad per m/s²) | pha  | SNR θ | v/v_lệnh      | gyro/(jωθ)")
        for fr,G,T,snr,gq in out:
            print("%5.1f | %.4f            | %4.0f° | %5.1f | %.2f∠%4.0f°   | %.2f∠%3.0f°"%(fr,abs(G),np.degrees(np.angle(G)),snr,abs(T),np.degrees(np.angle(T)),abs(gq),np.degrees(np.angle(gq))))
    return out
if __name__=="__main__":
    f=sys.argv[1]; t,th,gy,x,r,a=load(f)
    print("tilt max %.1f°, bão hoà %.1f%%, trôi %.1f cm"%(np.abs(th).max()/D,((a[:,7].astype(int)&4)>0).mean()*100,(x.max()-x.min())*100))
    frf(f)
    meas={fr:1/G for fr,G,_,snr,_ in frf(f, show=False)}
    best=None
    for L_ in np.linspace(0.06,0.2,141):
        for d_ in np.linspace(0,4,161):
            e=sum(abs(9.81+1j*2*np.pi*fr*d_+L_*(2*np.pi*fr)**2-v)**2 for fr,v in meas.items())
            if best is None or e<best[0]: best=(e,L_,d_)
    print("Khớp: L = %.3f m, d = %.2f (lần đo 09/12/2026: L 0,10, d ~1,2). d lớn = giảm chấn âm, cần Kd > d nhiều."%best[1:])
