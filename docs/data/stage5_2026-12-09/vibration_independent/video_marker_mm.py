import numpy as np, glob, os
from scipy import signal
import sys
S = sys.argv[1]  # scratch dir holding npz/ (extract_bag.py) and vid/ (track_video.py)
print("video | marker0 / marker1 displacement, 6-15 Hz band: rms mm, p99 |mm| ; 0.5-6 Hz band rms mm | spectral peak Hz in 5-20 Hz (m0 v, m1 v)")
for p in sorted(glob.glob(S+'/vid/*.npz')):
    v=np.load(p); fps=float(v['fps']); c=v['corners'][:,:2]
    side=np.nanmedian(np.linalg.norm(c[:,:,0]-c[:,:,1],axis=-1),axis=0)/36.0  # px/mm per marker (foreshortened: lower bound on mm)
    cen=c.mean(2); n=len(cen); t=np.arange(n)
    out=[];pk=[]
    for m in range(2):
        xy=cen[:,m].copy()
        for k in range(2):
            ok=np.isfinite(xy[:,k]); xy[:,k]=np.interp(t,t[ok],xy[ok,k])
        hb=signal.sosfiltfilt(signal.butter(3,[6,15],btype='band',fs=fps,output='sos'),xy,axis=0)/side[m]
        lb=signal.sosfiltfilt(signal.butter(3,[0.5,6],btype='band',fs=fps,output='sos'),xy,axis=0)/side[m]
        mag=np.hypot(hb[:,0],hb[:,1]); out.append("%.2f %.2f ; %.2f"%(np.sqrt((mag**2).mean()),np.percentile(mag,99),np.sqrt((lb**2).sum(1).mean())))
        f,P=signal.welch(xy[:,1],fs=fps,nperseg=512,detrend='linear'); sel=(f>5)&(f<20); pk.append(f[sel][np.argmax(P[sel])])
    print(os.path.basename(p)[:-4],'|',' / '.join(out),'| %.1f %.1f'%tuple(pk))
