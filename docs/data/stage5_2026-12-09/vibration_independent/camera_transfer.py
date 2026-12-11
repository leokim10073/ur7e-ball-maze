import numpy as np, glob, os
from scipy import signal
from scipy.spatial.transform import Rotation as R
import sys
S = sys.argv[1]  # scratch dir holding npz/ (extract_bag.py) and vid/ (track_video.py)
acc={}
for path in sorted(glob.glob(S+'/npz/*_run*.npz')):
    d=np.load(path); bp,st,cmd=d['bp'],d['st'],d['cmd']; n=os.path.basename(path)[:3]
    rot=R.from_quat(bp[:,5:9]); r0=R.from_quat(bp[:20,5:9]).mean(); rv=(r0.inv()*rot).as_rotvec()
    tilt=np.column_stack([rv[:,1],-rv[:,0]]); t=bp[:,1]-0.017
    tu=np.arange(cmd[0,1],cmd[-1,1],1/62.5)
    for i in range(2):
        c=np.interp(tu,t,tilt[:,i]); f_=np.interp(tu,st[:,1],st[:,2+i])
        f,Pff=signal.welch(f_,fs=62.5,nperseg=128); _,Pfc=signal.csd(f_,c,fs=62.5,nperseg=128); _,Pcc=signal.welch(c,fs=62.5,nperseg=128)
        for key in [(n,i),('all',i)]:
            a=acc.setdefault(key,[0,0,0,0]); a[0]+=Pff*len(tu);a[1]+=Pfc*len(tu);a[2]+=Pcc*len(tu)
for key,(Pff,Pfc,Pcc,_) in sorted(acc.items(),key=str):
    H=Pfc/Pff; coh=np.abs(Pfc)**2/(Pff*Pcc)
    print(key, ' '.join('%.1fHz g%.2f ph%+.0f c%.2f |'%(f[k],abs(H[k]),np.degrees(np.angle(H[k])),coh[k]) for k in range(2,34,2)))
