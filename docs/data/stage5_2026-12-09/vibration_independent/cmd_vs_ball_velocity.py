import numpy as np, glob, os
from scipy import signal
import sys
S = sys.argv[1]  # scratch dir holding npz/ (extract_bag.py) and vid/ (track_video.py)
print("run | band 1.5-10 Hz: regress tilt_cmd on -ball v (best lag): gain rad/(m/s) x,y ; corr x,y ; lag ms | cmd band rms deg x,y")
for p in sorted(glob.glob(S+'/npz/*_run*.npz')):
    d=np.load(p); cmd,ball=d['cmd'],d['ball']; n=os.path.basename(p)[:-4]
    tu=np.arange(cmd[0,1],cmd[-1,1],1/60); sos=signal.butter(2,[1.5,10],btype='band',fs=60,output='sos')
    o=[]
    for i in range(2):
        c=signal.sosfiltfilt(sos,np.interp(tu,cmd[:,1],cmd[:,2+i])); 
        best=(0,0,0)
        for lag in range(0,8):
            v=signal.sosfiltfilt(sos,np.interp(tu-lag/60,ball[:,1],ball[:,4+i]))
            r=np.corrcoef(c,-v)[0,1]
            if r>best[0]: best=(r,lag,np.dot(c,-v)/np.dot(v,v))
        o.append(best+(np.degrees(c.std()),))
    print("%-12s | %.2f %.2f ; %.2f %.2f ; %d %d | %.2f %.2f"%(n,o[0][2],o[1][2],o[0][0],o[1][0],o[0][1]*17,o[1][1]*17,o[0][3],o[1][3]))
