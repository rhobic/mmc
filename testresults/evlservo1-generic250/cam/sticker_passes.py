import sys, subprocess, json, numpy as np
vid = sys.argv[1]
W, H = 320, 180
raw = subprocess.run(['ffmpeg','-hide_banner','-loglevel','error','-i',vid,'-vf',f'scale={W}:{H},format=gray','-f','rawvideo','-'],capture_output=True).stdout
fr = np.frombuffer(raw, np.uint8).reshape(-1, H, W).astype(float)
pts = subprocess.run(['ffprobe','-v','error','-select_streams','v','-show_entries','frame=pts_time','-of','csv=p=0',vid],capture_output=True,text=True).stdout.split()
t = np.array([float(x.strip(',')) for x in pts])[:len(fr)]
# sticker at (822,548)/4 in 1280x720 -> (205,137), r ~ 20
yy, xx = np.mgrid[:H, :W]
m = (xx-205)**2 + (yy-137)**2 < 18**2
b = fr[:, m].mean(1)
# blue-ish sticker is brighter than the black drum
np.savetxt(vid.replace('.mp4','_b.csv'), np.c_[t,b], delimiter=',', fmt='%.4f')
for ti, bi in zip(t, b): print(f'{ti:6.3f} {bi:6.1f} ' + '#'*int(bi/3))
