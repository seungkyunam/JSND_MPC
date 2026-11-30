import pickle, numpy as np
D=pickle.load(open('d.pkl','rb')); Z=np.load('ts.npz')
T0=D['/controller/mpc_diagnostics'][0][0]
t,vc,vact,ra,ma,st,de,s,d=Z['t'],Z['vc'],Z['vact'],Z['ra'],Z['ma'],Z['st'],Z['de'],Z['s'],Z['d']
ok=st=='solved'
# command roughness during solved, moving
mv=ok&(vact>0.5)
dvc=np.diff(vc); print('solved&moving ticks',mv.sum(),'vcmd',np.percentile(vc[mv],[5,50,95]),'vact',np.percentile(vact[mv],[5,50,95]))
print('|dvcmd| per tick p50/p95/p99/max',np.percentile(np.abs(dvc[mv[1:]&mv[:-1]]),[50,95,99,100]))
print('req accel p5/50/95',np.percentile(ra[mv],[1,5,50,95,99]),' meas accel',np.percentile(ma[mv],[1,5,50,95,99]))
# sign flips of req accel
sg=np.sign(np.where(np.abs(ra)<0.05,0,ra)); fl=np.sum((sg[1:]*sg[:-1])<0); print('req accel sign flips',fl,'per s',fl/(t[-1]-t[0]))
# stutter events: vact local drops >=0.25 while staying>0.3 and status solved before
from numpy.lib.stride_tricks import sliding_window_view
# vesc raw
co=D['/vesc/sensors/core']; tco=np.array([x[0] for x in co])-T0; erpm=np.array([x[1] for x in co]); cur=np.array([x[2] for x in co]); duty=np.array([x[4] for x in co]); volt=np.array([x[5] for x in co])
ms=D['/vesc/commands/motor/speed']; tms=np.array([x[0] for x in ms])-T0; mss=np.array([x[1] for x in ms])
ak=D['/vesc/ackermann_cmd']; tak=np.array([x[0] for x in ak])-T0; aks=np.array([x[2] for x in ak]); akd=np.array([x[3] for x in ak])
hl=D['/vesc/high_level/ackermann_cmd']; thl=np.array([x[0] for x in hl])-T0; hls=np.array([x[2] for x in hl]); hld=np.array([x[3] for x in hl]); hla=np.array([x[4] for x in hl])
m=(tms>16)&(tms<138)&(np.abs(mss)>100); ak_i=np.interp(tms[m],tak,aks); g=mss[m]/np.maximum(ak_i,1e-3); print('erpm gain cmd/speed',np.median(g))
vo=D['/vesc/odom']; tvo=np.array([x[0] for x in vo])-T0; vvo=np.array([x[5] for x in vo]); print('vesc odom vs erpm ratio',np.median(erpm[(np.abs(erpm)>500)]/np.maximum(vvo[(np.abs(erpm)>500)],1e-3)))
print('voltage',volt.min(),volt.max(),' motor current p95',np.percentile(np.abs(cur),95),'max',np.abs(cur).max())
print('hl accel field',np.unique(np.round(hla,2))[:20])
# high-level vs ackermann(mux) differences
print('hl rate', 1/np.median(np.diff(thl)),' mux rate',1/np.median(np.diff(tak)),' motor/speed rate',1/np.median(np.diff(tms)))
# time-constant: fit first-order from vcmd(ackermann) to vesc odom speed, delay+tau grid search in moving solved windows
def sim(u,tt,tau,dl):
    ud=np.interp(tt-dl,tt,u); y=np.zeros_like(u); y[0]=vv[0]
    for i in range(1,len(tt)): h=tt[i]-tt[i-1]; y[i]=y[i-1]+(ud[i-1]-y[i-1])*h/tau
    return y
tt=np.arange(16,138,0.01); u=np.interp(tt,tak,aks); vv=np.interp(tt,tvo,vvo)
best=[]
for tau in [0.05,0.08,0.1,0.12,0.15,0.2,0.25,0.3,0.4,0.5,0.6,0.8]:
  for dl in [0,0.02,0.04,0.06,0.08,0.1,0.15,0.2]:
    y=sim(u,tt,tau,dl); e=np.sqrt(np.mean((y-vv)**2)); best.append((e,tau,dl))
best.sort(); print('global 1st-order fit (rmse,tau,delay)',best[:5])
# per step events: vcmd jumps >=0.3 upward from ~0
ev=np.where((np.diff(aks)>0.3))[0]
print('upward steps', [(round(tak[i],2),round(aks[i],2),round(aks[i+1],2)) for i in ev][:20])
res=[]
for i in ev:
    t1=tak[i+1]; v0=np.interp(t1,tvo,vvo); u1=aks[i+1]
    w=(tvo>t1)&(tvo<t1+1.5); 
    if not w.any(): continue
    tgt=v0+0.632*(u1-v0); r=np.where(vvo[w]>=tgt)[0]
    res.append((round(t1,2),round(v0,2),round(u1,2), round(tvo[w][r[0]]-t1,3) if len(r) else None))
print('step 63% rise times',res)
np.savez('raw.npz',tco=tco,erpm=erpm,cur=cur,duty=duty,tms=tms,mss=mss,tak=tak,aks=aks,akd=akd,thl=thl,hls=hls,hld=hld,tvo=tvo,vvo=vvo)
