import pickle, numpy as np
D=pickle.load(open('d.pkl','rb')); G=np.array(pickle.load(open('gw.pkl','rb')))
T0=D['/controller/mpc_diagnostics'][0][0]
print('track len',G[-1,0])
for r in G[(G[:,0]>12.0)|(G[:,0]<0.8)][::3]: print(' s=%.2f x=%.2f y=%.2f psi=%+.2f k=%+.2f vx=%.2f dl=%.2f dr=%.2f'%tuple(r))
pf=np.array(D['/pf/pose/odom']); tp=pf[:,0]-T0; vo=np.array(D['/vesc/odom'])
# motion heading vs pf yaw over 0.2 s windows when moving
k=8; dx=pf[k:,2]-pf[:-k,2]; dy=pf[k:,3]-pf[:-k,3]; mv=np.hypot(dx,dy)>0.12
mh=np.arctan2(dy,dx); yw=pf[k//2:-k//2,4]; e=np.angle(np.exp(1j*(mh-yw)))
print('motion-heading vs pf yaw err (moving): p50 %.3f p95 abs %.3f'%(np.median(e[mv]),np.percentile(np.abs(e[mv]),95)))
tt=tp[k//2:-k//2]
big=mv&(np.abs(e)>0.5); print('windows |err|>0.5 rad:',big.sum()); 
# cluster times
ts=tt[big]; cl=[]
for x in ts:
    if not cl or x-cl[-1][1]>0.3: cl.append([x,x])
    else: cl[-1][1]=x
print([ (round(a,2),round(b,2)) for a,b in cl])
# for each pass through s 12.6-13.9: did a jump happen? use car_state frenet
fr=np.array(D['/car_state/odom_frenet']); tf=fr[:,0]-T0
