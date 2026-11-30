import pickle, numpy as np
D=pickle.load(open('d.pkl','rb')); Z=np.load('ts.npz')
T0=D['/controller/mpc_diagnostics'][0][0]
pf=np.array(D['/pf/pose/odom']); co=np.array(D['/car_state/odom']); vo=np.array(D['/vesc/odom']); im=np.array(D['/vesc/sensors/imu_corrected']); sc=np.array(D['/scan'])
tp=pf[:,0]-T0
print('pf rate',1/np.median(np.diff(pf[:,0])),'gaps>60ms',(np.diff(pf[:,0])>0.06).sum(),'max gap',np.diff(pf[:,0]).max())
print('pf header-bag delay ms',np.percentile((pf[:,0]-pf[:,1])*1000,[5,50,95,99]))
print('scan header-bag delay ms',np.percentile((sc[:,0]-sc[:,1])*1000,[5,50,95,99]))
print('car_state/odom header-bag ms',np.percentile((co[:,0]-co[:,1])*1000,[5,50,95,99]))
# is car_state pose = pf pose? compare
cx=np.interp(pf[:,0],co[:,0],co[:,2]); cy=np.interp(pf[:,0],co[:,0],co[:,3]); print('car_state vs pf xy diff p50/p95',np.percentile(np.hypot(cx-pf[:,2],cy-pf[:,3]),[50,95]))
# pf step vs wheel odom distance
dp=np.hypot(np.diff(pf[:,2]),np.diff(pf[:,3])); dtp=np.diff(pf[:,0])
vv=np.interp(pf[1:,0],vo[:,0],np.abs(vo[:,5])); exp=vv*dtp
jump=dp-exp
print('pf step excess m p50/p95/p99/max',np.percentile(jump,[50,95,99,100]))
idx=np.where(jump>0.15)[0]; print('pf jumps>0.15m:',len(idx),[(round(tp[i+1],2),round(dp[i],2),round(exp[i],2)) for i in idx[:30]])
# yaw jumps
dy=np.angle(np.exp(1j*np.diff(pf[:,4]))); wz=np.interp(pf[1:,0],im[:,0],im[:,1]); ey=dy-wz*dtp
print('pf yaw step excess rad p95/p99/max',np.percentile(np.abs(ey),[95,99,100]))
iy=np.where(np.abs(ey)>0.1)[0]; print('yaw jumps>0.1',len(iy),[(round(tp[i+1],2),round(ey[i],2)) for i in iy[:30]])
# drift while stopped
st=np.abs(np.interp(pf[:,0],vo[:,0],vo[:,5]))<0.02
for a,b in [(37.8,45.1),(45.3,56.0),(72.5,75.7),(90.2,90.7),(119.6,120.4)]:
    m=(tp>a)&(tp<b)&st
    if m.sum()>2: print(f'stopped {a}-{b}: pf xy span {np.ptp(pf[m,2]):.3f},{np.ptp(pf[m,3]):.3f} yaw span {np.ptp(pf[m,4]):.3f} start->end disp {np.hypot(pf[m,2][-1]-pf[m,2][0],pf[m,3][-1]-pf[m,3][0]):.3f}')
print('imu accel x stats',np.percentile(im[:,2],[1,50,99]), 'imu wz', np.percentile(im[:,1],[1,50,99]))
# heading: car_state angular.z vs imu
print('car_state ang.z vs imu wz corr', np.corrcoef(np.interp(co[:,0],im[:,0],im[:,1]),co[:,7])[0,1])
# trajectory around 36-38.5 and 70.5-72
for a,b in [(35.5,38.0),(70.0,72.2)]:
    m=(tp>a)&(tp<b)
    print('window',a,b)
    for i in np.where(m)[0][::4]:
        j=np.argmin(np.abs(Z['t']-tp[i]))
        print(f"  t={tp[i]:.2f} pf=({pf[i,2]:.2f},{pf[i,3]:.2f},{pf[i,4]:+.2f}) s={Z['s'][j]:.2f} d={Z['d'][j]:+.2f} st={Z['st'][j][:30]} steer={Z['de'][j]:+.3f} vact={Z['vact'][j]:.2f}")
