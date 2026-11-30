import pickle, numpy as np
D=pickle.load(open('d.pkl','rb'))
T0=D['/controller/mpc_diagnostics'][0][0]
pf=np.array(D['/pf/pose/odom']); tp=pf[:,0]-T0; im=np.array(D['/vesc/sensors/imu_corrected']); ti=im[:,0]-T0
co=np.array(D['/car_state/odom']); tc=co[:,0]-T0
fr=np.array(D['/car_state/odom_frenet']); tf=fr[:,0]-T0
hl=np.array(D['/vesc/high_level/ackermann_cmd']); th=hl[:,0]-T0
# imu bias from stopped periods
vo=np.array(D['/vesc/odom']); st=np.abs(np.interp(ti,vo[:,0]-T0,vo[:,5]))<0.01
b=np.median(im[st,1]); print('imu wz bias (stopped)',b)
def cmp(a,bb):
    m=(ti>a)&(ti<bb); iy=np.trapz(im[m,1]-b,ti[m])
    i0,i1=np.searchsorted(tp,[a,bb]); py=np.angle(np.exp(1j*(pf[i1,4]-pf[i0,4])))
    # kinematic yaw from steering cmd: v/L*tan(delta)
    mh=(th>a)&(th<bb); ky=np.trapz(np.interp(th[mh],vo[:,0]-T0,vo[:,5])*np.tan(hl[mh,3])/0.33,th[mh])
    return iy,py,ky
for a,bb in [(36.2,37.15),(36.2,37.4),(70.5,71.45),(70.5,71.7),(85.0,87.1),(115.0,116.8),(130.3,131.3),(96.3,97.1),(100.8,101.7)]:
    iy,py,ky=cmp(a,bb); 
    i0=np.searchsorted(tf,a); i1=np.searchsorted(tf,bb)
    print(f'{a}-{bb}: IMU yaw {iy:+.2f}  PF yaw {py:+.2f}  steer-kinematic {ky:+.2f}  s {fr[i0,2]:.2f}->{fr[i1,2]:.2f} d {fr[i0,3]:+.2f}->{fr[i1,3]:+.2f}')
# all passes of s 12.5..13.5: max |d| and PF jumps
passes=[];prev=None
s=fr[:,2]
idx=np.where((s[1:]>12.5)&(s[:-1]<=12.5))[0]
for i in idx:
    t1=tf[i]; m=(tf>t1)&(tf<t1+1.5); print(f' pass @{t1:.1f}: max d in s12.5-13.9 {fr[m,3].max():+.2f}')
