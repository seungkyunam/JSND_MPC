import pickle, numpy as np, collections
D=pickle.load(open('d.pkl','rb')); Z=np.load('ts.npz')
T0=D['/controller/mpc_diagnostics'][0][0]
hl=np.array(D['/vesc/high_level/ackermann_cmd']); th=hl[:,0]-T0; de=hl[:,3]
m=(th>18.3)&(th<138.4)
d=de[m]; t=th[m]; r=np.diff(d)/np.diff(t)
print('steer |rad| p50/p95/max',np.percentile(np.abs(d),[50,95,100]))
for lim in [0.40,0.38,0.35]: print(' frac |steer|>=',lim,(np.abs(d)>=lim-1e-3).mean())
print('steer rate rad/s p50/p95/p99/max',np.percentile(np.abs(r),[50,95,99,100]))
dd=np.diff(d); sg=np.sign(np.where(np.abs(dd)<0.005,0,dd)); nz=sg[sg!=0]; flips=np.sum(nz[1:]*nz[:-1]<0); print('steer direction reversals',flips,'per s',flips/(t[-1]-t[0]))
# spectrum of steering during solved moving
st=Z['st']; tz=Z['t']; ok=(st=='solved')&(Z['vact']>0.5)
x=Z['de'][ok]; x=x-np.convolve(x,np.ones(50)/50,'same'); f=np.fft.rfftfreq(len(x),0.02); P=np.abs(np.fft.rfft(x))**2
for lo,hi in [(0.5,1.5),(1.5,3),(3,6),(6,12),(12,25)]: print(f' steer HP power {lo}-{hi}Hz {P[(f>=lo)&(f<hi)].sum()/P[f>0.5].sum():.2f}')
print(' highpass steer std',x.std())
# steering cmd jumps vs PF jumps
big=np.where(np.abs(np.diff(de))>0.05)[0]; print('steer jumps >0.05/tick',len(big),[round(th[i+1],2) for i in big[:40]])
# events s 4-6
fr=np.array(D['/car_state/odom_frenet']); 
for a,b in [(88.8,91.0),(104.8,105.9),(118.8,120.6)]:
    print('--- window',a,b)
    sm=[(round(x[0]-T0,2),x[1]) for x in D['/state_machine/debug'] if a<=x[0]-T0<=b]
    prev=None
    for tt,v in sm:
        key=(v['state'],v['planner_diag'].get('reason') if v['planner_diag'] else None,v['n_obs'])
        if key!=prev: print('  ',tt,key,'s=%.2f d=%+.2f vs=%.2f'%(v['cur_s'],v['cur_d'],v['cur_vs'])); prev=key
ob=D.get('/tracking/obstacles')
