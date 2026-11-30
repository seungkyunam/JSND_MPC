import pickle, numpy as np, collections
D=pickle.load(open('d.pkl','rb'))
T0=D['/controller/mpc_diagnostics'][0][0]
A0,A1=T0+15.19,T0+138.5
dg=[x for x in D['/controller/mpc_diagnostics'] if A0<=x[0]<=A1]
t=np.array([x[0] for x in dg]); st=[x[1]['status'] for x in dg]
gs=np.array([x[1]['guarded_speed_mps'] for x in dg]); vc=np.array([x[1]['vesc_speed_command_mps'] for x in dg]); ra=np.array([x[1]['requested_accel_mps2'] for x in dg]); ma=np.array([x[1]['measured_accel_mps2'] for x in dg]); de=np.array([x[1]['steering_rad'] for x in dg])
vo=D['/vesc/odom']; tv=np.array([x[0] for x in vo]); vv=np.array([x[5] for x in vo])
co=D['/car_state/odom']; tc=np.array([x[0] for x in co]); cv=np.array([x[5] for x in co])
fr=D['/car_state/odom_frenet']; tf=np.array([x[0] for x in fr]); fs=np.array([x[2] for x in fr]); fd=np.array([x[3] for x in fr])
vact=np.interp(t,tv,vv); s=np.interp(t,tf,fs); d=np.interp(t,tf,fd)
# segments of non-solved status
seg=[];cur=None
for i,x in enumerate(st):
    if cur and x==cur[0] and t[i]-cur[2]<0.1: cur[2]=t[i]; cur[3]+=1
    else:
        if cur: seg.append(cur)
        cur=[x,t[i],t[i],1,i]
seg.append(cur)
print('non-solved segments (>=3 ticks):')
for g in seg:
    if g[0]!='solved' and g[3]>=3:
        i=g[4]; j=i+g[3]-1
        print(f"{g[1]-T0:7.2f}-{g[2]-T0:7.2f} n={g[3]:3d} {g[0][:55]:55s} s={s[i]:5.2f} d={d[i]:+.2f}->{d[j]:+.2f} vcmd={vc[i]:.2f}->{vc[j]:.2f} vact={vact[i]:.2f}->{vact[j]:.2f} gs={gs[i]:.2f}")
# per-status values
for k in set(st):
    m=np.array([x==k for x in st])
    print(f"{k[:50]:50s} n={m.sum():4d} vcmd mean={vc[m].mean():.2f} gs={gs[m].mean():.2f} |d| mean={np.abs(d[m]).mean():.2f} steer={np.abs(de[m]).mean():.3f}")
np.savez('ts.npz',t=t-T0,vc=vc,gs=gs,ra=ra,ma=ma,de=de,vact=vact,s=s,d=d,st=np.array(st))
