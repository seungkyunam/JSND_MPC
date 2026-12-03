import pickle,numpy as np,bisect,sys,collections
P=sys.argv[1]; D=pickle.load(open(P+'/d.pkl','rb')); G=pickle.load(open(P+'/gw.pkl','rb'))
gs=np.array([g[0] for g in G])
def gat(s,i): return G[int(np.argmin(abs(gs-s)))][i]
def ser(k,i=1): a=D[k]; return np.array([x[0] for x in a]),[x[i] for x in a]
def at(k,t,i=1):
    a=D[k]; ts=[x[0] for x in a]; j=bisect.bisect_right(ts,t)-1; return a[j][i] if j>=0 else None
vt,vv=ser('/vesc/odom',5); vv=np.array(vv); stt,stv=ser('/controller/mpc_status')
ct=np.array([x[0] for x in D['/vesc/high_level/ackermann_cmd']]); cs=np.array([x[3] for x in D['/vesc/high_level/ackermann_cmd']]); cvv=np.array([x[2] for x in D['/vesc/high_level/ackermann_cmd']])
ok=lambda s: s in('solved','braking_recovery') or s.startswith('plan_continuation')
moving=False
for t,v in zip(vt,vv):
    if v>0.6: moving=True
    if moving and v<0.1:
        moving=False
        if at('/simple_mux/active_host',t)!='autodrive': continue
        k=bisect.bisect_right(stt,t)-1
        while k>0 and not ok(stv[k]): k-=1
        k+=1; tb=stt[k]
        s=at('/car_state/odom_frenet',tb,2); d=at('/car_state/odom_frenet',tb,3)
        if s<5 or s>10: 
            print(f'  [other] stop t={t-vt[0]:.1f} s={at("/car_state/odom_frenet",t,2):.2f}'); continue
        m=(ct>=tb)&(ct<=t); 
        # previous accepted steering just before burst
        pre=cs[(ct<tb)][-1]
        rs=collections.Counter(x.split(':')[0] if x.startswith('osqp') or x=='deadline_exceeded' else x.replace('nonlinear_prediction_outside_envelope','nl_env').replace('ValueError:','') for x in stv[k:bisect.bisect_right(stt,t)])
        print(f'stop t={t-vt[0]:6.1f} | terminal STOP from s={s:.2f} d={d:+.2f} (dl={gat(s,6):.2f}) v={np.interp(tb,vt,vv):.2f} k={gat(s,4):+.2f} need L*k={0.324*gat(s,4):+.2f} first={stv[k][:40]} | steer pre={pre:+.2f} during min={cs[m].min():+.2f} mean={cs[m].mean():+.2f} vcmd max={cvv[m].max():.2f} | {(t-tb):.2f}s -> stop s={at("/car_state/odom_frenet",t,2):.2f} d={at("/car_state/odom_frenet",t,3):+.2f} | {dict(rs.most_common(4))}')
