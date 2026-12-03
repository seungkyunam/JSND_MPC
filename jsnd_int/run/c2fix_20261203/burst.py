import pickle,numpy as np,bisect,sys,collections
P=sys.argv[1]; D=pickle.load(open(P+'/d.pkl','rb'))
def ser(k,i=1): a=D[k]; return np.array([x[0] for x in a]),[x[i] for x in a]
def at(k,t,i=1):
    a=D[k]; ts=[x[0] for x in a]; j=bisect.bisect_right(ts,t)-1; return a[j][i] if j>=0 else None
vt,vv=ser('/vesc/odom',5); vv=np.array(vv); stt,stv=ser('/controller/mpc_status')
ok=lambda s: s in('solved','braking_recovery') or s.startswith('plan_continuation')
for ts in map(float,sys.argv[2].split(',')):
    tb=vt[0]+ts-0.06; k=bisect.bisect_left(stt,tb)
    while ok(stv[k]): k+=1
    tb=stt[k]; q=k
    while q<len(stt) and not ok(stv[q]): q+=1
    reasons=collections.Counter(stv[k:q]).most_common(3)
    print(f'{ts:7.2f} burst={stt[min(q,len(stt)-1)]-tb:5.2f}s ticks={q-k:3d} v_end={np.interp(stt[min(q,len(stt)-1)],vt,vv):.2f} state={at("/state_machine",tb)} estop={at("/simple_mux/estop_state",tb)} s_end={at("/car_state/odom_frenet",stt[min(q,len(stt)-1)],2):.2f} d_end={at("/car_state/odom_frenet",stt[min(q,len(stt)-1)],3):+.2f} | {reasons}')
el=np.array([x[1] for x in D['/controller/mpc_elapsed_ms']]); h=[x[1] for x in D['/simple_mux/active_host']]
print(f'  all solver ms p50={np.percentile(el[el>0],50):.1f} p90={np.percentile(el[el>0],90):.1f} p99={np.percentile(el[el>0],99):.1f} >20ms={np.mean(el>20)*100:.1f}%  state={collections.Counter(x[1] for x in D["/state_machine"]).most_common(3)}')
