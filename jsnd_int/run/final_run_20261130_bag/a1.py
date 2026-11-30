import pickle, numpy as np, collections, json
D=pickle.load(open('d.pkl','rb'))
T0=D['/controller/mpc_diagnostics'][0][0]
def arr(k,i): return np.array([x[i] for x in D[k]],float)
def pct(a): a=a[np.isfinite(a)]; return f"n={len(a)} mean={a.mean():.2f} p50={np.percentile(a,50):.2f} p95={np.percentile(a,95):.2f} p99={np.percentile(a,99):.2f} max={a.max():.2f}"
# active window: speed cmd >0
hl=D['/vesc/high_level/ackermann_cmd']; tb=arr('/vesc/high_level/ackermann_cmd',0); sp=arr('/vesc/high_level/ackermann_cmd',2)
act=tb[sp>0.05]; print('autonomous window', act.min()-T0, act.max()-T0)
A0,A1=act.min(),act.max()
for k in ['/controller/mpc_loop_period_ms','/controller/mpc_cycle_ms','/controller/mpc_elapsed_ms','/controller/latency']:
    t=arr(k,0); v=arr(k,1); m=(t>=A0)&(t<=A1); print(k,pct(v[m]))
t=arr('/controller/mpc_diagnostics',0); dt=np.diff(t[(t>=A0)&(t<=A1)])*1000; print('diag inter-arrival',pct(dt), 'frac>25ms',(dt>25).mean(),'frac>40',(dt>40).mean())
lp=arr('/controller/mpc_loop_period_ms',1);tl=arr('/controller/mpc_loop_period_ms',0);m=(tl>=A0)&(tl<=A1); print('loop>25ms',(lp[m]>25).mean(),'>30',(lp[m]>30).mean())
dg=[x for x in D['/controller/mpc_diagnostics'] if A0<=x[0]<=A1]
sm=np.array([x[1].get('solver_ms',np.nan) for x in dg]); it=np.array([x[1].get('iterations',0) for x in dg])
print('keys',list(dg[100][1].keys()))
st=collections.Counter(x[1]['status'] for x in dg); print('status',st.most_common(20))
ok=np.array([x[1]['status']=='solved' for x in dg]); print('solved frac',ok.mean(),'solver_ms(solved)',pct(sm[ok]),'iters',pct(it[ok].astype(float)))
el=arr('/controller/mpc_elapsed_ms',1);te=arr('/controller/mpc_elapsed_ms',0);m=(te>=A0)&(te<=A1);print('elapsed>20ms',(el[m]>20).mean(),'>15',(el[m]>15).mean())
sms=collections.Counter(x[1] for x in D['/state_machine'] if A0<=x[0]<=A1);print('SM',sms)
# transitions
prev=None;tr=[]
for x in D['/state_machine']:
    if x[1]!=prev: tr.append((round(x[0]-T0,2),x[1])); prev=x[1]
print('SM transitions',len(tr),tr[:60])
es=collections.Counter(x[1] for x in D['/simple_mux/estop_state']); print('estop',es)
ah=collections.Counter(x[1] for x in D['/simple_mux/active_host']); print('host',ah)
prev=None
for x in D['/simple_mux/estop_state']:
    if x[1]!=prev: print(' estop@',round(x[0]-T0,2),x[1]); prev=x[1]
prev=None
for x in D['/simple_mux/active_host']:
    if x[1]!=prev: print(' host@',round(x[0]-T0,2),x[1]); prev=x[1]
print('laps',[(round(a-T0,1),b,c) for a,b,c in D['/lap_data']])
print('global wp updates', [round(x[0]-T0,1) for x in D['/global_waypoints']][:5],'...', len(D['/global_waypoints']), set(x[1] for x in D['/global_waypoints']))
