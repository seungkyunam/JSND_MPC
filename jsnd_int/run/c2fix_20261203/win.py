import pickle,numpy as np,bisect,math,collections,sys
D=pickle.load(open(sys.argv[1]+'/d.pkl','rb')); G=pickle.load(open(sys.argv[1]+'/gw.pkl','rb'))
gs=np.array([g[0] for g in G]); L=0.324
def gat(s,i): s=s%(gs[-1]+(gs[1]-gs[0])); j=np.argmin(abs(gs-s)); return G[j][i]
def win(k,a,b): return [x for x in D[k] if a<=x[0]<=b]
def at(k,t,i=1):
    a=D[k]; ts=[x[0] for x in a]; j=bisect.bisect_right(ts,t)-1; return a[j][i] if j>=0 else None
t0=D['/vesc/odom'][0][0]
stops=[float(x) for x in sys.argv[2].split(',')]
for ts in stops:
    T=t0+ts; a=T-2.0
    st=win('/controller/mpc_status',a,T)
    # first non-solved STOP-type status in window: find last 'solved/braking_recovery/plan_continuation' then the switch
    ok=('solved','braking_recovery','plan_continuation:deadline_exceeded')
    first_bad=None
    for t,s in st:
        if s not in ok: first_bad=(t,s); break
    print(f'=== stop t={ts:.2f} (abs {T:.2f})')
    for dt in (-2.0,-1.5,-1.0,-0.6,-0.4,-0.2,0.0):
        t=T+dt; s=at('/car_state/odom_frenet',t,2); d=at('/car_state/odom_frenet',t,3)
        yaw=at('/car_state/odom',t,4); psi=gat(s,3); he=(yaw-psi+math.pi)%(2*math.pi)-math.pi
        k=gat(s,4); v=at('/vesc/odom',t,5); hc=[x for x in D['/vesc/high_level/ackermann_cmd'] if x[0]<=t][-1]
        dg=at('/controller/mpc_diagnostics',t)
        print(f' {dt:+.1f}s s={s:5.2f} d={d:+.2f}(dl{gat(s,6):.2f}/dr{gat(s,7):.2f}) ehead={he:+.2f} k={k:+.2f} L*k={L*k:+.2f} | v={v:.2f} vcmd={hc[2]:.2f} acmd={hc[4]:+.2f} meas_a={dg.get("measured_accel_mps2",0):+.2f} steer={hc[3]:+.3f} | {at("/controller/mpc_status",t)[:45]} sol={at("/controller/mpc_elapsed_ms",t):.1f} cyc={at("/controller/mpc_cycle_ms",t):.1f} | {at("/state_machine",t)} {at("/simple_mux/estop_state",t)} pred={dg.get("predicted_peak_mps")} trail={dg.get("trailing_cap_mps")}')
    c=collections.Counter(s for _,s in st)
    el=[x[1] for x in win('/controller/mpc_elapsed_ms',a,T)]; cy=[x[1] for x in win('/controller/mpc_cycle_ms',a,T)]
    sa=[abs(x[3]) for x in win('/vesc/high_level/ackermann_cmd',a,T)]
    print(f'  status2s={dict(c)}')
    print(f'  solver ms p50={np.median(el):.1f} max={max(el):.1f} >20ms={sum(e>20 for e in el)}/{len(el)}  cycle max={max(cy):.1f} | |steer|max={max(sa):.3f} sat(>=0.39)={sum(x>=0.39 for x in sa)}')
    if first_bad: 
        t=first_bad[0]; print(f'  FIRST STOP status {t-T:+.2f}s: {first_bad[1]} at s={at("/car_state/odom_frenet",t,2):.2f} d={at("/car_state/odom_frenet",t,3):+.2f} v={at("/vesc/odom",t,5):.2f}')
