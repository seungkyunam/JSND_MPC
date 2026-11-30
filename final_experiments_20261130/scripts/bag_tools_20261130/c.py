import pickle,sys,bisect,collections
D=pickle.load(open(sys.argv[1]+'/d.pkl','rb')); T0=D['/simple_mux/active_host'][0][0]
a,b=float(sys.argv[2]),float(sys.argv[3]); step=int(sys.argv[4]) if len(sys.argv)>4 else 5
def at(top,t):
    L=D[top]; k=bisect.bisect_right([x[0] for x in L],t)-1; return L[k] if k>=0 else None
dg=[(t,v) for t,v in D['/controller/mpc_diagnostics'] if a<=t-T0<=b]
for i,(t,v) in enumerate(dg):
    if i%step: continue
    f=at('/car_state/odom_frenet',t); sd=at('/state_machine/debug',t)[1]; lw=at('/local_waypoints',t)
    print('%6.2f s=%5.2f d=%+.2f %-8s nobs=%s lwd=%+.2f up=%.2f cmd=%.2f meas=%.2f str=%+.3f %s'%(t-T0,f[2],f[3],sd.get('state'),sd.get('n_obs'),lw[4] if lw[4] is not None else 0,v.get('command_upper_mps') or 0,v.get('vesc_speed_command_mps') or 0,v.get('measured_mps') or 0,v.get('steering_rad') or 0,v['status'][:45]))
