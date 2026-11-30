import pickle,sys,collections,bisect
D=pickle.load(open(sys.argv[1]+'/d.pkl','rb'))
def at(top,t,i=1):
    L=D[top]; ts=[x[0] for x in L]; k=bisect.bisect_right(ts,t)-1; return L[max(k,0)][i] if k>=0 else None
host=D['/simple_mux/active_host']; ha=[x[0] for x in host if x[1]=='autodrive']; t0,t1=ha[0],ha[-1]
print('autodrive %.1f..%.1f s (%.1f s)'%(t0-host[0][0],t1-host[0][0],t1-t0))
dg=[(t,v) for t,v in D['/controller/mpc_diagnostics'] if t0<=t<=t1]
st=collections.Counter(v['status'] for t,v in dg); print('status in AD',st.most_common(8))
print('state in AD',collections.Counter(v for t,v in D['/state_machine'] if t0<=t<=t1).most_common())
# per-0.5s timeline
T0=D['/simple_mux/active_host'][0][0]
rows=[]
for t,v in dg:
    s=at('/car_state/odom_frenet',t,1); d=at('/car_state/odom_frenet',t,2); sm=at('/state_machine',t)
    rows.append((t-T0,s,d,sm,v['status'][:40],v.get('command_upper_mps'),v.get('vesc_speed_command_mps'),v.get('measured_mps'),v.get('trailing_cap_mps'),v.get('lead_limit_mps'),v.get('predicted_peak_mps')))
pickle.dump(rows,open(sys.argv[1]+'/rows.pkl','wb'))
# bin by 0.5s
b=collections.defaultdict(list)
for r in rows: b[int(r[0]*2)].append(r)
for k in sorted(b):
    R=b[k]; c=collections.Counter(r[4] for r in R).most_common(1)[0][0]; sm=collections.Counter(r[3] for r in R).most_common(1)[0][0]
    f=lambda i: sum((r[i] or 0) for r in R)/len(R)
    tc=[r[8] for r in R if r[8] is not None]
    print('%6.1f s=%5.2f d=%+.2f %-9s up=%.2f cmd=%.2f meas=%.2f trcap=%s pk=%.2f %s'%(k/2,R[0][1],R[0][2],sm,f(5),f(6),f(7),('%.2f'%min(tc)) if tc else '-',f(10),c))
