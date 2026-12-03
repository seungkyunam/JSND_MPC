import pickle,numpy as np,bisect,sys
P=sys.argv[1]; D=pickle.load(open(P+'/d.pkl','rb')); G=pickle.load(open(P+'/gw.pkl','rb'))
gs=np.array([g[0] for g in G]); TL=gs[-1]+(gs[1]-gs[0])
def ser(k,i=1): a=D[k]; return np.array([x[0] for x in a]),[x[i] for x in a]
def at(k,t,i=1):
    a=D[k]; ts=[x[0] for x in a]; j=bisect.bisect_right(ts,t)-1; return a[j][i] if j>=0 else None
ft,fs=ser('/car_state/odom_frenet',2); _,fd=ser('/car_state/odom_frenet',3); fs=np.array(fs); fd=np.array(fd)
vt,vv=ser('/vesc/odom',5); vv=np.array(vv)
stt,stv=ser('/controller/mpc_status'); et,ev=ser('/controller/mpc_elapsed_ms'); ev=np.array(ev)
ct,cv=ser('/vesc/high_level/ackermann_cmd',3); cv=np.array(cv)
ht,hv=ser('/simple_mux/active_host')
OK=('solved','braking_recovery') ; 
print(f'track {TL:.2f} m, k_min={min(g[4] for g in G):.2f}')
print(' t     v@5  v@7.2  d@7.2  slv>20ms(5.5-8.5) slvmax | 1st STOP (s,d,v,reason) | stopT  dmax  steer@stop->+0.3s  result')
i=0; n=len(ft)
while i<n-1:
    if fs[i]<5.0<=fs[i+1] and np.interp(ft[i],vt,vv)>1.5 and at('/simple_mux/active_host',ft[i])=='autodrive':
        t5=ft[i]; j=i
        while j<n-1 and fs[j]<9.6 and ft[j]-t5<8: j+=1
        tend=ft[j]
        def tAt(sv):
            k=i+np.argmax(fs[i:j+1]>=sv) if np.any(fs[i:j+1]>=sv) else None; return ft[k] if k is not None else None
        t72=tAt(7.2); t55=tAt(5.5); t85=tAt(8.5) or tend
        m=(et>=t55)&(et<=t85); el=ev[m]
        fb=None
        for k in range(bisect.bisect_left(stt,t5),bisect.bisect_right(stt,tend)):
            s=stv[k]
            if not (s in OK or s.startswith('plan_continuation')): fb=(stt[k],s); break
        mask=(ft>=t5)&(ft<=tend); dmax=fd[mask].max()
        passed=fs[j]>=9.6 and np.interp(tend,vt,vv)>0.3
        line=f'{t5-vt[0]:6.1f} {np.interp(t5,vt,vv):4.2f} {np.interp(t72,vt,vv) if t72 else float("nan"):5.2f} {np.interp(t72,ft,fd) if t72 else float("nan"):+5.2f}  {int((el>20).sum()):2d}/{len(el):3d}         {el.max() if len(el) else 0:5.1f} | '
        if fb:
            tb=fb[0]; 
            stopt=next((vt[q] for q in range(bisect.bisect_left(vt,tb),len(vt)) if vv[q]<0.1),None)
            sw=cv[(ct>=tb)&(ct<=tb+0.3)]
            line+=f'{np.interp(tb,ft,fs):4.2f},{np.interp(tb,ft,fd):+.2f},{np.interp(tb,vt,vv):.2f},{fb[1][:38]:38s} | {(stopt-tb) if stopt else float("nan"):4.2f}s {dmax:+.2f} {sw[0]:+.2f}->{sw[-1]:+.2f}'
        else: line+=f'{"-":48s} | {"":5s} {dmax:+.2f} {"":13s}'
        line+='  PASS' if passed else '  STOP'
        print(line); i=j
    i+=1
