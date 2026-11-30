import pickle,sys,collections,statistics as stt
D=pickle.load(open(sys.argv[1]+'/d.pkl','rb'))
dg=D['/controller/mpc_diagnostics']
print('diag keys:',sorted(dg[len(dg)//2][1].keys()) if isinstance(dg[0][1],dict) else dg[0][1][:300])
print('lap',D['/lap_data'])
print('status',collections.Counter(v for _,v in D['/controller/mpc_status']).most_common(10))
print('state',collections.Counter(v for _,v in D['/state_machine']).most_common())
print('host',collections.Counter(v for _,v in D['/simple_mux/active_host']).most_common(), 'estop',collections.Counter(v for _,v in D['/simple_mux/estop_state']).most_common())
el=sorted(v for _,v in D['/controller/mpc_elapsed_ms']); n=len(el)
print('elapsed p50/p90/p99',el[n//2],el[int(n*.9)],el[int(n*.99)])
pp=sorted(v for _,v in D['/controller/mpc_loop_period_ms']); n=len(pp); print('period p50/p90/p99',pp[n//2],pp[int(n*.9)],pp[int(n*.99)])
