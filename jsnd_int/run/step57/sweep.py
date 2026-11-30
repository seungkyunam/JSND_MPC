import sys, json, numpy as np, lap_sim_final as L
from controller.mpc import integrated_mpc as M
mode=sys.argv[1]; ov=json.loads(sys.argv[2])
if mode=='decouple':
    src=open(M.__file__).read()
    orig=M.IntegratedMPC._geometry_caps_uncached
    def patched(self,path,cap):
        c=self.config; tau=c.speed_response_tau_s
        object.__setattr__(c,'speed_response_tau_s',0.) if hasattr(c,'__dataclass_fields__') else None
        try: return orig(self,path,cap)
        finally: object.__setattr__(c,'speed_response_tau_s',tau)
    M.IntegratedMPC._geometry_caps_uncached=patched
L.VESC_TAU=0.28; L.VESC_DEC=2.8
for seed in (0,1):
    res,R=L.simulate('mpc','7p0',ov,50,5,servo_delay_ticks=5,noise_pos=0.03,seed=seed)
    print(res['lap_times'][1:],'stops',res['stops'],res['stop_ticks'],'lat',res['lat_err_max'],'vmax',res['max_speed'],'p99',res['mpc_ms_mean_p99_max'][1],{k:v for k,v in res['status'].items() if k!='solved'})
