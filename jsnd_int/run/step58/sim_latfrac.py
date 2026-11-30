import sys, json
sys.path.insert(0, sys.argv[1])
import lap_sim_final as L
L.VESC_TAU=0.28; L.VESC_DEC=2.8
for ov in json.loads(sys.argv[2]):
    res,R=L.simulate('mpc','7p0',ov,50,4,servo_delay_ticks=5,noise_pos=0.03,seed=0)
    print(ov, [round(x,2) for x in res['lap_times'][1:]],'stops',res['stops'],'lat',round(res['lat_err_max'],3),'vmax',round(res['max_speed'],2),'p99',res['mpc_ms_mean_p99_max'][1], flush=True)
