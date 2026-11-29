import json, numpy as np
w = json.load(open('/home/misys/forza_ws/race_stack/stack_master/maps/berlin/global_waypoints.json'))['global_traj_wpnts_iqp']['wpnts']
for q in w:
    if 4.5 < q['x_m'] < 8 and -16 < q['y_m'] < -8:
        print(f"s {q['s_m']:6.2f} x {q['x_m']:5.2f} y {q['y_m']:6.2f} k {q['kappa_radpm']:+.2f} vx {q['vx_mps']:.2f} dL {q['d_left']:.2f} dR {q['d_right']:.2f}")
