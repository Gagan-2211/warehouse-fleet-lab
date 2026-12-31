"""Conservative stationary footprint certification. No simulator truth, no guessed localisation.
The ordinary reservation is kept on every absent/invalid/mismatched/stale certificate. A cert is valid
only after the permanent local actuator isolation and a fresh independent localised stationary sample.
"""
import math
from traffic import BACK
from routes import STEP


def certified_interval(request, receipt, obs, route, now, braking, separation):
    """Return (lo, hi, evidence) only for a trustworthy post-isolation stationary local pose.
    Existing BACK gives .2 m each side; existing BRAKING is the maximum change from last reported path index.
    One robot's half of existing path separation/localisation margin (.35/2=.175m) bounds 3sigma+off-path.
    Reject on any stale/uncertain clock, receipt, location, motion, path or geometry.
    """
    try:
        finite=lambda *a: all(math.isfinite(float(x)) for x in a)
        stamp,lease,source,dwell,speed,target=[float(receipt[x]) for x in ('stamp','last_lease','request_stamp','stationary_s','wheel_speed_mps','target_speed_mps')]
        if receipt['robot']!=request['robot'] or receipt['latched'] is not True or receipt['matched'] is not True or receipt['neutral'] is not False or receipt['stopped'] is not True or not finite(stamp,lease,source,dwell,speed,target,now): return None
        if abs(source-request['last_stamp'])>.001 or abs(lease-request['last_stamp'])>.03 or not request['requested']-.06<=stamp<=now+.06 or now-stamp>.25 or dwell<.20 or speed>.02 or target>.02 or min(speed,target)<0:return None
        ps,ms,od,span,vel,ang,travel,rot,uncertainty,x,y,yaw=[float(obs[k]) for k in ('pose_stamp','cov_stamp','odom_stamp','still_s','linear_max','angular_max','odom_travel_m','odom_turn_rad','uncertainty_m','x','y','yaw')]
        if not finite(ps,ms,od,span,vel,ang,travel,rot,uncertainty,x,y,yaw) or min(vel,ang,travel,rot,uncertainty)<0:return None
        if not all(-.06<=now-s<=a for s,a in ((ps,.5),(ms,1.0),(od,.25))) or ps<request['requested']-.06 or ms<request['requested']-1.0 or span<.30 or vel>.02 or ang>.05 or travel>.02 or rot>.03:return None
        low,high,last=request['tail'],request['auth'],request['last_i']
        if route.key!=request['key'] or not 0<=low<=last<=high<=route.last:return None
        max_i=min(high,last+braking);min_i=max(low,last-BACK)
        ds=[math.hypot(x-float(route.xy[i][0]),y-float(route.xy[i][1])) for i in range(min_i,max_i+1)];nearest=min(range(len(ds)),key=ds.__getitem__)+min_i;off=ds[nearest-min_i]
        # Separation is existing center gap planning margin, not reduced. Refuse rather than assume the state is known.
        margin=(separation-.90)/2
        if off+uncertainty>margin or off>.10 or uncertainty>.10 or abs(math.remainder(yaw-float(route.yaw[nearest]),2*math.pi))>math.radians(15):return None
        # No ambiguous second route branch inside the safe interval.
        if any(abs(i-nearest)>BACK and d<=off+.025 for i,d in zip(range(min_i,max_i+1),ds)):return None
        lo,hi=nearest-BACK,nearest+BACK
        if not low<=lo<=nearest<=hi<=high:return None
        return int(lo),int(hi),dict(index=int(nearest),off_path_m=off,uncertainty_m=uncertainty,margin_m=margin,pose=[x,y,yaw],pose_stamp=ps,local_stop_stamp=stamp,lease_stamp=lease,odom_still_s=span,stationary_buffer_each_side_m=BACK*STEP,source=obs.get('source','unknown'))
    except (ValueError,TypeError,KeyError,AttributeError,IndexError,OverflowError):return None
