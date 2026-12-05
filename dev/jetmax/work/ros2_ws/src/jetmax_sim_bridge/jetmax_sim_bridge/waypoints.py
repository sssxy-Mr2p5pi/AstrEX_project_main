"""Bounded C2 joint interpolation shared by collision checking and execution."""
import math
import numpy as np
from scipy.interpolate import BPoly, PPoly
from .core import Rejected, finite


def peak_ratio(curve, limits):
    ratios = []
    for axis, limit in enumerate(limits):
        component = BPoly(curve.c[:, :, axis], curve.x)
        stationary = PPoly.from_bernstein_basis(component.derivative()).roots(extrapolate=False)
        times = np.r_[curve.x, stationary[np.isfinite(stationary)]]
        ratios.append(float(np.max(np.abs(component(times)))) / limit)
    return max(ratios)


def interpolate_waypoints(start, targets, profile, speed_scale=1.):
    speed_scale=finite(speed_scale,"waypoint_speed_scale")
    if not 0 < speed_scale <= 1.: raise Rejected("WAYPOINT_SPEED_SCALE")
    names = profile.arm_joint_names
    positions = np.array([[row[n] for n in names] for row in [start,*targets]], dtype=float)
    changes = np.diff(positions,axis=0)
    if np.max(abs(changes)) > .25 + 1e-12:
        raise Rejected('WAYPOINT_STEP_LIMIT')
    keep = np.r_[True,np.any(abs(changes)>1e-12,axis=1)]
    positions = positions[keep]
    if len(positions)<2:
        raise Rejected('WAYPOINT_NO_MOTION')
    vlim = np.array([profile.joint_limits[n].velocity*profile.velocity_scale*speed_scale for n in names])
    alim = np.array([profile.joint_limits[n].acceleration*profile.acceleration_scale*speed_scale for n in names])
    delta = np.diff(positions,axis=0)
    durations = np.maximum(.04, np.max(abs(delta)/vlim,axis=1))
    slopes = delta/durations[:,None]
    velocity = np.zeros_like(positions)
    # Shared knot derivatives, limited to keep each quintic Bezier polygon monotone.
    velocity[1:-1] = np.where(slopes[:-1]*slopes[1:]>0,
        np.sign(slopes[:-1])*np.minimum(abs(slopes[:-1]),abs(slopes[1:])),0)
    knots = np.r_[0., np.cumsum(durations)]
    curve = BPoly.from_derivatives(knots,[[q,v,np.zeros(len(names))] for q,v in zip(positions,velocity)])
    speed,accel = curve.derivative(),curve.derivative(2)
    if profile.raw.get('fixed_wrist_strategy'):
        # Actual polynomial extrema occur at a segment end or a derivative root.
        scale = max(1.,peak_ratio(speed,vlim),math.sqrt(peak_ratio(accel,alim)))*(1.+1e-10)
    else:
        scale = max(1.,np.max(abs(speed.c)/vlim),np.sqrt(np.max(abs(accel.c)/alim)))
    rows = []
    for i,duration in enumerate(durations):
        # The derivative control hull bounds travel between every pair of checks.
        count = max(2,math.ceil(np.max(abs(speed.c[:,i,:]))*duration/.02))
        for u in np.linspace(0.,1.,count+1)[int(i>0):]:
            t = knots[i]+u*duration
            q = curve(t)
            if any(not profile.joint_limits[n].lower-1e-12<=v<=profile.joint_limits[n].upper+1e-12 for n,v in zip(names,q)):
                raise Rejected('TARGET_JOINT_LIMIT')
            rows.append((float(t*scale),q.tolist(),(speed(t)/scale).tolist(),
                         (accel(t)/scale**2).tolist(),i==len(durations)-1 and u>0))
    return rows
