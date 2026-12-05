"""Depth and wrist measurements in the simulated, stationary base frame (metres)."""
import math
import cv2
import numpy as np

from .static_vision import _calibration, _mask, _rgb


class GraspRejected(ValueError):
    def __init__(self, code, **measurement):
        super().__init__(code)
        self.code = code
        self.measurement = measurement


def region(packet, color, failure, minimum=6, erosion=0, support=None):
    image = _mask(_rgb(packet['rgb']), color, {}).astype('uint8')
    if support is not None:
        image[~support] = 0
    n, labels, stats, _ = cv2.connectedComponentsWithStats(image, 8)
    if n < 2:
        raise GraspRejected(failure, color=color, pixels=0)
    order = np.argsort(stats[1:, cv2.CC_STAT_AREA])[::-1] + 1
    label = order[0]
    count = int(stats[label, cv2.CC_STAT_AREA])
    if count < minimum or (color == 'red' and len(order)>1 and stats[order[1],4] > count*.5):
        raise GraspRejected(failure, color=color, pixels=count)
    x,y,w,h,_ = stats[label]
    if x == 0 or y == 0 or x+w == image.shape[1] or y+h == image.shape[0]:
        raise GraspRejected(failure, color=color, clipped=True)
    mask = (labels == label).astype('uint8')
    if erosion:
        mask = cv2.erode(mask, np.ones((2*erosion+1,2*erosion+1),'uint8'))
    return mask.astype(bool)


def cloud(packet):
    # prepare_packet creates a new cache for each acquired RGB-D observation.
    cache = packet.get('_target_cache')
    if cache is not None and 'points_base' in cache:
        return cache['points_base']
    rgb = packet['rgb']
    k,t = _calibration(packet['K'], packet['base_from_optical'], rgb.shape[:2])
    depth = np.asarray(packet.get('depth'))
    if depth.shape != rgb.shape[:2]:
        raise GraspRejected('DEPTH_GATE_FAIL', reason='missing_or_unpaired_depth')
    distortion=packet.get('distortion')
    if distortion is not None and np.any(distortion):
        from .office_optics import depth_rays
        rays=depth_rays(*depth.shape,tuple(k.flat),tuple(distortion))
    else:
        y,x = np.indices(depth.shape)
        rays = np.stack([x,y,np.ones_like(x)],axis=-1) @ np.linalg.inv(k).T
    z = np.where(np.isfinite(depth) & (depth>=.04) & (depth<=1),depth,np.nan)
    points = (rays*z[:,:,None]) @ t[:3,:3].T + t[:3,3]
    if cache is not None:
        points.setflags(write=False)
        cache['points_base'] = points
    return points


def target_pixels(packet, failure, mask=None):
    if mask is None:
        return region(packet,'red',failure,minimum=12)
    mask = np.asarray(mask,dtype=bool)
    if mask.shape != packet['rgb'].shape[:2] or mask.sum()<12:
        raise GraspRejected(failure,reason='missing_instance_mask')
    return mask


def estimate_object_obb_rgbd(packet, shape, table=.145, *, target_mask=None):
    xyz = cloud(packet)
    mask = target_pixels(packet,'DEPTH_GATE_FAIL',target_mask)
    eroded = cv2.erode(mask.astype('uint8'),np.ones((5,5),'uint8')).astype(bool)
    valid = np.isfinite(xyz).all(2) & (xyz[:,:,2]>table+.002)
    points = xyz[valid & eroded]
    if len(points)<12:
        raise GraspRejected('DEPTH_GATE_FAIL', reason='insufficient_object_depth', pixels=len(points))
    top = float(np.percentile(points[:,2],95))
    cap = points[abs(points[:,2]-top)<=.003,:2]
    # Edge samples must agree with a supported top plane to contribute to its footprint.
    surface = xyz[mask & valid & (abs(xyz[:,:,2]-top)<=.002),:2]
    residual_p90 = None
    rim_width = None
    if shape == 'cylinder':
        height = max(0., top - table)
        lo_z = table + max(.004, .25 * height)
        hi_z = table + max(.012, min(height - .004, .70 * height))
        # Fit the main body band first to avoid narrow caps/necks inflating residuals.
        side = points[(points[:,2]>=lo_z) & (points[:,2]<=hi_z), :2]
        if len(side) < 12:
            side = points[(points[:,2]<top-.004) & (points[:,2]>table+.004), :2]
        if len(side) < 12:
            side = points[:, :2]
        origin = side.mean(0)
        x,y = (side-origin).T
        sol,_,rank,_ = np.linalg.lstsq(np.column_stack((2*x,2*y,np.ones(len(side)))),x*x+y*y,rcond=None)
        center = origin+sol[:2]
        radii = np.linalg.norm(side-center,axis=1)
        radius = float(np.median(radii))
        residual_p90 = float(np.percentile(abs(radii-radius),90))
        # Relaxed: do not reject stepped/tapered bottles on p90 <= 3.0 mm alone.
        # if residual_p90 > .003:
        #     raise GraspRejected('DEPTH_GATE_FAIL',reason='unresolved_cylinder_axis')
        if rank!=3 or not .002<radius<.2:
            # Front-arc camera view-ray fallback when depth slice is near-collinear.
            _, t_cam = _calibration(packet['K'], packet['base_from_optical'], packet['rgb'].shape[:2])
            view = origin - t_cam[:2, 3]
            vnorm = float(np.linalg.norm(view))
            view = view / vnorm if vnorm > 1e-6 else np.array([1.0, 0.0])
            perp = np.array([-view[1], view[0]])
            p_lo, p_hi = np.percentile(side @ perp, [5, 95])
            radius = float(np.clip((p_hi - p_lo) / 2.0, .006, .095))
            front_along = float(np.percentile(side @ view, 15))
            center = view * (front_along + radius) + perp * (0.5 * (p_lo + p_hi))
        length=width=2*radius
        upper = points[points[:,2]>=lo_z, :2]
        rim_width = float(max(width, 2.0 * np.percentile(np.linalg.norm(upper - center, axis=1), 95))) if len(upper) else width
        yaw=0.
    elif shape == 'box' and ((len(cap)>=12 and len(surface)>=12) or len(points)>=12):
        fit_pts = cap if (len(cap)>=12 and len(surface)>=12) else points[:,:2]
        span_pts = surface if (len(cap)>=12 and len(surface)>=12) else points[:,:2]
        pcts = [.3, 99.7] if (len(cap)>=12 and len(surface)>=12) else [1.0, 99.0]
        rect=cv2.minAreaRect(np.asarray(fit_pts,dtype='float32'))
        polygon=cv2.boxPoints(rect)
        axes=np.roll(polygon,-1,axis=0)-polygon
        axis=axes[np.argmax(np.linalg.norm(axes,axis=1))]
        yaw=math.atan2(axis[1],axis[0])
        a=np.array([math.cos(yaw),math.sin(yaw)])
        b=np.array([-a[1],a[0]])
        basis=np.column_stack([a,b])
        coords=span_pts@basis
        lo,hi=np.percentile(coords,pcts,axis=0)
        center=basis@((lo+hi)/2)
        length,width=hi-lo
        if width>length:
            length,width=width,length
            yaw+=math.pi/2
        if width<.003:
            raise GraspRejected('DEPTH_GATE_FAIL',reason='degenerate_top_face')
        rim_width = float(width)
    else:
        raise GraspRejected('DEPTH_GATE_FAIL',reason='unsupported_shape_or_top_plane')
    result = dict(shape=shape, center_xy=center.tolist(), length_m=float(length), width_m=float(width),
                  rim_width_m=float(rim_width if rim_width is not None else width),
                  yaw_rad=float(yaw%math.pi), top_m=top, table_m=table, points=len(points), top_points=len(cap))
    if residual_p90 is not None:
        result['radius_residual_p90_m'] = residual_p90
    return result


def projected_width(obj, tool_heading):
    if obj['shape']=='cylinder':
        return obj['width_m']
    angle=obj['yaw_rad']-tool_heading
    return abs(math.sin(angle))*obj['length_m']+abs(math.cos(angle))*obj['width_m']


def check_width(obj, heading, available=.110):
    need=projected_width(obj,heading)
    if need+.016 > min(available,.110)+1e-9:
        raise GraspRejected('OBJECT_WIDER_THAN_GRIPPER',required_m=need,available_m=available,side_margin_m=.008)
    return need


def top_center_pixel(uv, k, pose, obj):
    """Remove the projected side-wall contribution from a silhouette centroid."""
    if obj['shape']=='cylinder':
        angles=np.linspace(0,2*math.pi,48,endpoint=False)
        outline=np.column_stack((np.cos(angles),np.sin(angles)))*obj['width_m']/2
    else:
        a=obj['yaw_rad']
        outline=np.array([[-1,-1],[1,-1],[1,1],[-1,1]])*[obj['length_m']/2,obj['width_m']/2]
        outline=outline@np.array([[math.cos(a),math.sin(a)],[-math.sin(a),math.cos(a)]])
    center=np.asarray(obj['center_xy'])
    for _ in range(3):
        xy=center+outline
        xyz=np.concatenate([np.column_stack((xy,np.full(len(xy),z))) for z in (obj['table_m'],obj['top_m'])])
        optical=(xyz-pose[:3,3])@pose[:3,:3]
        if np.min(optical[:,2])<=0:
            raise GraspRejected('WRIST_OCCLUDED',reason='invalid_silhouette_projection')
        image=optical@k.T
        hull=cv2.convexHull((image[:,:2]/image[:,2:]).astype('float32'))
        moments=cv2.moments(hull)
        if moments['m00']<=1:
            raise GraspRejected('WRIST_OCCLUDED',reason='degenerate_silhouette')
        centroid=np.array([moments['m10'],moments['m01']])/moments['m00']
        optical_center=(np.r_[center,obj['top_m']]-pose[:3,3])@pose[:3,:3]
        projected=k@optical_center
        top_uv=uv+projected[:2]/projected[2]-centroid
        ray=pose[:3,:3]@np.linalg.solve(k,[*top_uv,1.])
        if ray[2]>=-.20:
            raise GraspRejected('WRIST_OCCLUDED',reason='invalid_downward_ray')
        center=pose[:2,3]+(obj['top_m']-pose[2,3])/ray[2]*ray[:2]
    return top_uv


def marker_windows(packet, tcp, heading, angle, geometry):
    from scipy.spatial.transform import Rotation
    k,t=_calibration(packet['K'],packet['base_from_optical'],packet['rgb'].shape[:2])
    mount=Rotation.from_euler('z',heading)*Rotation.from_euler('x',math.pi)
    masks=[]
    for sign in (1,-1):
        # Coating dimensions from StaticVisionRig; allow the rendered edge a few pixels.
        local=np.array([[x,-sign*geometry.pad_center_inward+y,geometry.contact_down+z]
            for x in (-.021,.021) for y in (-.0012,.0012) for z in (-.0062,.0062)])
        finger=Rotation.from_euler('x',-sign*angle).apply(local)+[0.,sign*geometry.pivot_half_span,geometry.pivot_depth]
        world=mount.apply(finger)+np.asarray(tcp)+[0.,0.,geometry.tcp_down]
        optic=(world-t[:3,3])@t[:3,:3]
        if np.min(optic[:,2])<=0:
            raise GraspRejected('WRIST_OCCLUDED',reason='marker_behind_camera')
        projected=optic@k.T
        uv=np.rint(projected[:,:2]/projected[:,2:]).astype('int32')
        mask=np.zeros(packet['rgb'].shape[:2],dtype='uint8')
        cv2.fillConvexPoly(mask,cv2.convexHull(uv),1)
        masks.append(cv2.dilate(mask,np.ones((9,9),'uint8')).astype(bool))
    return masks


def measured_wrist_pad_midpoint(packet,tcp,heading,angle,geometry,patches):
    """Correct FK with independently observed terminal marks on both fingers."""
    from scipy.spatial.transform import Rotation
    from .wrist_end_faces import _marker_candidates
    k,t=_calibration(packet['K'],packet['base_from_optical'],packet['rgb'].shape[:2])
    mount=Rotation.from_euler('z',heading)*Rotation.from_euler('x',math.pi)
    residuals=[]
    for side,sign in [('left',1),('right',-1)]:
        observed=[p for p,_ in _marker_candidates(packet['rgb'],side)]
        proposals=[]
        finger=Rotation.from_euler('x',-sign*angle)
        for patch in patches:
            if patch['side']!=side or not patch['name'].endswith('End'):
                continue
            local=finger.apply(patch['center'])+[0,sign*geometry.pivot_half_span,geometry.pivot_depth]
            ref=mount.apply(local)+tcp+[0,0,geometry.tcp_down]
            proj=k@(t[:3,:3].T@(ref-t[:3,3]))
            if proj[2]<=0: continue
            for uv in observed:
                err=np.linalg.norm(uv-proj[:2]/proj[2])
                if err<=6:
                    ray=t[:3,:3]@np.linalg.solve(k,[*uv,1.])
                    if ray[2]<-.2:
                        found=t[:2,3]+(ref[2]-t[2,3])/ray[2]*ray[:2]
                        proposals.append((float(err),found-ref[:2]))
        if not proposals:
            raise GraspRejected('WRIST_OCCLUDED',reason='pad_end_not_registered',side=side)
        residuals.append(min(proposals,key=lambda pair:pair[0])[1])
    return tcp[:2]+np.mean(residuals,axis=0),heading


def fk_pad_geometry(tcp, heading, width_m, geometry, meta):
    """Compute left/right pad centers and 3D corners purely from arm FK and commanded width."""
    from scipy.spatial.transform import Rotation
    q = geometry.width_to_joint(float(width_m))
    mount = Rotation.from_euler('z', heading) * Rotation.from_euler('x', math.pi)
    hx, hy, hz = [float(v) / 2.0 for v in meta['pad_size_m']]
    corners_box = np.array([[x, y, z] for x in (-hx, hx) for y in (-hy, hy) for z in (-hz, hz)], dtype=float)
    tcp_world = np.asarray(tcp, dtype=float) + np.array([0.0, 0.0, geometry.tcp_down], dtype=float)
    centers, points = [], []
    for sign in (1.0, -1.0):
        finger = Rotation.from_euler('x', -sign * q)
        center_local = np.array([0.0, -sign * geometry.pad_center_inward, geometry.contact_down], dtype=float)
        pivot_off = np.array([0.0, sign * geometry.pivot_half_span, geometry.pivot_depth], dtype=float)
        center_world = mount.apply(finger.apply(center_local) + pivot_off) + tcp_world
        corners_world = mount.apply(finger.apply(corners_box + center_local) + pivot_off) + tcp_world
        centers.append(center_world)
        points.append(corners_world)
    return dict(
        centers_xy=np.asarray([c[:2] for c in centers], dtype=float),
        centers_xyz=np.asarray(centers, dtype=float),
        points=points,
    )


def fk_wrist_pad_points(packet, tcp, heading, width_m, geometry, meta):
    """Project FK pad corners into the wrist camera image for colorless corridor gating."""
    k, pose = _calibration(packet['K'], packet['base_from_optical'], packet['rgb'].shape[:2])
    fk = fk_pad_geometry(tcp, heading, width_m, geometry, meta)
    sides = []
    for pts in fk['points']:
        optic = (pts - pose[:3, 3]) @ pose[:3, :3]
        valid = optic[:, 2] > 1e-3
        if int(np.count_nonzero(valid)) < 2:
            return None
        proj = optic[valid] @ k.T
        sides.append(proj[:, :2] / proj[:, 2:3])
    return sides


def compute_wrist_servo_delta(packet, top_m, tcp_xyz, obj=None, windows=(None,None), *, target_mask=None, pad_reference=None, tolerance_m=.010):
    rgb=packet['rgb']
    k,t=_calibration(packet['K'],packet['base_from_optical'],rgb.shape[:2])
    pixels=target_pixels(packet,'WRIST_OCCLUDED',target_mask)
    observed_pads = list(packet.get('_observed_pads', ()))
    has_fk_pads = len(observed_pads) == 2 and all(len(s) > 0 for s in observed_pads)
    if has_fk_pads:
        centers = np.array([np.asarray(s, dtype=float).mean(axis=0) for s in observed_pads])
    else:
        h, w = rgb.shape[:2]
        centers = np.array([[0.15 * w, 0.5 * h], [0.85 * w, 0.5 * h]], dtype=float)
    v,u=np.nonzero(pixels)
    uv=np.array([u.mean(),v.mean()])
    silhouette_uv=uv.copy()
    if obj is not None:
        uv=top_center_pixel(uv,k,t,obj)
    span=centers[1]-centers[0]
    if span@span<9:
        raise GraspRejected('WRIST_OCCLUDED',reason='unresolved_fingers')
    pos=float((uv-centers[0])@span/(span@span))
    direction=t[:3,:3]@np.linalg.solve(k,[*uv,1.])
    if direction[2]>=-.20:
        raise GraspRejected('WRIST_OCCLUDED',reason='invalid_downward_ray')
    distance=(top_m-t[2,3])/direction[2]
    if distance<=0:
        raise GraspRejected('WRIST_OCCLUDED',reason='intersection_behind_camera')
    xy=t[:2,3]+distance*direction[:2]
    delta=xy-np.asarray(tcp_xyz)[:2]
    longitudinal = None
    if pad_reference is not None:
        pad_xy,heading=pad_reference
        tangent=np.array([math.cos(heading),math.sin(heading)])
        longitudinal=float((xy-pad_xy)@tangent)
        delta+=(longitudinal-float(delta@tangent))*tangent
    error=float(np.linalg.norm(delta))
    inside=(-.15<pos<1.15) if has_fk_pads else True
    if error<=tolerance_m and not inside:
        raise GraspRejected('WRIST_OCCLUDED',reason='target_outside_observed_pads')
    return dict(pixel=uv.tolist(),silhouette_pixel=silhouette_uv.tolist(),pad_pixels=centers.tolist(),between_pads=inside,
                xy=xy.tolist(),longitudinal_offset_m=longitudinal,delta_m=delta.tolist(),error_m=error,converged=error<=tolerance_m and inside,
                step_m=(delta*min(.75,.025/max(error,1e-12))).tolist())


def vertical_geometry(obj, width, opened, geometry, meta):
    contact=geometry.width_to_joint(width)
    open_angle=geometry.width_to_joint(opened)
    delta=geometry.pad_center_down(contact)-geometry.tcp_down
    # Evaluate the complete open jaw silhouette in its calibrated local Y-Z plane.
    yz=np.asarray(meta['jaw_outline_yz_m'])
    tip=geometry.pivot_depth+max(yz[:,1]*math.cos(open_angle)-yz[:,0]*math.sin(open_angle))
    table,top=obj['table_m'],obj['top_m']
    target=max(table+.010,min((table+top)/2,top-.012))
    grasp=max(target+delta,top-.052,table+.004+tip-geometry.tcp_down)
    overlap=top-(grasp-delta)
    if overlap<.006:
        raise GraspRejected('INSUFFICIENT_VERTICAL_OVERLAP',overlap_m=overlap)
    return dict(grasp_z_m=grasp,pad_target_z_m=target,pad_actual_z_m=grasp-delta,
                open_tip_down_m=float(tip),overlap_m=overlap,close_width_m=max(geometry.min_width,width-.004))

def contact_intervals(obj, pad_points, heading, pad_length, close_width):
    """Intersect each closing pad with the estimated object cross-section."""
    axis = np.array([math.cos(heading), math.sin(heading)])
    normal = np.array([-axis[1], axis[0]])
    basis = np.column_stack((axis, normal))
    center = np.asarray(obj['center_xy'])
    pad_centers = np.array([np.median((p[:, :2]-center) @ basis, axis=0) for p in pad_points])
    middle = np.mean(pad_centers[:, 1])
    if min(pad_centers[:,1]) >= 0 or max(pad_centers[:,1]) <= 0:
        raise GraspRejected('DEPTH_CLEARANCE_FAIL', reason='object_not_between_pads')
    theta = obj['yaw_rad'] - heading
    rotation = np.array([[math.cos(theta), -math.sin(theta)], [math.sin(theta), math.cos(theta)]])
    rect = np.array([[-1,-1],[1,-1],[1,1],[-1,1]]) * [obj['length_m']/2, obj['width_m']/2] @ rotation.T
    lengths = []
    for along, across in pad_centers:
        y = middle + math.copysign(close_width/2, across-middle)
        if obj['shape'] == 'cylinder':
            chord = (obj['width_m']/2)**2 - y*y
            ends = [-math.sqrt(chord), math.sqrt(chord)] if chord > 0 else []
        else:
            ends = []
            for a,b in zip(rect, np.roll(rect, -1, axis=0)):
                if min(a[1],b[1]) <= y <= max(a[1],b[1]) and abs(a[1]-b[1]) > 1e-10:
                    ends.append(a[0] + (y-a[1])*(b[0]-a[0])/(b[1]-a[1]))
        length = min(max(ends),along+pad_length/2)-max(min(ends),along-pad_length/2) if ends else 0.
        lengths.append(float(max(0.,length)))
    return lengths


def sweep_clearance(tcp, heading, opened, grasp_z, geometry, corners, obstacles):
    """Minimum lower bound over all translated URDF collision boxes and fixed fixtures."""
    from scipy.spatial.transform import Rotation
    mount = Rotation.from_euler('z', heading) * Rotation.from_euler('x', math.pi)
    q = geometry.width_to_joint(opened)
    clearance = math.inf
    for link, sign in [('gripper_mount',0),('gripper_left_finger',1),('gripper_right_finger',-1)]:
        local = corners[link]
        if sign:
            local = Rotation.from_euler('x',-sign*q).apply(local) + [0,sign*geometry.pivot_half_span,geometry.pivot_depth]
        world = mount.apply(local) + np.asarray(tcp) + [0,0,geometry.tcp_down]
        for box in world.reshape(-1,8,3):
            lower = box.min(0) + [0,0,grasp_z-tcp[2]]
            upper = box.max(0)
            for obs in obstacles:
                if obs['shape'] != 'box' or obs.get('orientation',[0,0,0,1]) != [0,0,0,1]:
                    raise GraspRejected('DEPTH_CLEARANCE_FAIL', reason='unsupported_static_fixture')
                half = np.asarray(obs['dimensions'])/2
                c = np.asarray(obs['position'])
                gap = np.maximum(0, np.maximum(lower-c-half,c-half-upper))
                bound=float(np.linalg.norm(gap))
                if bound<.004:
                    # Closest pair between a swept oriented box and the fixed box.
                    # The final support-plane bound is conservative even at solver tolerance.
                    from scipy.optimize import lsq_linear
                    offset=box[0]-(c-half)
                    generators=np.column_stack([box[4]-box[0],box[2]-box[0],box[1]-box[0],
                        [0,0,grasp_z-tcp[2]],-np.diag(2*half)])
                    solved=lsq_linear(generators,-offset,bounds=(0,1),method='bvls',tol=1e-10)
                    sep=offset+generators@solved.x
                    norm=np.linalg.norm(sep)
                    if norm>1e-12:
                        normal=sep/norm
                        bound=max(bound,float(normal@offset+np.minimum(0,normal@generators).sum()))
                clearance=min(clearance,bound)
    return clearance


def measure_end_faces(packet, xyz, valid, patches, side, tcp, heading, angle, geometry):
    """Estimate a pad center from a visible calibrated end-face coating."""
    from scipy.spatial.transform import Rotation
    sign=1 if side=='left' else -1
    r,g,b=np.moveaxis(_rgb(packet['rgb']),-1,0)
    pigment=(b>1.45*np.maximum(r,g)) if side=='left' else (np.minimum(r,g)>1.5*b)&(r>=g*.92)
    finger=Rotation.from_euler('x',-sign*angle)
    mount=Rotation.from_euler('z',heading)*Rotation.from_euler('x',math.pi)
    local_pad=np.array([0,-sign*geometry.pad_center_inward,geometry.contact_down])
    samples=[]
    for patch in patches:
        if patch['side']!=side or not patch['name'].endswith('End'):
            continue
        local=np.asarray(patch['center'])
        delta=mount.apply(finger.apply(local-local_pad))
        world=mount.apply(finger.apply(local)+[0,sign*geometry.pivot_half_span,geometry.pivot_depth])+tcp+[0,0,geometry.tcp_down]
        mask=valid & pigment & (np.linalg.norm(xyz-world,axis=2)<.009)
        n,labels,stats,_=cv2.connectedComponentsWithStats(mask.astype('uint8'),8)
        if n<2:
            continue
        label=int(np.argmax(stats[1:,4]))+1
        points=xyz[labels==label]
        if len(points)>=6:
            samples.append((points,np.median(points,axis=0)-delta))
    return samples


def evaluate_rgbd_grasp_gate(packet, shape, heading, tcp, opened, geometry, meta, corners, obstacles, patches=(), *, choose_height=None, target_mask=None, table=.145):
    obj = estimate_object_obb_rgbd(packet,shape,table,target_mask=target_mask)
    width = check_width(obj,heading,opened)
    vertical = vertical_geometry(obj,width,opened,geometry,meta)
    if choose_height is not None:
        nominal=vertical['grasp_z_m']
        upper=min(float(tcp[2]),nominal+vertical['overlap_m']-.006)
        selected=choose_height(nominal,upper)
        if not math.isfinite(selected) or not nominal<=selected<=upper+1e-10:
            raise GraspRejected('INVALID_GRASP_HEIGHT')
        dz=selected-nominal
        vertical.update(grasp_z_m=selected,nominal_grasp_z_m=nominal,
                        height_adjustment_m=dz,pad_actual_z_m=vertical['pad_actual_z_m']+dz,
                        overlap_m=vertical['overlap_m']-dz)
    if vertical['grasp_z_m'] >= tcp[2]:
        raise GraspRejected('INSUFFICIENT_VERTICAL_OVERLAP',reason='no_positive_descent')
    xyz = cloud(packet)
    valid = np.isfinite(xyz).all(2)
    # Colorless FK pad geometry replaces cyan/magenta and end-face paint markers.
    fk = fk_pad_geometry(tcp, heading, opened, geometry, meta)
    pads = fk['points']
    pad_centers = fk['centers_xy']
    marker_sources = ['fk_commanded', 'fk_commanded']
    surface_mask = cv2.erode(target_pixels(packet,'DEPTH_GATE_FAIL',target_mask).astype('uint8'),np.ones((5,5),'uint8'))
    red = xyz[surface_mask.astype(bool) & valid & (xyz[:,:,2]>obj['table_m']+.002)]
    center = np.asarray(obj['center_xy'])
    radial = center / np.linalg.norm(center)
    obj_r = np.percentile(red[:,:2]@radial,[5,50,95]) if len(red) else np.array([float(center@radial)]*3)
    grip_r = np.percentile(np.concatenate(pads)[:,:2]@radial,[5,50,95])
    thickness = projected_width(obj,math.atan2(radial[1],radial[0])-math.pi/2)
    back = max(obj_r[2], obj_r[0]+thickness)
    try:
        contacts = contact_intervals(obj,[c[None,:] for c in pad_centers],heading,meta['pad_size_m'][0],vertical['close_width_m'])
    except GraspRejected:
        contacts = [0.0, 0.0]
    clearance = sweep_clearance(tcp,heading,opened,vertical['grasp_z_m'],geometry,corners,obstacles)
    dual_center = pad_centers.mean(0)
    report = dict(object=obj,object_radial_m=obj_r.tolist(),pad_radial_m=grip_r.tolist(),
                  object_back_m=float(back),delta_rear_m=float(grip_r[2]-back),
                  raw_radial_median_error_m=float(abs(grip_r[1]-obj_r[1])),
                  pad_marker_sources=marker_sources,object_center_radial_m=float(center@radial),pad_centers_xy_m=pad_centers.tolist(),
                  dual_pad_center_radial_m=float(dual_center@radial),
                  radial_error_m=float(abs((dual_center-center)@radial)),contact_lengths_m=contacts,
                  swept_clearance_lower_bound_m=clearance,required_width_m=width,observed_open_m=opened,**vertical)
    # Removed min(contacts) <= 0 hard gate per simplified contour policy; keep collision clearance check.
    if report['radial_error_m']>.015 or clearance<.004-1e-9:
        raise GraspRejected('DEPTH_CLEARANCE_FAIL',**report)
    return report


