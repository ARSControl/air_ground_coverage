"""Read-only ROS snapshot endpoints for an explicitly requested preview."""
import json
from docker.preview_state import central_state, planner_state


def install_central_snapshot(node):
    from std_srvs.srv import Trigger
    def snapshot(request,response):
        try:
            if node.updates.failed:raise ValueError('central update failure unresolved')
            now=node.get_clock().now().nanoseconds*1e-9
            value=central_state(node.runtime,node.updates.cached,now)
            response.message=json.dumps(value,allow_nan=False);response.success=True
        except (ValueError,TypeError) as exc:
            response.success=False;response.message=str(exc)
        return response
    return node.create_service(Trigger,'/mfgp/preview_snapshot/central',snapshot)


def agent_snapshot(node, now):
    """Ground preview is independent of live registration; moving flight is rejected."""
    hb=node.heartbeat
    if hb is None or hb.px4_failsafe or not hb.local_position_valid:
        raise ValueError('preview requires valid local telemetry without failsafe')
    stamp=hb.stamp.sec+hb.stamp.nanosec*1e-9
    if not 0<=now-stamp<=node.settings.pose_age:raise ValueError('stale pose')
    ground=hb.state_label=='IDLE' and not hb.armed and hb.landed
    if ground:
        if not hb.global_position_valid:raise ValueError('ground preview requires valid global position')
        position=[hb.x,hb.y];session=None
    else:
        if hb.state_label!='HOLD' or not hb.armed or hb.landed:
            raise ValueError('preview requires disarmed landed IDLE or airborne HOLD')
        if not node._altitude_ok():raise ValueError('wrong altitude')
        if node.gate.offset is None or now>=node.offset_expiry or not node.frame_session:
            raise ValueError('airborne preview needs current common-frame registration')
        position=[hb.x+node.gate.offset[0],hb.y+node.gate.offset[1]];session=node.frame_session
    import math
    if not all(math.isfinite(x) for x in [*position,hb.yaw]):raise ValueError('invalid pose values')
    pose=dict(scenario_hash=node.expected_hash,vehicle_id=node.vehicle_id,timestamp=stamp,
              position=position,heading=hb.yaw,frame_session=session)
    value=dict(scenario_hash=node.expected_hash,captured_at=now,state=hb.state_label,pose=pose,
               pose_source='ground_telemetry' if ground else 'live_registration',planner=planner_state(node.planner))
    if ground:
        if not math.isfinite(hb.lat) or not math.isfinite(hb.lon) or abs(hb.lat)>90 or abs(hb.lon)>180:
            raise ValueError('invalid global coordinates')
        value['geodetic']=[hb.lat,hb.lon,0.]
    return value


def ground_frame(agents,manifest,anchor=None):
    """Aligned-NED, surface-WGS84 projection used only by the preview clone."""
    import copy
    from src.core.global_reference import geodetic_to_local_ne
    result=copy.deepcopy(agents)
    sources={a.get('pose_source','live_registration') for a in agents.values()}
    if sources=={'live_registration'}:return result,None
    if sources!={'ground_telemetry'}:raise ValueError('preview needs all drones landed or all registered in HOLD')
    ref=manifest['vehicles'][0]['id']
    if anchor is None:anchor=dict(reference_id=ref,geodetic=agents[ref]['geodetic'],local=agents[ref]['pose']['position'])
    if anchor['reference_id']!=ref:raise ValueError('ground reference changed')
    for a in result.values():
        offset=geodetic_to_local_ne(a['geodetic'],anchor['geodetic'])
        a['pose']['position']=[float(anchor['local'][i]+offset[i]) for i in range(2)]
        a['pose']['frame_session']='preview-ground:'+ref
    return result,copy.deepcopy(anchor)


def install_agent_snapshot(node):
    from std_srvs.srv import Trigger
    def snapshot(request,response):
        try:
            value=agent_snapshot(node,node.get_clock().now().nanoseconds*1e-9)
            response.message=json.dumps(value,allow_nan=False);response.success=True
        except (ValueError,TypeError) as exc:
            response.success=False;response.message=str(exc)
        return response
    return node.create_service(Trigger,'/mfgp/preview_snapshot/'+node.vehicle_id,snapshot)
