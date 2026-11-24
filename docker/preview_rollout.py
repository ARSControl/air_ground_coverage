"""Optional isolated ideal-tracking forecast from a validated JSON snapshot."""
import argparse
import copy
import json
import math
from pathlib import Path
from time import perf_counter
import numpy as np
from docker.preview_state import restore_runtime, restore_planner
from docker.deployment_settings import DeploymentSettings
from docker.deployment_command_gate import accepted_velocity
from docker.deployment_obstacle_filter import ObstacleFilter


def validate_snapshot(snapshot):
    if snapshot.get('schema_version')!=1:raise ValueError('unsupported preview snapshot schema')
    manifest=snapshot['manifest']; central=snapshot['central']; agents=snapshot['agents']
    ids={v['id'] for v in manifest['vehicles']}
    if set(agents)!=ids:raise ValueError('snapshot must include every scenario vehicle')
    sessions=set(); stamps=[central['captured_at']]
    for vid,a in agents.items():
        p=a['pose'];stamps.append(a['captured_at']);sessions.add(p['frame_session'])
        if a['state']!='HOLD' and not (a['state']=='IDLE' and a.get('pose_source')=='ground_telemetry' and p['frame_session'].startswith('preview-ground:')):
            raise ValueError('preview requires landed IDLE or HOLD')
        if a['scenario_hash']!=central['scenario_hash'] or p['scenario_hash']!=central['scenario_hash'] or p['vehicle_id']!=vid:
            raise ValueError('snapshot identity mismatch')
        if len(p['position'])!=2 or not all(math.isfinite(x) for x in [*p['position'],p['heading']]):raise ValueError('invalid starting pose')
        if not 0<=a['captured_at']-p['timestamp']<=DeploymentSettings.from_manifest(manifest).pose_age:raise ValueError('stale snapshot pose')
    if len(sessions)!=1 or not next(iter(sessions)):raise ValueError('snapshot registration session mismatch')
    if not all(math.isfinite(t) for t in stamps) or max(stamps)-min(stamps)>5.:raise ValueError('snapshot collection exceeds five-second window')
    return max(stamps)


def rollout(snapshot, *, horizon=30.):
    if not math.isfinite(horizon) or not 0<horizon<=120:raise ValueError('preview horizon must be in (0,120] seconds')
    started=perf_counter();start=validate_snapshot(snapshot)
    manifest=snapshot['manifest'];settings=DeploymentSettings.from_manifest(manifest)
    runtime=restore_runtime(manifest,snapshot['central'])
    identity=runtime.scenario.scenario_hash
    target=copy.deepcopy(snapshot['central']['target']);target['timestamp']=start
    vehicles=manifest['vehicles'];agents=snapshot['agents']
    poses={v:copy.deepcopy(a['pose']) for v,a in agents.items()}
    planners={v:restore_planner(manifest,target,v,a['planner']) for v,a in agents.items()}
    filters={v['id']:ObstacleFilter(manifest,v['role']) for v in vehicles}
    plans={};events=[];warnings=[]
    roles={v['id']:v['role'] for v in vehicles}
    next_sample={v['id']:0. for v in vehicles};next_plan=0.;next_central=0.
    dt=min(1/settings.command_hz,settings.planner_period,.1,*(v['sensor']['period_s'] for v in vehicles))
    elapsed=0.;cycle=0
    def record(topic,data,now):events.append(dict(topic=topic,received_at=now,data=copy.deepcopy(data)))
    record('aerial_target',target,start)
    while True:
        now=start+elapsed
        for pose in poses.values():
            pose['timestamp']=now
            record('pose',pose,now)
        if elapsed>=horizon-1e-9:break
        for v in vehicles:
            vid=v['id'];p=poses[vid]
            if elapsed+1e-9>=next_sample[vid]:
                response=runtime.sample(dict(scenario_hash=identity,vehicle_id=vid,request_id=f'preview:{cycle}:{vid}',timestamp=now,position=p['position'],heading=p['heading']))
                record('sample_response',response,now)
                next_sample[vid]+=float(v['sensor']['period_s'])
        if elapsed+1e-9>=next_central:
            packet=runtime.tick(now)
            if packet is not None:target=packet
            target=dict(target,timestamp=now)
            record('aerial_target',target,now)
            next_central+=.1
        if elapsed+1e-9>=next_plan:
            for planner in planners.values():
                for pose in poses.values():planner.receive_pose(copy.deepcopy(pose))
            for vid,planner in planners.items():
                try:
                    plans[vid]=planner.plan(target,now)
                    record('proposed_velocity',plans[vid],now)
                except (ValueError,TypeError,KeyError) as exc:
                    plans.pop(vid,None);warnings.append(dict(time_s=elapsed,vehicle=vid,reason=str(exc)))
            next_plan+=settings.planner_period
        step=min(dt,horizon-elapsed)
        for vid,p in poses.items():
            velocity=accepted_velocity(plans.get(vid,{}),identity,vid,now,registered=True,mission=True,
                max_speed=settings.max_speed_for_role(roles[vid]),position=p['position'],bounds=settings.bounds,
                margin=settings.margin,horizon=settings.horizon,frame_session=p['frame_session'],
                lease_required=False,obstacle_filter=filters[vid])
            if velocity is None:
                warnings.append(dict(time_s=elapsed,vehicle=vid,reason='proposal rejected; ideal vehicle held'))
                velocity=(0.,0.,None)
            if filters[vid].last_status not in ('disabled','nominal'):
                warnings.append(dict(time_s=elapsed,vehicle=vid,reason=filters[vid].last_status))
            record('preview_velocity',dict(vehicle_id=vid,velocity=list(velocity[:2])),now)
            p['position']=(np.asarray(p['position'])+step*np.asarray(velocity[:2])).tolist()
            if velocity[2] is not None:p['heading']=velocity[2]
        cycle+=1;elapsed=min(horizon,cycle*dt)
    duration=perf_counter()-started
    report=dict(scenario_hash=identity,timestamp=start+horizon,vehicles={v['id']:{'role':v['role']} for v in vehicles},
                prediction=True,ready=False,preview=dict(horizon_s=horizon,computation_s=duration,
                simulated_seconds_per_wall_second=horizon/max(duration,1e-9),snapshot_time=start,
                initial_positions={v:a['pose']['position'] for v,a in agents.items()},warnings=warnings,
                initialization=snapshot['central'].get('initialization','retained_posterior'),
                starts_before_takeoff=all(a['state']=='IDLE' for a in agents.values()),
                empty_planner_history=[v for v,a in agents.items() if roles[v]=='aerial' and a['planner'] is None],
                assumed_altitudes_m={v['id']:v['altitude_m'] for v in vehicles},
                model='ideal planar tracking; scenario sensing; reset timer phases; no network/flight dynamics'))
    return dict(report=report,events=events)


def save_prediction(snapshot,output,horizon):
    from docker.replay_sitl import MissionReplay
    from docker.replay_web import export
    result=rollout(snapshot,horizon=horizon)
    output=Path(output);output.parent.mkdir(parents=True,exist_ok=True)
    output.write_text(json.dumps(result['report'],indent=2)+'\n')
    output.with_suffix('.events.jsonl').write_text(''.join(json.dumps(e,allow_nan=False)+'\n' for e in result['events']))
    output.with_suffix('.scenario.json').write_text(json.dumps(snapshot['manifest'],indent=2)+'\n')
    export(MissionReplay(result['report'],result['events'],snapshot['manifest']),output.with_suffix('.html'),title='PREDICTED · '+output.stem)
    return result['report']


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('snapshot',type=Path);p.add_argument('--output',required=True,type=Path);p.add_argument('--horizon',type=float,default=30.)
    a=p.parse_args(argv);report=save_prediction(json.loads(a.snapshot.read_text()),a.output,a.horizon)
    print(json.dumps(report['preview'],indent=2))


if __name__=='__main__':main()
