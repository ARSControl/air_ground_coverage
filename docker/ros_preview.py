"""Collect read-only snapshots, then run an optional prediction. No flight clients."""
import argparse
import json
import math
from pathlib import Path
import time
import yaml
from docker.deployment_settings import scenario_path
from docker.preview_rollout import validate_snapshot, save_prediction


def collect(manifest, ground_anchor=None):
    import rclpy
    from std_srvs.srv import Trigger
    rclpy.init();node=rclpy.create_node('mfgp_preview_collector')
    try:
        def fetch(name):
            client=node.create_client(Trigger,'/mfgp/preview_snapshot/'+name)
            try:
                if not client.wait_for_service(timeout_sec=10.):raise RuntimeError('snapshot endpoint unavailable: '+name+'; rebuild/recreate runtime images')
                future=client.call_async(Trigger.Request())
                rclpy.spin_until_future_complete(node,future,timeout_sec=10.)
                if not future.done():raise RuntimeError('snapshot timeout: '+name)
                result=future.result()
                if not result.success:raise RuntimeError(name+': '+result.message)
                return json.loads(result.message)
            finally:node.destroy_client(client)
        central=fetch('central')
        agents={v['id']:fetch(v['id']) for v in manifest['vehicles']}
        from docker.preview_services import ground_frame
        agents,ground_anchor=ground_frame(agents,manifest,ground_anchor)
        snapshot=dict(schema_version=1,manifest=manifest,central=central,agents=agents,ground_anchor=ground_anchor)
        validate_snapshot(snapshot)
        return snapshot
    finally:
        node.destroy_node();rclpy.shutdown()


def drift(before,after,tolerance=.5):
    reasons=[]
    if before['central']['scenario_hash']!=after['central']['scenario_hash']:reasons.append('scenario changed')
    for vid,a in before['agents'].items():
        b=after['agents'][vid]
        if a['pose']['frame_session']!=b['pose']['frame_session']:reasons.append(vid+': registration changed')
        if math.dist(a['pose']['position'],b['pose']['position'])>tolerance:reasons.append(vid+': moved more than 0.5 m')
    return reasons


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--horizon',type=float,default=30.);p.add_argument('--output',required=True,type=Path)
    args=p.parse_args(argv)
    if not math.isfinite(args.horizon) or not 0<args.horizon<=120:p.error('horizon must be in (0,120] seconds')
    manifest=yaml.safe_load(Path(scenario_path()).read_text())
    print('Collecting read-only snapshots; all vehicles must be disarmed on the ground or registered in HOLD.',flush=True)
    snapshot=collect(manifest)
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.with_suffix('.snapshot.json').write_text(json.dumps(snapshot,allow_nan=False)+'\n')
    print('Running isolated ideal-tracking prediction; no flight commands will be sent.',flush=True)
    report=save_prediction(snapshot,args.output,args.horizon)
    try:reasons=drift(snapshot,collect(manifest,snapshot.get('ground_anchor')))
    except (RuntimeError,ValueError) as exc:reasons=['could not recheck live state: '+str(exc)]
    validity=dict(checked_at=time.time(),stale=bool(reasons),reasons=reasons,
                  note='Position/session check only; posterior/planner may evolve in HOLD. Preview is never flight clearance.')
    report['preview']['live_validation']=validity
    args.output.write_text(json.dumps(report,indent=2)+'\n')
    from docker.replay_sitl import MissionReplay
    from docker.replay_web import export
    with args.output.with_suffix('.events.jsonl').open() as stream:
        events=[json.loads(line) for line in stream if line.strip()]
    export(MissionReplay(report,events,manifest),args.output.with_suffix('.html'),title='PREDICTED · '+args.output.stem)
    args.output.with_suffix('.validity.json').write_text(json.dumps(validity,indent=2)+'\n')
    print(json.dumps(dict(prediction=report['preview'],validity=validity,html=str(args.output.with_suffix('.html'))),indent=2))


if __name__=='__main__':main()
