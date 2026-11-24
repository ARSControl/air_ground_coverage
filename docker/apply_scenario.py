"""Stage, validate and distribute a shared scenario using Python and SSH stdin."""
import base64
import difflib
import hashlib
import inspect
import json
from pathlib import Path
import shlex


def host_operation(request):
    # Self-contained: this function is sent to hosts, so no new onboard helper is required.
    import base64, hashlib, json, os, time
    from pathlib import Path
    digest=lambda data:hashlib.sha256(data).hexdigest()
    path=Path(request.get('config','docker/deployment.local.json')).expanduser()
    raw=path.read_bytes();config=json.loads(raw);scenario=Path(config['scenario'])
    content=scenario.read_bytes()
    if request['action']=='inspect':
        return dict(config=config,config_digest=digest(raw),scenario_digest=digest(content),content=base64.b64encode(content).decode())
    if digest(raw)!=request['expected_config'] or digest(content)!=request['expected_scenario']:
        raise ValueError('host settings/scenario changed during preparation; rerun apply-scenario')
    new=base64.b64decode(request['content'],validate=True);sha=digest(new)
    stage=scenario.with_name(scenario.name+'.pending.'+sha+'.yaml')
    if request['action']=='stage':
        stage.write_bytes(new)
        return dict(path=str(stage),digest=sha)
    if request['action']!='commit' or request['digest']!=sha or digest(stage.read_bytes())!=sha:
        raise ValueError('invalid staged scenario')
    suffix='.backup.'+str(time.time_ns())
    scenario.with_name(scenario.name+suffix).write_bytes(content)
    path.with_name(path.name+suffix).write_bytes(raw)
    config['scenario_sha256']=sha
    pending=path.with_name(path.name+'.pending')
    pending.write_text(json.dumps(config,indent=2)+'\n')
    os.replace(stage,scenario);os.replace(pending,path)
    return dict(digest=sha)


def apply(config, *, run, transport, host_command, confirm):
    hosts=[config['laptop'],*config['drones']]
    sitl=config.get('mode')=='sitl'
    if sitl:
        master=Path(hosts[0]['scenario']);raw=master.read_bytes()
        script="import json,yaml; m=yaml.safe_load(open('/config/scenario.yaml')); print(json.dumps({v['id']:{'role':v['role'],'altitude_m':v['altitude_m']} for v in m['vehicles']}))"
        cmd=['docker','run','--rm','--network','none','--mount','type=bind,source='+str(master)+',target=/config/scenario.yaml,readonly',
             '--entrypoint','python3',hosts[0]['image'],'-c',script]
        summary=json.loads(run(transport(hosts[0],shlex.join(cmd),False),capture_output=True,text=True).stdout)
        if set(summary)!={h['vehicle'] for h in hosts[1:]}:raise ValueError('include every scenario drone')
        print('Shared SITL scenario',master,'SHA-256',hashlib.sha256(raw).hexdigest());print(json.dumps(summary,indent=2))
        for host in hosts:run(host_command(host,['validate']))
        if not confirm('Confirm all simulated drones are landed: recreate shared-scenario services with motion DISABLED'):return
        if master.read_bytes()!=raw:raise ValueError('scenario changed during confirmation')
        for host in hosts:run(host_command(host,['stop']))
        for host in hosts:run(host_command(host,['up','--force-recreate']))
        print('Shared SITL scenario applied; motion disabled.');return
    source=inspect.getsource(host_operation)+'\nimport json,sys\nprint(json.dumps(host_operation(json.load(sys.stdin))))\n'
    def rpc(host,request):
        result=run(transport(host,'python3 -c '+shlex.quote(source),False),input=json.dumps(request),text=True,capture_output=True,timeout=45)
        return json.loads(result.stdout)
    rows=[rpc(h,{'action':'inspect'}) for h in hosts]
    master=rows[0]['content'];raw=base64.b64decode(master);sha=hashlib.sha256(raw).hexdigest()
    staged=[]
    for i,(host,row) in enumerate(zip(hosts,rows)):
        c=row['config']
        help_result=run(transport(host,'python3 docker/deploy.py up --help',False),capture_output=True,text=True)
        if '--force-recreate' not in help_result.stdout:
            raise ValueError('Update this repository on '+host.get('host','laptop')+' before applying a scenario')
        if c['role']!=('laptop' if i==0 else 'drone') or c.get('vehicle_id')!=host.get('vehicle') or c['domain']!=0:
            raise ValueError('host role/identity/domain mismatch: '+host.get('host','laptop'))
        request=dict(action='stage',expected_config=row['config_digest'],expected_scenario=row['scenario_digest'],content=master)
        stage=rpc(host,request);staged.append(request)
        # Validate using each host's existing image and exact staged YAML, without ROS/network.
        cmd=['docker','run','--rm','--network','none','-e','MFGP_SCENARIO=/config/scenario.yaml',
             '--mount','type=bind,source='+stage['path']+',target=/config/scenario.yaml,readonly',
             c['image'],'docker.validate_deployment','--role',c['role']]
        if c['role']=='drone':cmd+=['--vehicle',c['vehicle_id']]
        run(transport(host,shlex.join(cmd),False))
    # Obtain YAML summaries in the existing laptop image; host Python stays stdlib-only.
    script="import json,sys,yaml; m=yaml.safe_load(sys.stdin.read()); print(json.dumps({v['id']:{'namespace':v['namespace'],'role':v['role'],'altitude_m':v['altitude_m']} for v in m['vehicles']}))"
    def summary(content):
        cmd=['docker','run','--rm','-i','--network','none','--entrypoint','python3',rows[0]['config']['image'],'-c',script]
        return json.loads(run(transport(hosts[0],shlex.join(cmd),False),input=base64.b64decode(content).decode(),capture_output=True,text=True).stdout)
    proposed=summary(master)
    if set(proposed)!={h['vehicle'] for h in hosts[1:]}:
        raise ValueError('apply-scenario requires every scenario drone in the host list; do not use a partial team')
    print('Proposed scenario:',rows[0]['config']['scenario'],'SHA-256:',sha)
    print(json.dumps(proposed,indent=2))
    for host,row in zip(hosts[1:],rows[1:]):
        old=summary(row['content'])
        changes={v:dict(before=old.get(v),after=proposed.get(v)) for v in set(old)|set(proposed) if old.get(v)!=proposed.get(v)}
        print(host['host']+': '+json.dumps(changes,sort_keys=True))
        print(''.join(difflib.unified_diff(base64.b64decode(row['content']).decode().splitlines(True),raw.decode().splitlines(True),fromfile=host['host']+'/current',tofile='laptop/proposed')))
    if not confirm('Confirm ALL drones are landed: stop services, apply this scenario on ALL hosts and recreate with motion DISABLED'):
        print('Canceled; active files/services unchanged. Validated staging files retained.');return
    # Stop everyone before any commit; partial failure never restarts a mismatched team.
    for host in hosts:run(host_command(host,['stop']))
    for host,request in zip(hosts,staged):rpc(host,dict(request,action='commit',digest=sha))
    for host in hosts:
        row=rpc(host,{'action':'inspect'})
        if row['scenario_digest']!=sha or row['config']['scenario_sha256']!=sha:
            raise ValueError('post-apply hash verification failed; services remain stopped')
        run(host_command(host,['validate']))
    for host in hosts:run(host_command(host,['up','--force-recreate']))
    print('Scenario applied and hashes verified on all hosts. Services recreated with motion disabled.')
