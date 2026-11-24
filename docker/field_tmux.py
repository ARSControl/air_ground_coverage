"""Interactive field operations using existing per-host deployment settings."""
import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import re
import shlex
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))


def load(path, count):
    config = json.loads(Path(path).read_text())
    if not re.fullmatch(r'[A-Za-z0-9_-]+', config['session']):
        raise ValueError('session must contain only letters, digits, underscores or hyphens')
    mode = config.get('mode', 'hardware')
    if mode not in ('hardware', 'sitl'):
        raise ValueError('mode must be hardware or sitl')
    domain = config.get('domain', 42 if mode == 'sitl' else 0)
    if not isinstance(domain, int) or not 0 <= domain <= 101:
        raise ValueError('domain must be in 0..101')
    if mode == 'hardware' and domain != 0:
        raise ValueError('hardware workflow requires domain 0')
    drones = config['drones']
    if count is not None:
        if not 1 <= count <= len(drones):
            raise ValueError('--drones must select between 1 and the configured count')
        drones = drones[:count]
    if not drones:
        raise ValueError('configure at least one drone')
    for key in (('host', 'vehicle') if mode == 'hardware' else ('vehicle',)):
        if len({d[key] for d in drones}) != len(drones):
            raise ValueError(f'duplicate drone {key}')
    for d in drones:
        if mode == 'hardware' and not re.fullmatch(r'[A-Za-z0-9_][A-Za-z0-9_.@-]*', d['host']):
            raise ValueError('host must be an SSH alias or user@hostname; configure ports in ~/.ssh/config')
        if not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]*', d['vehicle']):
            raise ValueError('invalid vehicle ID')
        d.setdefault('repo', '~/air_ground_coverage')
    config['drones'] = drones
    config['laptop'].setdefault('repo', str(ROOT))
    if 'host' in config['laptop']:
        raise ValueError('laptop must be local')
    if mode == 'sitl':
        scenario = Path(config['scenario']).expanduser()
        if not scenario.is_absolute():
            scenario = ROOT/scenario
        scenario = scenario.resolve(strict=True)
        for host in [config['laptop'], *drones]:
            if 'host' in host:
                raise ValueError('SITL uses local containers; omit SSH host')
            host.update(mode='sitl', repo=str(ROOT), domain=domain,
                        scenario=str(scenario), image=config.get('image', 'mfgp-deployment:local'),
                        project=config['session'])
    return config


def repo_shell(path):
    return '"$HOME"/'+shlex.quote(path[2:]) if path.startswith('~/') else shlex.quote(path)


def shell(host, body):
    return f'cd {repo_shell(host["repo"])} && export ROS_DOMAIN_ID={host.get("domain", 0)} && {body}'


def transport(host, body, interactive=True):
    command = shell(host, body)
    if 'host' in host:
        return ['ssh', '-tt' if interactive else '-T', '-o', 'ConnectTimeout=10', host['host'], command]
    return ['bash', '-c', command]


def deployment_body(host, args):
    if host.get('mode') != 'sitl':
        return shlex.join(['python3', 'docker/deploy.py', *args])
    action, *extra = args
    vehicle = host.get('vehicle')
    project = host['project'] + ('_'+vehicle if vehicle else '_laptop')
    compose = ['docker', 'compose', '-f', 'docker/compose.drone.yaml' if vehicle else 'docker/compose.yaml', '-p', project]
    services = ['agent'] if vehicle else ['central', 'frame-registry']
    env = {'MFGP_SCENARIO_FILE': host['scenario'], 'MFGP_IMAGE': host['image'], 'MFGP_ARTIFACTS_DIR': str(ROOT/'output/sitl'),
           'ENABLE_COMMANDS': '1' if '--motion' in extra else '0', 'VEHICLE_ID': vehicle or ''}
    prefix = 'env '+ ' '.join(k+'='+shlex.quote(v) for k, v in env.items())+' '
    if action == 'up':
        cmd = compose+['up', '--no-build', '--no-deps', '-d', *(['--force-recreate'] if '--force-recreate' in extra else []), *services]
    elif action == 'logs':
        cmd = compose+['logs', '--tail', '100', '-f', *services]
    elif action == 'stop':
        cmd = compose+['stop', *services]
    elif action == 'preview':
        if vehicle: raise ValueError('preview runs on the laptop')
        cmd = compose+['run', '--rm', '-T', '--no-deps', '--entrypoint', '/bin/bash', 'readiness',
                       '/opt/mfgp/docker/entrypoint.sh', 'docker.ros_preview', *extra]
    elif action in ('check', 'mission'):
        cmd = compose+['run', '--rm', '-T', '--no-deps', 'readiness' if action == 'check' else 'mission', *extra]
    elif action == 'build':
        cmd = compose+['build', 'central']
    elif action == 'smoke':
        cmd = ['docker', 'run', '--rm', '--network', 'none', '--mount',
               'type=bind,source='+host['scenario']+',target=/config/scenario.yaml,readonly',
               host['image'], 'docker.deployment_smoke', '--scenario', '/config/scenario.yaml']
    elif action == 'takeoff':
        if not vehicle:
            raise ValueError('takeoff requires a drone')
        cmd = compose+['exec', '-T', 'agent', '/bin/bash', '/opt/mfgp/docker/entrypoint.sh',
                       'docker.takeoff_action', '--vehicle', vehicle, *extra]
    elif action == 'validate':
        cmd = compose+['run', '--rm', '-T', '--no-deps', '--entrypoint', '/bin/bash', services[0],
                       '/opt/mfgp/docker/entrypoint.sh', 'docker.validate_deployment', '--role', 'drone' if vehicle else 'laptop']
        if vehicle:
            cmd += ['--vehicle', vehicle]
    else:
        raise ValueError('Unsupported SITL action: '+action)
    return prefix+shlex.join(cmd)


def host_command(host, args):
    return transport(host, deployment_body(host, args))


def run(command, **kwargs):
    return subprocess.run(command, check=True, **kwargs)


def confirm(action):
    return input(f'{action}? Type yes to continue: ').strip().lower() == 'yes'


PROBE = '''import hashlib,json,pathlib,subprocess
p=pathlib.Path('docker/deployment.local.json')
c=json.loads(p.read_text())
s=hashlib.sha256(pathlib.Path(c['scenario']).read_bytes()).hexdigest()
assert s==c['scenario_sha256'], 'Scenario changed since init'
subprocess.run(['docker','info'],check=True,stdout=subprocess.DEVNULL)
subprocess.run(['docker','compose','version'],check=True,stdout=subprocess.DEVNULL)
r=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip()
print(json.dumps(dict(domain=c['domain'],role=c['role'],vehicle=c.get('vehicle_id'),sha=s,revision=r)))
'''


def verify(rows, hosts):
    for index, (row, host) in enumerate(zip(rows, hosts)):
        if row['domain'] != 0:
            raise ValueError(f'Host {index}: saved domain must be 0; rerun deploy.py init explicitly')
        if row['role'] != ('laptop' if index == 0 else 'drone') or row['vehicle'] != host.get('vehicle'):
            raise ValueError(f'Host {index}: saved role/vehicle does not match host list')
        if (row['sha'], row['revision']) != (rows[0]['sha'], rows[0]['revision']):
            raise ValueError(f'Host {index}: scenario hash or Git revision differs')


def preflight(config, validate=True):
    hosts = [config['laptop'], *config['drones']]
    if config.get('mode') == 'sitl':
        run(['docker', 'info'], stdout=subprocess.DEVNULL)
        run(['docker', 'compose', 'version'])
        if validate:
            for host in hosts:
                run(host_command(host, ['validate']))
        print('SITL: local isolated agents, shared scenario, domain', hosts[0]['domain'])
        return
    rows = []
    for host in hosts:
        print('Checking', host.get('host', 'laptop'), flush=True)
        result = run(transport(host, 'python3 -c '+shlex.quote(PROBE), False),
                     capture_output=True, text=True, timeout=45)
        rows.append(json.loads(result.stdout.strip().splitlines()[-1]))
    verify(rows, hosts)
    if validate:
        for host in hosts:
            run(host_command(host, ['validate']))
    print('All selected hosts: domain 0; matching scenario hash and Git revision.')


def pane_command(host):
    body = deployment_body(host, ['logs'])+'; exec bash -i'
    return shlex.join(transport(host, body))


def tmux(config, config_path, count):
    session = config['session']
    operator = [sys.executable, str(Path(__file__).resolve()), '--config', str(config_path)]
    if count is not None:
        operator += ['--drones', str(count)]
    operator += ['menu']
    commands = [
        ['new-session', '-d', '-s', session, '-n', 'laptop', pane_command(config['laptop'])],
        ['split-window', '-h', '-t', session+':laptop', shlex.join(operator)],
        ['new-window', '-t', session, '-n', 'drones', pane_command(config['drones'][0])],
        ['set-option', '-w', '-t', session+':drones', 'pane-base-index', '0'],
    ]
    for drone in config['drones'][1:]:
        commands.append(['split-window', '-t', session+':drones', pane_command(drone)])
        commands.append(['select-layout', '-t', session+':drones', 'tiled'])
    commands += [['select-pane', '-t', f'{session}:drones.{i}', '-T', drone['vehicle']]
                 for i, drone in enumerate(config['drones'])]
    commands += [['set-option', '-w', '-t', session+':drones', 'synchronize-panes', 'on' if config.get('synchronize_panes', True) else 'off'],
                 ['set-option', '-w', '-t', session+':drones', 'pane-border-status', 'top'],
                 ['set-option', '-w', '-t', session+':drones', 'pane-border-format', '#{pane_title}'],
                 ['select-window', '-t', session+':laptop']]
    for command in commands:
        run(['tmux', *command])


def operate(config, action):
    hosts = [config['laptop'], *config['drones']]
    if action == 'apply-scenario':
        from docker.apply_scenario import apply
        apply(config, run=run, transport=transport, host_command=host_command, confirm=confirm)
        return
    if action == 'preview':
        preflight(config)
        horizon = float(input('Optional prediction horizon in seconds (maximum 120): '))
        import math
        if not math.isfinite(horizon) or not 0 < horizon <= 120:
            raise ValueError('preview horizon must be in (0,120] seconds')
        output = artifact('preview', config)
        run(host_command(hosts[0], ['preview', '--horizon', str(horizon), '--output', output]))
        mode = config.get('mode', 'hardware')
        print('Open prediction in browser:', Path(hosts[0]['repo']).expanduser()/'output'/mode/Path(output).with_suffix('.html').name)
        return
    if action == 'takeoff':
        preflight(config)
        plans = []
        for host in config['drones']:
            result = run(host_command(host, ['takeoff', '--plan']), capture_output=True, text=True)
            plan = json.loads(result.stdout.strip().splitlines()[-1])
            plans.append(plan)
            print(f"{plan['vehicle']} ({plan['role']}): {plan['endpoint']} -> {plan['altitude_m']:g} m above takeoff point")
        if not confirm('Send takeoff actions to these drones sequentially'):
            return
        for host, plan in zip(config['drones'], plans):
            run(host_command(host, ['takeoff', '--expected', json.dumps(plan, sort_keys=True)]))
        return
    if action == 'check':
        run(host_command(hosts[0], ['check', '--timeout', '60', '--output', artifact('preflight', config)]))
        return
    if action in ('motion', 'mission', 'build'):
        preflight(config, validate=action != 'build')
    if action == 'mission':
        duration = float(input('Mission duration in seconds: '))
        if not 0 < duration <= 3600:
            raise ValueError('duration must be between 0 and 3600 seconds')
        run(host_command(hosts[0], ['check', '--timeout', '60', '--output', artifact('pre_mission', config)]))
        if confirm(f'Start recorded mission for {duration:g} seconds (vehicles must be in HOLD)'):
            run(host_command(hosts[0], ['mission', '--duration', str(duration), '--output', artifact('mission', config)]))
        return
    prompts = {'motion': 'Enable motion on selected drones (confirm all are in HOLD)',
               'stop': 'Stop deployment containers WITHOUT requesting HOLD (confirm vehicles landed)',
               'build': 'Build images and run smoke tests on all selected hosts'}
    if not confirm(prompts[action]):
        return
    selected = config['drones'] if action == 'motion' else hosts
    if action == 'build' and config.get('mode') == 'sitl':
        selected = hosts[:1]  # All local roles share one image.
    for host in selected:
        run(host_command(host, ['up', '--motion'] if action == 'motion' else [action]))
        if action == 'build':
            run(host_command(host, ['smoke']))
    if action == 'motion':
        operate(config, 'check')


def artifact(label, config):
    mode = config.get('mode', 'hardware')
    return '/artifacts/'+mode+'_'+label+'_'+datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')+'.json'


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, required=True)
    parser.add_argument('--drones', type=int, help='Use the first N configured drones; scenario must match the intended team')
    parser.add_argument('action', choices=['start', 'menu', 'takeoff', 'check', 'motion', 'mission', 'stop', 'build', 'preview', 'layout', 'apply-scenario'], default='start', nargs='?')
    args = parser.parse_args(argv)
    try:
        config = load(args.config, args.drones)
        if args.action == 'layout':
            print(json.dumps({'laptop': pane_command(config['laptop']), 'drones': [
                {'title': d['vehicle'], 'command': pane_command(d)} for d in config['drones']]}, indent=2))
        elif args.action == 'start':
            exists = subprocess.run(['tmux', 'has-session', '-t', config['session']], capture_output=True).returncode == 0
            if not exists:
                preflight(config)
                print(json.dumps(config, indent=2))
                if not confirm('Start laptop and selected drone deployments with motion DISABLED'):
                    return 0
                for host in [config['laptop'], *config['drones']]:
                    run(host_command(host, ['up']))
                tmux(config, args.config.resolve(), args.drones)
            run(['tmux', 'attach-session', '-t', config['session']])
        elif args.action == 'menu':
            while True:
                print('\nActions: apply-scenario, takeoff, check, preview (optional), motion, mission, build, stop, quit\nManual HOLD and landing: use MULLET. Detach tmux: Ctrl-b d.')
                action = input('Action: ').strip()
                if action == 'quit':
                    break
                if action in ('apply-scenario', 'takeoff', 'check', 'preview', 'motion', 'mission', 'build', 'stop'):
                    try:
                        operate(config, action)
                    except (ValueError, subprocess.SubprocessError) as exc:
                        print(f'Action failed; inspect host logs. No automatic rollback: {exc}', file=sys.stderr)
        else:
            operate(config, args.action)
        return 0
    except (OSError, ValueError, KeyError, subprocess.SubprocessError) as exc:
        print(f'Field operation failed; earlier hosts may still be running: {exc}', file=sys.stderr)
        if isinstance(exc, subprocess.CalledProcessError) and exc.stderr:
            print(exc.stderr, file=sys.stderr)
        return 1
    except (EOFError, KeyboardInterrupt):
        print('\nLeaving launcher; containers are not stopped.')
        return 130


if __name__ == '__main__':
    raise SystemExit(main())
