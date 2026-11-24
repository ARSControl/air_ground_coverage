"""Explicit JSON snapshots for optional prediction; no pickle or live mutation."""
import copy
from dataclasses import asdict, replace
import numpy as np
from src.core.observations import Observation, Fidelity
from docker.deployment_runtime import DeploymentRuntime
from docker.deployment_onboard_planner import OnboardPlanner
from docker.deployment_hedac_planner import AerialHedacPlanner
from docker.deployment_settings import DeploymentSettings


def observation(o):
    return dict(asdict(o), fidelity=o.fidelity.value, position=list(o.position))


def central_state(runtime, target, now):
    est=runtime.estimator.estimator
    cold = target is None or est.latest_posterior is None
    if cold: target = prior_target(runtime, now)
    return copy.deepcopy(dict(captured_at=now,scenario_hash=runtime.scenario.scenario_hash,
        target=target,initialization='cold_prior' if cold else 'retained_posterior',retained=[observation(o) for b in (est._low_buffer,est._high_buffer) for o in b.retained],
        pending=[observation(o) for b in (est._low_buffer,est._high_buffer) for o in b.pending],
        rng={v:s.rng.bit_generator.state for v,s in runtime.scenario.service._sensors.items()},
        diagnostics=est.filter_diagnostics))


def planner_state(planner):
    if planner.role=='ground':return None
    p=planner.runtime._planner
    if p is None:return None
    h=p._hedac
    return dict(shape=list(p.shape),resolution=p.resolution,origin=p.origin.tolist(),
                heat_iterations=p.heat_iterations,
                **{k:getattr(h,k).tolist() for k in ('heat_field','coverage_density','local_cooling')})


def restore_runtime(manifest, state):
    target=state['target']
    if target['shape'][0]!=target['shape'][1]:raise ValueError('preview expects deployment square query grid')
    runtime=DeploymentRuntime(manifest,grid_points=target['shape'][0])
    if runtime.scenario.scenario_hash!=state['scenario_hash']:raise ValueError('snapshot scenario mismatch')
    est=runtime.estimator.estimator
    if state.get('initialization')=='cold_prior':
        if state['retained']:raise ValueError('cold prior cannot contain retained data')
        est.submit_many(Observation(**dict(o,fidelity=Fidelity(o['fidelity']))) for o in state['pending'])
        for v,rng in state['rng'].items():runtime.scenario.service._sensors[v].rng.bit_generator.state=copy.deepcopy(rng)
        return runtime
    # Refit all already-retained samples without applying admission a second time.
    original=est.settings
    est.settings=replace(original,total_retention=None,sample_filter=replace(original.sample_filter,enabled=False,on_full='reject'))
    def decode(o):return Observation(**dict(o,fidelity=Fidelity(o['fidelity'])))
    est.submit_many(decode(o) for o in state['retained'])
    result=est.update(state['captured_at'])
    est.settings=original
    if est.latest_posterior is None:raise ValueError('snapshot refit failed: '+result.message)
    for name in ('high_mean','high_variance'):
        if not np.allclose(getattr(est.latest_posterior,name),target[name],rtol=1e-7,atol=1e-9):
            raise ValueError('snapshot posterior does not reproduce retained-data refit')
    est._version=target['version']
    est._latest_posterior=replace(est.latest_posterior,version=target['version'])
    est.submit_many(decode(o) for o in state['pending'])
    # Keep admission counters for diagnostic continuity (derived fields are excluded).
    for key in est._filter_diagnostics:
        if key in state['diagnostics']:est._filter_diagnostics[key]=state['diagnostics'][key]
    for v,rng in state['rng'].items():runtime.scenario.service._sensors[v].rng.bit_generator.state=copy.deepcopy(rng)
    return runtime


def restore_planner(manifest,target,vehicle,state):
    settings=DeploymentSettings.from_manifest(manifest)
    role=next(v['role'] for v in manifest['vehicles'] if v['id']==vehicle)
    planner=OnboardPlanner(manifest,target['scenario_hash'],vehicle,max_speed=settings.max_speed_for_role(role),max_age=settings.plan_expiry)
    if role=='aerial':
        if state is None:return planner
        p=AerialHedacPlanner(state['shape'],state['resolution'],max_speed=planner.runtime.max_speed,origin=state['origin'],heat_iterations=state['heat_iterations'])
        for key in ('heat_field','coverage_density','local_cooling'):
            value=np.asarray(state[key],dtype=float)
            if value.shape!=p.shape or not np.all(np.isfinite(value)):raise ValueError('invalid planner state')
            setattr(p._hedac,key,value.copy())
        planner.runtime._planner=p
        planner.runtime._grid_signature=(p.shape,*p.origin,p.resolution)
    return planner


def prior_target(runtime, now):
    from src.core.density import normalize_nonnegative_density, positive_part, build_aerial_target
    est=runtime.estimator.estimator;settings=est.settings
    prediction=est._gp.predict_high(settings.query_points)
    values=positive_part(prediction.mean)
    if not np.any(values):values=np.ones_like(values)
    density=normalize_nonnegative_density(values,settings.integration_weights)
    aerial=build_aerial_target(density,prediction.variance,1.,.25,settings.integration_weights)
    return dict(scenario_hash=runtime.scenario.scenario_hash,version=0,timestamp=now,
                posterior_timestamp=now,model_updated=False,shape=list(settings.query_shape),
                query_points=settings.query_points.tolist(),high_mean=prediction.mean.tolist(),
                high_variance=prediction.variance.tolist(),density=aerial.tolist(),high_density=density.tolist(),
                integration_weights=settings.integration_weights.tolist())
