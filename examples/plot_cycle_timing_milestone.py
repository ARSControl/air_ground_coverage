"""Deterministic injected-clock demonstration, not a hardware benchmark."""
from pathlib import Path
from docker.cycle_timing import CycleTimer
from docker.plot_cycle_timing import render


def main():
    rows = []
    # Exercise the actual timer wrapper with controlled callback clock readings.
    for vehicle, loop, period in [('uav_1','planner',.5),('uav_3','command',.05),('central','central_tick',.1)]:
        ticks = []
        stamps = []
        start = 0.
        for i in range(30):
            duration = period*(1.4 if i == 15 else .12+.02*(i%5))
            ticks.extend([start,start+duration])
            stamps.append(start)
            start += max(period,duration)
        times, wall = iter(ticks), iter(stamps)
        timer=CycleTimer(vehicle,loop,period,rows.append,monotonic=lambda: next(times),
                         timestamp=lambda: next(wall), session='deterministic-demo')
        callback=timer.wrap(lambda: None)
        for _ in range(30):callback()
    output=Path('docs/assets/cycle_timing_milestone.png')
    output.parent.mkdir(parents=True,exist_ok=True)
    render(rows,output)


if __name__ == '__main__':main()
