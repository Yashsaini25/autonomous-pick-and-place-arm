"""Generate isolated worlds and run them serially under the memory watchdog."""
import argparse
import csv
import math
import os
import signal
import subprocess
import sys
import time
from pathlib import Path
from xml.etree import ElementTree as ET

HERE = Path(__file__).resolve().parent
EXPERIMENTS = HERE.parents[1]
sys.path.insert(0, str(EXPERIMENTS / '2026-12-01_batch16'))
from memory_watch import MemoryWatch

SCENARIOS = {'unloaded': 8, 'loads': 12, 'centered': 8, 'offset': 8, 'friction': 8, 'friction_control': 8}


def pad(name, direction, gap, travel_limit):
    width = .02055 if direction == 1 else .01870
    location = -direction * (gap / 2 + width / 2)
    return f"""<link name="{name}_pad"><pose>{location} 0 .0105 0 0 0</pose>
      <inertial><mass>.020</mass><inertia><ixx>1e-5</ixx><iyy>1e-5</iyy><izz>1e-5</izz></inertia></inertial>
      <collision name="pad"><geometry><box><size>{width} .0643 .0085</size></box></geometry></collision>
      </link>
      <joint name="{name}" type="prismatic"><parent>base</parent><child>{name}_pad</child>
      <axis><xyz>{direction} 0 0</xyz><limit><lower>0</lower><upper>{travel_limit:.15g}</upper></limit>
      <dynamics><damping>1.5</damping></dynamics></axis></joint>"""


def create_world(output, scenario, plugin, step):
    with (HERE.parent / 'geometry.csv').open() as stream:
        curve = [(float(row['theta_rad']), float(row['gap_mm']) / 1000,
                  2 * float(row['midpoint_shift_mm']) / 1000)
                 for row in csv.DictReader(stream)]
    (output / 'aperture.dat').write_text(''.join(f'{q:.16g} {gap:.16g} {diff:.16g}\n' for q, gap, diff in curve))
    collision_fixture = ''
    if scenario in ('centered', 'offset', 'friction', 'friction_control'):
        cylinder = ET.parse(EXPERIMENTS / '2026-11-27_plan_only/sorting_cylinder.sdf').find('model')
        cylinder.find('pose').text = ('.00774580745' if scenario == 'offset' else '.00174580745') + ' 0 .01001 0 0 0'
        collision_fixture = ET.tostring(cylinder, encoding='unicode')
        collision_fixture += """<model name="bench_floor"><static>true</static>
          <pose>0 0 -.005 0 0 0</pose><link name="floor"><collision name="surface">
          <geometry><box><size>.25 .25 .01</size></box></geometry></collision></link></model>"""
    world = ET.fromstring(f"""<sdf version="1.11"><world name="single_actuator_bench">
      <gravity>0 0 -9.81</gravity>
      <physics name="bench" type="ignored"><max_step_size>{step}</max_step_size><real_time_factor>1</real_time_factor></physics>
      <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
      <model name="gripper"><link name="base">
      <inertial><mass>1</mass><inertia><ixx>.01</ixx><iyy>.01</iyy><izz>.01</izz></inertia></inertial>
      </link><joint name="base_fixed" type="fixed"><parent>world</parent><child>base</child></joint>
      {pad('left', 1, curve[0][1], (curve[0][1]-curve[-1][1]+curve[-1][2])/2)}
      {pad('right', -1, curve[0][1], (curve[0][1]-curve[-1][1]-curve[-1][2])/2)}
      <plugin filename="{plugin.name}" name="bench::SingleActuator">
      <curve/><output/><scenario>{scenario}</scenario></plugin></model>
      {collision_fixture}</world></sdf>""")
    config = world.find('world/model/plugin')
    config.find('curve').text = str(output / 'aperture.dat')
    config.find('output').text = str(output / (scenario + '.csv'))
    path = output / (scenario + '.sdf')
    ET.ElementTree(world).write(path, encoding='unicode')
    return path


def run(output, plugin, scenario, seconds, step, world_builder=create_world):
    if subprocess.run(['pgrep', '-x', 'gz-sim-main'], stdout=subprocess.DEVNULL).returncode == 0:
        raise RuntimeError('Another Gazebo server is running')
    world = world_builder(output, scenario, plugin, step)
    environment = os.environ.copy()
    environment['GZ_SIM_SYSTEM_PLUGIN_PATH'] = str(plugin.parent)
    environment['GZ_PARTITION'] = f'batch18c_bench_{os.getpid()}'
    watch = MemoryWatch(output / (scenario + '.memory.jsonl'), lambda: scenario, rss_ceiling_mib=512)
    watch.start()
    try:
        with (output / (scenario + '.log')).open('w') as log:
            process = subprocess.Popen(
                ['gz', 'sim', '-s', '-r', '--iterations', str(round(seconds / step)), str(world)],
                env=environment, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            try:
                deadline = time.monotonic() + seconds + 15
                while process.poll() is None:
                    watch.check()
                    if time.monotonic() > deadline:
                        raise RuntimeError('Gazebo bench wall-time deadline exceeded')
                    time.sleep(.1)
                if process.returncode != 0:
                    raise RuntimeError(f'Gazebo exited with {process.returncode} in {scenario}')
            finally:
                if process.poll() is None:
                    os.killpg(process.pid, signal.SIGTERM)
                    try:
                        process.wait(timeout=4)
                    except subprocess.TimeoutExpired:
                        os.killpg(process.pid, signal.SIGKILL)
                        process.wait(timeout=4)
    finally:
        watch.close()
    with (output / (scenario + '.csv')).open() as stream:
        rows = [{k: float(v) for k, v in row.items()} for row in csv.DictReader(stream)]
    if not rows or rows[-1]['time'] < seconds - .03 or any(
            not math.isfinite(v) for row in rows for v in row.values()):
        raise RuntimeError(f'Incomplete or invalid measurements from {scenario}')
    print(f'{scenario}: {len(rows)} samples', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('plugin', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('scenarios', nargs='*', choices=SCENARIOS)
    parser.add_argument('--step', type=float, choices=(.001, .00025), default=.001)
    args = parser.parse_args()
    plugin = args.plugin.resolve(strict=True)
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    for scenario in args.scenarios or SCENARIOS:
        run(output, plugin, scenario, SCENARIOS[scenario], args.step)


if __name__ == '__main__':
    main()
