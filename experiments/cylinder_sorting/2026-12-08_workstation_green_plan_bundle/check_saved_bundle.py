"""Exercise offline start and object-pose rejection against a built GREEN-1 bundle."""

from copy import deepcopy
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

from bundle import read_json, validate, write_json


def expect_rejection(bundle, path, message):
    try:
        validate(bundle, path)
    except ValueError as error:
        if message not in str(error):
            raise
        return str(error)
    raise AssertionError(f'Expected rejection containing {message!r}')


def check(bundle):
    info = read_json(bundle/'bundle.json')
    observed_path = bundle/'observed-start.json'
    nominal = info['expected_start_and_scene']
    observed = read_json(observed_path)
    validate(bundle)
    results = {'saved_private_scene_and_trajectories': 'accepted'}
    with TemporaryDirectory() as directory:
        snapshot = Path(directory)/'snapshot.json'
        # The original Gazebo positions agree independently of the archived start mismatch.
        write_json(snapshot, dict(observed, joints=nominal['joints']))
        validate(bundle, snapshot)
        results['independent_object_readback_with_nominal_joints'] = 'accepted'
        results['actual_saved_start'] = expect_rejection(bundle, observed_path, 'Start state mismatch')
        changed = deepcopy(nominal)
        changed['joints']['joint_1'] += .003
        write_json(snapshot, changed)
        results['start_plus_0_003_rad'] = expect_rejection(bundle, snapshot, 'Start state mismatch at joint_1')
        for name in [info['identity'], *info['passive_cylinders']]:
            changed = deepcopy(nominal)
            changed['objects'][name]['xyz'][0] += .001
            write_json(snapshot, changed)
            results[f'object_plus_1_mm_{name}'] = expect_rejection(bundle, snapshot, f'Object pose mismatch for {name}')
    return results


if __name__ == '__main__':
    print(json.dumps(check(Path(sys.argv[1])), indent=2))
