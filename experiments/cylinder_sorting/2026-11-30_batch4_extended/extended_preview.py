"""Run only the newly added points in the extended cylinder drop grid."""

import argparse
import csv
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
OLD = ROOT / 'experiments/cylinder_sorting/2026-11-29_open_bins'
sys.path.insert(0, str(OLD))

import drop_preview
import cylinder_preview as cylinder


def typed_row(source):
    result = {}
    booleans = {'ik_result', 'cap_only', 'full_preview', 'release_exceeds_pickup_cap'}
    integers = {'radius_mm', 'azimuth_deg'}
    for key, value in source.items():
        if value == '':
            continue
        if key in booleans:
            result[key] = value == 'True'
        elif key in integers:
            result[key] = int(value)
        elif key in {'reason', 'failure_stage'}:
            result[key] = value
        else:
            result[key] = float(value)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--previous-csv', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--workers', type=int, choices=(1, 2, 3), default=3)
    args = parser.parse_args()
    if args.output.exists():
        raise FileExistsError(f'Refusing to overwrite {args.output}')

    with args.previous_csv.open(newline='') as source, args.output.open('x') as target:
        for row in csv.DictReader(source):
            target.write(json.dumps(typed_row(row), allow_nan=False) + '\n')

    cylinder.RADII_MM = range(100, 231, 5)
    cylinder.AZIMUTHS = range(0, 161, 5)
    sys.argv = [str(OLD / 'drop_preview.py'), '--output', str(args.output),
                '--workers', str(args.workers)]
    drop_preview.main()


if __name__ == '__main__':
    main()
