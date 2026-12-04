"""Print the immutable Batch 19 trial coordinates without connecting to ROS."""
import csv
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
from sorting_sampler import SortingSampler

SEED = 20261208
TRIALS = 20


def main():
    sampler = SortingSampler({}, seed=SEED)
    writer = csv.writer(sys.stdout, lineterminator='\n')
    writer.writerow(('trial', 'colour', 'x_m', 'y_m', 'z_m', 'destination'))
    for trial in range(1, TRIALS + 1):
        sample = sampler.draw()
        writer.writerow((trial, sample.color, format(sample.x, '.17g'),
                         format(sample.y, '.17g'), '0.050',
                         f'sorting_bin_{sample.color}'))


if __name__ == '__main__':
    main()
