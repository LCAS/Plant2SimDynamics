"""Assign an allowed ripeness interval to each reproductive branch."""

import argparse
import json
from pathlib import Path
import random


def generate_branch_ranges(branch_ids, minimum=40, maximum=70, step=2,
                           window=6, rng=None, exact=None):
    """Return ``{branch_id: (low, high)}`` with endpoints on the step grid.

    ``window`` is the width of each branch's interval. A branch samples its
    own interval inside the overall bounds; every fruit may then choose a
    value in that interval. ``exact`` makes a one-value interval.
    """
    if exact is not None:
        return {branch_id: (exact, exact) for branch_id in branch_ids}
    if step < 1 or minimum > maximum or window < 0 or window % step:
        raise ValueError('Require step >= 1, MIN <= MAX, and a nonnegative window divisible by step')
    values = list(range(minimum, maximum + 1, step))
    width_slots = min(window // step, len(values) - 1)
    rng = rng or random.Random()
    ranges = {}
    for branch_id in branch_ids:
        start = rng.randrange(len(values) - width_slots)
        ranges[branch_id] = (values[start], values[start + width_slots])
    return ranges


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--branches', type=int, required=True)
    parser.add_argument('--range', type=int, nargs=2, default=(40, 70), metavar=('MIN', 'MAX'))
    parser.add_argument('--step', type=int, default=2)
    parser.add_argument('--window', type=int, default=10)
    parser.add_argument('--seed', type=int, default=42)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.branches < 1:
        parser.error('--branches must be at least 1')
    ranges = generate_branch_ranges(range(args.branches), *args.range,
                                    step=args.step, window=args.window,
                                    rng=random.Random(args.seed))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps({str(k): list(v) for k, v in ranges.items()}, indent=2) + '\n')


if __name__ == '__main__':
    main()
