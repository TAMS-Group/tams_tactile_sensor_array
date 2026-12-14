#!/usr/bin/env python3
"""Pearson correlation between force and taxel load in extract_csv.py output."""
import csv
import sys

import numpy as np


def main():
    with open(sys.argv[1]) as f:
        rows = list(csv.DictReader(f))
    force = np.array([float(r['force']) for r in rows])
    value = np.array([float(r['value']) for r in rows])
    r = float(np.corrcoef(force, value)[0, 1]) if len(rows) > 2 else float('nan')
    ok = len(rows) > 10 and r > 0.9
    print('[check] %s: %d rows, force %.2f..%.2f N, load %.0f..%.0f, pearson r = %.4f: %s'
          % (sys.argv[1], len(rows), force.min(), force.max(), value.min(), value.max(), r,
             'PASS' if ok else 'FAIL'))
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
