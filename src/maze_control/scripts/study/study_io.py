"""Shared helpers of the study experiments: output folder, CSV, figure style, CLI."""
import argparse
import csv
import os
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

PKG = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
if PKG not in sys.path:
    sys.path.insert(0, PKG)

REPO = Path(PKG).parents[1]
INK, INK2, GRID = '#0b0b0b', '#52514e', '#e4e3df'


def parser(doc):
    ap = argparse.ArgumentParser(description=doc)
    ap.add_argument('--quick', action='store_true', help='coarse grid / few cases (tests)')
    ap.add_argument('--out', default=None, help='output folder (default docs/c231a/results)')
    return ap


def out_dir(args):
    path = Path(args.out) if args.out else REPO / 'docs' / 'c231a' / 'results'
    path.mkdir(parents=True, exist_ok=True)
    return path


def write_csv(path, rows):
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def style():
    plt.rcParams.update({'font.size': 9, 'axes.edgecolor': GRID, 'axes.labelcolor': INK2,
                         'xtick.color': INK2, 'ytick.color': INK2, 'axes.titlecolor': INK,
                         'axes.spines.top': False, 'axes.spines.right': False,
                         'axes.titlelocation': 'left'})
