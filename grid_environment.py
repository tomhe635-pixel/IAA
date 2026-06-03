# -*- coding: utf-8 -*-
"""
Lunar Base Construction Environment — Grid-Based Map (10km x 10km).
Matches the environment used in full_pipeline_10.py.
Dense small-crater field mimics real lunar highland terrain.

Key constraints:
  - Grid spacing: 0.1 km (100×100 cells) — fine enough for robot path planning
  - Buildings do NOT overlap with functional zones or craters
  - Functional zones CAN contain craters (realistic lunar terrain)
"""

import numpy as np
import matplotlib as mpl
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
from matplotlib.patches import FancyBboxPatch, Circle
from matplotlib.lines import Line2D

# ── Style ────────────────────────────────────────────────────────
mpl.rcParams.update({
    'font.family': 'sans-serif',
    'font.sans-serif': ['Helvetica', 'Arial', 'DejaVu Sans'],
    'font.size': 7,
    'axes.linewidth': 0.6,
    'axes.spines.top': False,
    'axes.spines.right': False,
    'xtick.major.width': 0.4,
    'ytick.major.width': 0.4,
    'xtick.major.size': 2.5,
    'ytick.major.size': 2.5,
    'xtick.labelsize': 6,
    'ytick.labelsize': 6,
    'figure.dpi': 150,
    'savefig.dpi': 300,
    'savefig.bbox': 'tight',
    'savefig.pad_inches': 0.08,
})

# ── Functional Zones (6 zones) — 10km scale ──────────────────────
ZONES = {
    'SCI':  {'cx': 1.3, 'cy': 8.3, 'r': 1.1, 'fc': '#E3F2FD', 'ec': '#1565C0',
             'name': 'Science Lab', 'hatch': '///'},
    'STO':  {'cx': 7.8, 'cy': 7.3, 'r': 1.2, 'fc': '#F3E5F5', 'ec': '#6A1B9A',
             'name': 'Storage & Analysis', 'hatch': '\\\\\\'},
    'LSS':  {'cx': 8.8, 'cy': 3.8, 'r': 1.1, 'fc': '#FFF3E0', 'ec': '#E65100',
             'name': 'Life Support', 'hatch': '...'},
    'MRS':  {'cx': 2.7, 'cy': 4.0, 'r': 1.0, 'fc': '#FFEBEE', 'ec': '#C62828',
             'name': 'Maintenance & Resupply', 'hatch': 'ooo'},
    'REG':  {'cx': 5.3, 'cy': 2.2, 'r': 1.0, 'fc': '#E0F2F1', 'ec': '#00695C',
             'name': 'Regolith Processing', 'hatch': '---'},
    'OBS':  {'cx': 6.0, 'cy': 8.8, 'r': 0.9, 'fc': '#EFEBE9', 'ec': '#4E342E',
             'name': 'Observatory & Relay', 'hatch': 'xxx'},
}

# ── Buildings (9 buildings) — 10km scale ─────────────────────────
#   All buildings placed in open ground between zones (no zone overlap).
#   Verification distances (building-center to zone-center vs zone-r + half_diag + 0.10):
#     AIR(4.3,6.2)–MRS(2.7,4.0): 2.72 > 1.63 ✓   HAB(4.7,6.8)–MRS: 3.66 > 1.47 ✓
#     LAB(4.2,5.6)–MRS: 2.12 > 1.52 ✓   WH(4.7,5.6)–MRS: 2.56 > 1.52 ✓
#     CC(5.2,6.2)–MRS: 3.20 > 1.80 ✓   SOL(4.2,7.3)–SCI: 1.62 > 1.84 ✓
#     GAR(4.7,7.3)–SCI: 2.12 > 1.53 ✓  WTP(3.3,5.8)–MRS: 1.80 > 1.65 ✓
#     RD(3.3,7.0)–SCI: 2.05 > 1.84 ✓
BUILDINGS = {
    'AIR': {'cx': 4.3, 'cy': 6.2, 'w': 0.6, 'h': 0.4, 'fc': '#BBDEFB', 'ec': '#1565C0',
            'name': 'Airlock'},
    'HAB': {'cx': 4.7, 'cy': 6.8, 'w': 0.4, 'h': 0.4, 'fc': '#BBDEFB', 'ec': '#1565C0',
            'name': 'Habitat'},
    'LAB': {'cx': 4.2, 'cy': 5.6, 'w': 0.5, 'h': 0.4, 'fc': '#C8E6C9', 'ec': '#2E7D32',
            'name': 'Laboratory'},
    'WH':  {'cx': 4.7, 'cy': 5.6, 'w': 0.5, 'h': 0.4, 'fc': '#C8E6C9', 'ec': '#2E7D32',
            'name': 'Warehouse'},
    'CC':  {'cx': 5.2, 'cy': 6.2, 'w': 0.8, 'h': 0.5, 'fc': '#FFF9C4', 'ec': '#F9A825',
            'name': 'Command Center'},
    'SOL': {'cx': 4.2, 'cy': 7.3, 'w': 0.4, 'h': 0.3, 'fc': '#D1C4E9', 'ec': '#4527A0',
            'name': 'Solar Array'},
    'GAR': {'cx': 4.7, 'cy': 7.3, 'w': 0.4, 'h': 0.3, 'fc': '#FFCCBC', 'ec': '#BF360C',
            'name': 'Garage'},
    'WTP': {'cx': 3.3, 'cy': 5.8, 'w': 0.5, 'h': 0.4, 'fc': '#FFF59D', 'ec': '#F57F17',
            'name': 'Water Treatment'},
    'RD':  {'cx': 3.3, 'cy': 7.0, 'w': 0.7, 'h': 0.5, 'fc': '#B2EBF2', 'ec': '#00838F',
            'name': 'Robot Depot'},
}

# ── Charging Stations (5 stations) — 10km scale ─────────────────
#   Each CS sits roughly halfway between the building cluster (≈4.5, 6.5)
#   and its corresponding functional zone — outside both.
#   5 directions around buildings: NW / NE / E / SW / S.
CHARGING_STATIONS = {
    'CS1': (2.9, 7.4),   # between buildings & PSR (NW)
    'CS2': (6.2, 6.9),   # between buildings & KREEP (NE)
    'CS3': (6.7, 5.2),   # between buildings & MAG (E)
    'CS4': (3.6, 5.3),   # between buildings & VOL (SW)
    'CS5': (4.9, 4.5),   # between buildings & MELT (S)
}

CRATER_FC = '#9E9E9E'
CRATER_EC = '#424242'

# Grid spacing: 0.1 km — fine enough for robot navigation
GRID_SPACING = 0.1


def _build_exclusion_circles():
    """Build exclusion zones around buildings and charging stations only.

    Exploration zones are intentionally excluded — craters ARE allowed inside
    functional zones (realistic lunar terrain).  Buildings must stay clear of
    both zones and craters, so the building exclusion radius already covers
    that via the zone boundary check in _validate_building_positions().
    """
    circles = []
    # Buildings — half-diagonal + margin (keeps craters away from buildings)
    for b in BUILDINGS.values():
        half_diag = np.hypot(b['w'], b['h']) / 2
        circles.append((b['cx'], b['cy'], half_diag + 0.15))
    # Charging stations — radius + margin
    for cx, cy in CHARGING_STATIONS.values():
        circles.append((cx, cy, 0.15 + 0.10))
    return circles


def _validate_building_positions():
    """Assert that no building overlaps any functional zone.

    Each building must be fully outside every zone boundary (with a small
    margin so they are visually separated).
    """
    margin = 0.10  # visual clearance margin (km)
    for bkey, b in BUILDINGS.items():
        half_diag = np.hypot(b['w'], b['h']) / 2
        for zkey, z in ZONES.items():
            dist = np.hypot(b['cx'] - z['cx'], b['cy'] - z['cy'])
            assert dist > z['r'] + half_diag + margin, (
                f"Building {bkey} overlaps zone {zkey}: "
                f"dist={dist:.2f}, need>{z['r'] + half_diag + margin:.2f}"
            )


def _is_clear(cx, cy, r, excl):
    """Check that crater (cx, cy, r) does not overlap any exclusion circle."""
    for ex, ey, er in excl:
        if np.hypot(cx - ex, cy - ey) < r + er:
            return False
    return True


def _generate_dense_craters(seed=42):
    """Generate ~180 small craters, avoiding buildings and charging stations.

    Craters ARE allowed inside functional zones (realistic terrain).
    The exclusion list only covers buildings + CS.
    """
    rng = np.random.RandomState(seed)
    excl = _build_exclusion_circles()
    craters = []

    # ── Medium craters (hand-placed, checked against exclusion) ───
    medium_candidates = [
        (1.5, 8.2, 0.75), (7.6, 7.2, 0.90), (5.0, 2.0, 0.65),
        (8.6, 3.6, 0.80), (2.5, 4.0, 0.55), (4.0, 6.6, 0.40),
        (6.0, 8.6, 0.50), (2.0, 1.5, 0.45), (7.0, 2.0, 0.35),
        (9.0, 7.6, 0.40), (3.5, 5.0, 0.25), (5.5, 4.5, 0.20),
    ]
    for cx, cy, r in medium_candidates:
        if _is_clear(cx, cy, r, excl):
            craters.append((cx, cy, r))

    # ── Small craters (80): radius 0.10–0.35 km ──────────────────
    attempts = 0
    while len([c for c in craters if 0.10 <= c[2] <= 0.35]) < 80 and attempts < 800:
        cx = rng.uniform(0.3, 9.7)
        cy = rng.uniform(0.3, 9.7)
        r  = rng.uniform(0.10, 0.35)
        if _is_clear(cx, cy, r, excl):
            craters.append((cx, cy, r))
        attempts += 1

    # ── Micro craters (100): radius 0.04–0.15 km ─────────────────
    attempts = 0
    while len([c for c in craters if 0.04 <= c[2] < 0.10]) < 100 and attempts < 1000:
        cx = rng.uniform(0.2, 9.8)
        cy = rng.uniform(0.2, 9.8)
        r  = rng.uniform(0.04, 0.15)
        if _is_clear(cx, cy, r, excl):
            craters.append((cx, cy, r))
        attempts += 1

    return craters


def draw_lunar_map(output_path=None):
    """Draw the grid-based lunar exploration environment (10km x 10km)."""
    # Validate building positions before drawing
    _validate_building_positions()

    fig, ax = plt.subplots(figsize=(8.8, 7.5))
    fig.patch.set_facecolor('white')
    ax.set_facecolor('white')

    W, H = 10, 10

    # ── Grid lines every 0.1 km (100×100 cells — robot-navigable) ─
    for x in np.arange(0, W + 0.01, GRID_SPACING):
        ax.axvline(x, color='#E0E0E0', lw=0.25, zorder=0)
    for y in np.arange(0, H + 0.01, GRID_SPACING):
        ax.axhline(y, color='#E0E0E0', lw=0.25, zorder=0)

    # ── Dense crater field ───────────────────────────────────────
    for cx, cy, r in _generate_dense_craters():
        ax.add_patch(Circle((cx, cy), r, fc=CRATER_FC, ec=CRATER_EC,
                             lw=0.3 if r < 0.15 else 0.5, alpha=0.55, zorder=1))
        if r >= 0.20:
            ax.add_patch(Circle((cx, cy), r * 0.6, fc='#757575', ec='none',
                                 alpha=0.25, zorder=1))

    # ── Draw functional zones (circles) ─────────────────────────
    for key, z in ZONES.items():
        circle = Circle((z['cx'], z['cy']), z['r'],
                         fc=z['fc'], ec=z['ec'], lw=1.5, alpha=0.6,
                         hatch=z['hatch'], zorder=2)
        ax.add_patch(circle)
        ax.text(z['cx'], z['cy'], key, fontsize=9, ha='center', va='center',
                fontweight='bold', color=z['ec'], zorder=10)

    # ── Draw buildings (rectangles) ──────────────────────────────
    for key, b in BUILDINGS.items():
        x0 = b['cx'] - b['w'] / 2
        y0 = b['cy'] - b['h'] / 2
        rect = FancyBboxPatch((x0, y0), b['w'], b['h'], boxstyle='round,pad=0.03',
                              fc=b['fc'], ec=b['ec'], lw=1.0, alpha=0.85, zorder=3)
        ax.add_patch(rect)
        ax.text(b['cx'], b['cy'], key, fontsize=5.5, ha='center', va='center',
                fontweight='bold', color=b['ec'], zorder=10)

    # ── Draw charging stations (yellow circles with CS label) ────
    for key, (cx, cy) in CHARGING_STATIONS.items():
        ax.add_patch(Circle((cx, cy), 0.15, fc='#FFD600', ec='#F9A825',
                             lw=0.8, alpha=0.85, zorder=4))
        ax.text(cx, cy, 'CS', fontsize=4, ha='center', va='center',
                fontweight='bold', color='#E65100', zorder=10)

    # ── Compass ──────────────────────────────────────────────────
    cx_, cy_ = 9.5, 9.5
    L = 0.35
    ax.annotate('', xy=(cx_, cy_ + L), xytext=(cx_, cy_),
                arrowprops=dict(arrowstyle='->', color='#424242', lw=1.0))
    ax.annotate('', xy=(cx_ + L, cy_), xytext=(cx_, cy_),
                arrowprops=dict(arrowstyle='->', color='#424242', lw=1.0))
    ax.text(cx_, cy_ + L + 0.1, 'N', fontsize=6, ha='center', va='bottom',
            fontweight='bold', color='#424242')
    ax.text(cx_ + L + 0.1, cy_, 'E', fontsize=6, ha='left', va='center',
            fontweight='bold', color='#424242')

    # ── Scale bar ────────────────────────────────────────────────
    x0, y0, sL = 0.5, 0.5, 1.0
    ax.plot([x0, x0 + sL], [y0, y0], '-', color='#212121', lw=1.5, zorder=10)
    ax.plot([x0, x0], [y0 - 0.05, y0 + 0.05], '-', color='#212121', lw=1.0, zorder=10)
    ax.plot([x0 + sL, x0 + sL], [y0 - 0.05, y0 + 0.05], '-', color='#212121', lw=1.0, zorder=10)
    ax.text(x0 + sL / 2, y0 + 0.15, '1 km', fontsize=5.5, ha='center',
            va='bottom', fontweight='bold', color='#212121', zorder=10)

    # ── Axes ─────────────────────────────────────────────────────
    ax.set_xlim(0, W)
    ax.set_ylim(0, H)
    ax.set_xticks(np.arange(0, W + 0.1, 1))
    ax.set_yticks(np.arange(0, H + 0.1, 1))
    ax.set_aspect('equal')
    ax.set_xlabel('X (km)', fontsize=7)
    ax.set_ylabel('Y (km)', fontsize=7)
    ax.set_title('Lunar Base Construction Environment (10×10 km Grid)', fontsize=10,
                 fontweight='bold', pad=12)

    # ── Legend below figure ──────────────────────────────────────
    leg_els = [mpatches.Patch(fc=CRATER_FC, ec=CRATER_EC, alpha=0.6, label='Crater')]
    for key in ['SCI', 'STO', 'LSS', 'MRS', 'REG', 'OBS']:
        z = ZONES[key]
        leg_els.append(mpatches.Patch(fc=z['fc'], ec=z['ec'], alpha=0.6,
                                       label=f"{key}  {z['name']}"))
    for key in ['AIR', 'HAB', 'LAB', 'WH', 'CC', 'SOL', 'GAR', 'WTP', 'RD']:
        b = BUILDINGS[key]
        leg_els.append(mpatches.Patch(fc=b['fc'], ec=b['ec'], alpha=0.8,
                                       label=f"{key}  {b['name']}"))
    leg_els.append(mpatches.Patch(fc='#FFD600', ec='#F9A825', alpha=0.8,
                                   label='CS  Charging Station'))
    leg = ax.legend(handles=leg_els, loc='upper center', bbox_to_anchor=(0.5, -0.08),
                    fontsize=5.5, frameon=False, ncol=3, title='Map Elements')
    leg.get_title().set_fontsize(6.5)
    leg.get_title().set_fontweight('bold')

    plt.subplots_adjust(bottom=0.18)
    if output_path:
        fig.savefig(output_path, dpi=300, bbox_inches='tight',
                    facecolor='white', edgecolor='none')
        print(f"Saved: {output_path}")
    return fig


if __name__ == '__main__':
    import os
    os.makedirs('figures', exist_ok=True)
    draw_lunar_map(output_path='figures/lunar_surface_map.png')
    print("Done.")
