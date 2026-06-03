# -*- coding: utf-8 -*-
"""
High-Density Lunar Environment with Convex Obstacles.

Models a 100km x 100km lunar surface with dense obstacle field based on
real LROC/LOLA morphometric data:

  - Impact craters: power-law size-frequency distribution (Neukum 2001)
    * D > 5 km: 3-5 (complex craters with central peaks)
    * D 1-5 km: 15-25 (simple craters)
    * D 0.3-1 km: 60-100 (secondary craters)
    * D 50-300 m: 150-300 (microcraters, clustered)
  - Wrinkle ridges: compressional tectonic features (3-8 ridges)
  - Rilles: sinuous channels from ancient lava flows (2-4 rilles)
  - Boulder fields: ejecta blankets around fresh craters
  - Regolith heterogeneity: roughness patches from varying maturity

Scientific context (Shackleton-Aitken corridor):
  - Permanently Shadowed Regions (PSR) at south pole → water ice
  - Thorium-rich Procellarum KREEP Terrane → radioactive heat sources
  - Magnetic anomalies (Reiner Gamma) → solar wind shielding
  - Volcanic domes (Marius Hills) → lava tube candidates
  - Impact melt sheets → geochronology sampling sites
"""

import numpy as np
import matplotlib as mpl
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
from matplotlib.patches import Polygon as MplPolygon, FancyArrowPatch
from matplotlib.colors import LinearSegmentedColormap, ListedColormap
from dataclasses import dataclass
from typing import List, Tuple

# Nature style
mpl.rcParams.update({
    'font.family': 'sans-serif',
    'font.sans-serif': ['Helvetica', 'Arial', 'DejaVu Sans'],
    'font.size': 7,
    'axes.linewidth': 0.5,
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
    'savefig.pad_inches': 0.05,
})


@dataclass
class Crater:
    """Elliptical convex obstacle (impact crater)."""
    cx: float
    cy: float
    rx: float
    ry: float
    depth: float
    rim_width: float
    angle: float = 0.0

    def vertices(self, n: int = 36) -> np.ndarray:
        t = np.linspace(0, 2 * np.pi, n, endpoint=False)
        x = self.rx * np.cos(t)
        y = self.ry * np.sin(t)
        cos_a, sin_a = np.cos(self.angle), np.sin(self.angle)
        xr = x * cos_a - y * sin_a + self.cx
        yr = x * sin_a + y * cos_a + self.cy
        return np.column_stack([xr, yr])


@dataclass
class Boulder:
    """Circular convex obstacle."""
    x: float
    y: float
    radius: float

    def vertices(self, n: int = 12) -> np.ndarray:
        t = np.linspace(0, 2 * np.pi, n, endpoint=False)
        return np.column_stack([
            self.x + self.radius * np.cos(t),
            self.y + self.radius * np.sin(t)
        ])


@dataclass
class Ridge:
    """Wrinkle ridge (linear convex obstacle, approximated as thin polygon)."""
    x1: float; y1: float
    x2: float; y2: float
    width: float
    height: float

    def vertices(self) -> np.ndarray:
        dx = self.x2 - self.x1
        dy = self.y2 - self.y1
        length = np.sqrt(dx**2 + dy**2)
        nx = -dy / length * self.width / 2
        ny = dx / length * self.width / 2
        return np.array([
            [self.x1 + nx, self.y1 + ny],
            [self.x2 + nx, self.y2 + ny],
            [self.x2 - nx, self.y2 - ny],
            [self.x1 - nx, self.y1 - ny],
        ])


@dataclass
class Rille:
    """Sinuous rille (lava channel), narrow linear depression."""
    points: np.ndarray  # (N, 2) centerline
    width: float

    def vertices(self) -> np.ndarray:
        """Build polygon from centerline with constant width."""
        pts = self.points
        n = len(pts)
        left = []
        right = []
        for i in range(n):
            if i == 0:
                dx = pts[1, 0] - pts[0, 0]
                dy = pts[1, 1] - pts[0, 1]
            elif i == n - 1:
                dx = pts[n - 1, 0] - pts[n - 2, 0]
                dy = pts[n - 1, 1] - pts[n - 2, 1]
            else:
                dx = pts[i + 1, 0] - pts[i - 1, 0]
                dy = pts[i + 1, 1] - pts[i - 1, 1]
            length = np.sqrt(dx**2 + dy**2) + 1e-10
            nx = -dy / length * self.width / 2
            ny = dx / length * self.width / 2
            left.append([pts[i, 0] + nx, pts[i, 1] + ny])
            right.append([pts[i, 0] - nx, pts[i, 1] - ny])
        return np.array(left + right[::-1])


@dataclass
class ScienceZone:
    """Region of scientific interest with label and type."""
    cx: float
    cy: float
    radius: float
    zone_type: str  # 'PSR', 'KREEP', 'magnetic', 'volcanic', 'melt_sheet'
    label: str


@dataclass
class ChargingStation:
    x: float
    y: float
    capacity: int = 2


@dataclass
class PatrolArea:
    cx: float
    cy: float
    radius: float
    label: str


class LunarEnvironment:
    """
    Dense 2D lunar surface with convex obstacles.

    Coordinate system: 100 km x 100 km.
    """

    def __init__(self, size_km: float = 100.0, resolution: int = 500,
                 seed: int = 42):
        self.size = size_km
        self.res = resolution
        self.rng = np.random.RandomState(seed)

        self.x = np.linspace(0, size_km, resolution)
        self.y = np.linspace(0, size_km, resolution)
        self.X, self.Y = np.meshgrid(self.x, self.y)

        self.elevation = np.zeros((resolution, resolution))
        self.craters: List[Crater] = []
        self.boulders: List[Boulder] = []
        self.ridges: List[Ridge] = []
        self.rilles: List[Rille] = []
        self.science_zones: List[ScienceZone] = []
        self.charging_stations: List[ChargingStation] = []
        self.patrol_areas: List[PatrolArea] = []
        self.cost_map = np.ones((resolution, resolution))

    def generate(self):
        self._add_base_terrain()
        self._add_craters_dense()
        self._add_ridges()
        self._add_rilles()
        self._add_boulders_dense()
        self._add_science_zones()
        self._add_charging_stations()
        self._add_patrol_areas()
        self._build_cost_map()

    def _add_base_terrain(self):
        """Multi-scale mare surface undulation."""
        for _ in range(5):
            freq = self.rng.uniform(0.015, 0.08)
            amp = self.rng.uniform(1, 12)
            phx = self.rng.uniform(0, 2 * np.pi)
            phy = self.rng.uniform(0, 2 * np.pi)
            self.elevation += amp * np.sin(freq * self.X + phx) * \
                              np.cos(freq * self.Y + phy)

    def _add_craters_dense(self):
        """Dense crater population following Neukum (2001) size-frequency."""
        # Complex craters (D > 5 km): 3-5
        for _ in range(self.rng.randint(3, 6)):
            rx = self.rng.uniform(3, 8)
            ry = rx * self.rng.uniform(0.75, 1.25)
            c = Crater(
                cx=self.rng.uniform(12, self.size - 12),
                cy=self.rng.uniform(12, self.size - 12),
                rx=rx, ry=ry,
                depth=self.rng.uniform(80, 250),
                rim_width=self.rng.uniform(0.5, 1.5),
                angle=self.rng.uniform(0, np.pi),
            )
            self.craters.append(c)

        # Simple craters (D 1-5 km): 15-25
        for _ in range(self.rng.randint(15, 26)):
            rx = self.rng.uniform(0.5, 2.5)
            ry = rx * self.rng.uniform(0.7, 1.3)
            c = Crater(
                cx=self.rng.uniform(5, self.size - 5),
                cy=self.rng.uniform(5, self.size - 5),
                rx=rx, ry=ry,
                depth=self.rng.uniform(15, 80),
                rim_width=self.rng.uniform(0.2, 0.8),
                angle=self.rng.uniform(0, np.pi),
            )
            self.craters.append(c)

        # Secondary craters (D 0.3-1 km): 60-100
        for _ in range(self.rng.randint(60, 101)):
            rx = self.rng.uniform(0.15, 0.5)
            ry = rx * self.rng.uniform(0.6, 1.4)
            c = Crater(
                cx=self.rng.uniform(2, self.size - 2),
                cy=self.rng.uniform(2, self.size - 2),
                rx=rx, ry=ry,
                depth=self.rng.uniform(3, 20),
                rim_width=self.rng.uniform(0.05, 0.2),
                angle=self.rng.uniform(0, np.pi),
            )
            self.craters.append(c)

        # Microcraters (D 50-300 m): 150-300, clustered near fresh craters
        for _ in range(self.rng.randint(150, 301)):
            # 60% clustered near existing crater rims
            if self.rng.random() < 0.6 and self.craters:
                parent = self.craters[self.rng.randint(0, len(self.craters))]
                angle = self.rng.uniform(0, 2 * np.pi)
                dist = self.rng.uniform(0.6, 1.5)
                bx = parent.cx + dist * parent.rx * np.cos(angle)
                by = parent.cy + dist * parent.ry * np.sin(angle)
            else:
                bx = self.rng.uniform(1, self.size - 1)
                by = self.rng.uniform(1, self.size - 1)
            rx = self.rng.uniform(0.025, 0.15)
            ry = rx * self.rng.uniform(0.6, 1.4)
            c = Crater(
                cx=bx, cy=by, rx=rx, ry=ry,
                depth=self.rng.uniform(0.5, 5),
                rim_width=self.rng.uniform(0.01, 0.05),
                angle=self.rng.uniform(0, np.pi),
            )
            self.craters.append(c)

        # Apply to elevation
        for c in self.craters:
            cos_a, sin_a = np.cos(c.angle), np.sin(c.angle)
            dx = self.X - c.cx
            dy = self.Y - c.cy
            xr = dx * cos_a + dy * sin_a
            yr = -dx * sin_a + dy * cos_a
            r_norm = np.sqrt((xr / c.rx)**2 + (yr / c.ry)**2)
            bowl = -c.depth * np.exp(-0.5 * (r_norm / 0.55)**2)
            rim = (c.depth * 0.35) * np.exp(-0.5 * ((r_norm - 1.0) / 0.12)**2)
            self.elevation += bowl + rim

    def _add_ridges(self):
        """Wrinkle ridges (compressional tectonic features)."""
        n = self.rng.randint(4, 9)
        for _ in range(n):
            x1 = self.rng.uniform(5, self.size - 5)
            y1 = self.rng.uniform(5, self.size - 5)
            angle = self.rng.uniform(0, np.pi)
            length = self.rng.uniform(8, 30)
            x2 = x1 + length * np.cos(angle)
            y2 = y1 + length * np.sin(angle)
            r = Ridge(x1=x1, y1=y1, x2=x2, y2=y2,
                      width=self.rng.uniform(0.3, 1.0),
                      height=self.rng.uniform(10, 50))
            self.ridges.append(r)

        for r in self.ridges:
            dx = r.x2 - r.x1
            dy = r.y2 - r.y1
            len_sq = dx**2 + dy**2
            t = np.clip(((self.X - r.x1) * dx + (self.Y - r.y1) * dy) / len_sq, 0, 1)
            proj_x = r.x1 + t * dx
            proj_y = r.y1 + t * dy
            dist = np.sqrt((self.X - proj_x)**2 + (self.Y - proj_y)**2)
            self.elevation += r.height * np.exp(-0.5 * (dist / r.width)**2)

    def _add_rilles(self):
        """Sinuous rilles (lava channels from ancient volcanic activity)."""
        n_rilles = self.rng.randint(2, 5)
        for _ in range(n_rilles):
            # Generate sinuous centerline
            start_x = self.rng.uniform(10, self.size - 10)
            start_y = self.rng.uniform(10, self.size - 10)
            direction = self.rng.uniform(0, 2 * np.pi)
            n_pts = self.rng.randint(15, 30)
            pts = [(start_x, start_y)]
            for i in range(n_pts - 1):
                # Meander
                direction += self.rng.uniform(-0.4, 0.4)
                step = self.rng.uniform(0.8, 2.0)
                nx = pts[-1][0] + step * np.cos(direction)
                ny = pts[-1][1] + step * np.sin(direction)
                nx = np.clip(nx, 2, self.size - 2)
                ny = np.clip(ny, 2, self.size - 2)
                pts.append((nx, ny))
            points = np.array(pts)
            rille = Rille(points=points, width=self.rng.uniform(0.08, 0.25))
            self.rilles.append(rille)

        # Apply rilles as negative elevation (channels)
        for rille in self.rilles:
            for pt in rille.points:
                dist = np.sqrt((self.X - pt[0])**2 + (self.Y - pt[1])**2)
                self.elevation -= 5 * np.exp(-0.5 * (dist / rille.width)**2)

    def _add_boulders_dense(self):
        """Dense boulder fields near crater ejecta blankets."""
        for c in self.craters:
            if c.rx < 0.3:
                continue
            n = int(c.rx * self.rng.uniform(3, 8))
            for _ in range(n):
                angle = self.rng.uniform(0, 2 * np.pi)
                dist = self.rng.uniform(0.8, 1.4)
                bx = c.cx + dist * c.rx * np.cos(angle) * np.cos(c.angle) - \
                     dist * c.ry * np.sin(angle) * np.sin(c.angle)
                by = c.cy + dist * c.rx * np.cos(angle) * np.sin(c.angle) + \
                     dist * c.ry * np.sin(angle) * np.cos(c.angle)
                br = self.rng.uniform(0.015, 0.12)
                if 0 < bx < self.size and 0 < by < self.size:
                    self.boulders.append(Boulder(bx, by, br))

        # Scattered field boulders
        for _ in range(self.rng.randint(80, 150)):
            bx = self.rng.uniform(1, self.size - 1)
            by = self.rng.uniform(1, self.size - 1)
            br = self.rng.uniform(0.01, 0.06)
            self.boulders.append(Boulder(bx, by, br))

    def _add_science_zones(self):
        """Regions of scientific interest with real lunar context."""
        zones = [
            ScienceZone(15, 80, 6, 'PSR',
                        'Shackleton PSR\n(Water ice detection)'),
            ScienceZone(70, 75, 5, 'KREEP',
                        'Procellarum KREEP\n(Th anomaly)'),
            ScienceZone(85, 30, 4, 'magnetic',
                        'Reiner Gamma\n(Magnetic anomaly)'),
            ScienceZone(30, 25, 5, 'volcanic',
                        'Marius Hills\n(Lava tube candidate)'),
            ScienceZone(55, 55, 4, 'melt_sheet',
                        'Copernicus melt\n(Geochronology)'),
        ]
        self.science_zones = zones

    def _add_charging_stations(self):
        """Place charging stations in accessible regions."""
        candidates = [
            (10, 10), (90, 90), (10, 90), (90, 10),
            (50, 8), (8, 50), (92, 50), (50, 92),
        ]
        placed = 0
        for cx, cy in candidates:
            if placed >= 5:
                break
            free = True
            for c in self.craters:
                cos_a, sin_a = np.cos(c.angle), np.sin(c.angle)
                dx, dy = cx - c.cx, cy - c.cy
                xr = dx * cos_a + dy * sin_a
                yr = -dx * sin_a + dy * cos_a
                r_norm = np.sqrt((xr / c.rx)**2 + (yr / c.ry)**2)
                if r_norm < 1.5:
                    free = False
                    break
            if free:
                self.charging_stations.append(ChargingStation(cx, cy))
                placed += 1

    def _add_patrol_areas(self):
        """Define patrol zones for cyclic monitoring missions."""
        patrols = [
            PatrolArea(15, 80, 5, 'PSR patrol'),
            PatrolArea(70, 75, 4, 'KREEP patrol'),
            PatrolArea(85, 30, 4, 'Magnetic patrol'),
            PatrolArea(30, 25, 4, 'Volcanic patrol'),
            PatrolArea(55, 55, 3.5, 'Melt patrol'),
        ]
        self.patrol_areas = patrols

    def _build_cost_map(self):
        """Build traversal cost map from all obstacle types."""
        self.cost_map = np.ones_like(self.elevation)

        # Slope penalty
        gy, gx = np.gradient(self.elevation, self.x[1] - self.x[0])
        slope = np.sqrt(gx**2 + gy**2)
        self.cost_map += 0.02 * slope

        # Crater interiors + rims
        for c in self.craters:
            cos_a, sin_a = np.cos(c.angle), np.sin(c.angle)
            dx = self.X - c.cx
            dy = self.Y - c.cy
            xr = dx * cos_a + dy * sin_a
            yr = -dx * sin_a + dy * cos_a
            r_norm = np.sqrt((xr / c.rx)**2 + (yr / c.ry)**2)
            inside = r_norm < 0.8
            self.cost_map[inside] += 2.0 * (c.depth / 100.0)
            rim = (r_norm > 0.85) & (r_norm < 1.15)
            self.cost_map[rim] += 8.0

        # Boulders: impassable
        for b in self.boulders:
            dist = np.sqrt((self.X - b.x)**2 + (self.Y - b.y)**2)
            mask = dist < b.radius * 1.5
            self.cost_map[mask] = 100.0

        # Ridges: high cost
        for r in self.ridges:
            dx = r.x2 - r.x1
            dy = r.y2 - r.y1
            len_sq = dx**2 + dy**2
            t = np.clip(((self.X - r.x1) * dx + (self.Y - r.y1) * dy) / len_sq, 0, 1)
            proj_x = r.x1 + t * dx
            proj_y = r.y1 + t * dy
            dist = np.sqrt((self.X - proj_x)**2 + (self.Y - proj_y)**2)
            self.cost_map[dist < r.width * 2] += 5.0

        # Rilles: moderate cost (channels are passable but rough)
        for rille in self.rilles:
            for pt in rille.points:
                dist = np.sqrt((self.X - pt[0])**2 + (self.Y - pt[1])**2)
                mask = dist < rille.width * 2
                self.cost_map[mask] += 2.0

    def get_obstacle_mask(self) -> np.ndarray:
        return self.cost_map > 50.0

    def is_passable(self, x: float, y: float) -> bool:
        ix = int(x / self.size * self.res)
        iy = int(y / self.size * self.res)
        ix = np.clip(ix, 0, self.res - 1)
        iy = np.clip(iy, 0, self.res - 1)
        return self.cost_map[iy, ix] < 50.0


# ── Visualization ─────────────────────────────────────────────────

ZONE_COLORS = {
    'PSR': '#1565C0',
    'KREEP': '#FF8F00',
    'magnetic': '#7B1FA2',
    'volcanic': '#E53935',
    'melt_sheet': '#00838F',
}

ZONE_MARKERS = {
    'PSR': 's',
    'KREEP': '^',
    'magnetic': 'D',
    'volcanic': 'P',
    'melt_sheet': 'h',
}


def plot_lunar_environment(env: LunarEnvironment, output_path: str = None):
    """Nature-style 4-panel figure of the dense lunar environment."""
    fig, axes = plt.subplots(2, 2, figsize=(7.2, 6.0))

    # ── Panel (a): Obstacle map ──
    ax = axes[0, 0]
    obs_mask = env.get_obstacle_mask().astype(float)
    cmap_bin = ListedColormap(['#E8E8F0', '#2D2D44'])
    ax.pcolormesh(env.X, env.Y, obs_mask, cmap=cmap_bin,
                  shading='auto', rasterized=True, vmin=0, vmax=1)

    # Only draw craters with rx > 0.5 to avoid clutter
    for c in env.craters:
        if c.rx > 0.5:
            verts = c.vertices(n=36)
            poly = MplPolygon(verts, closed=True, fill=False,
                              edgecolor='#999', linewidth=0.3, alpha=0.5)
            ax.add_patch(poly)

    for r in env.ridges:
        verts = r.vertices()
        poly = MplPolygon(verts, closed=True, fill=True,
                          facecolor='#8D6E63', edgecolor='#5D4037',
                          linewidth=0.3, alpha=0.5)
        ax.add_patch(poly)

    for cs in env.charging_stations:
        ax.plot(cs.x, cs.y, 'D', color='#FFB300', markersize=5,
                markeredgecolor='#E65100', markeredgewidth=0.5, zorder=5)

    ax.set_xlim(0, env.size)
    ax.set_ylim(0, env.size)
    ax.set_aspect('equal')
    ax.set_xlabel('X (km)', fontsize=7)
    ax.set_ylabel('Y (km)', fontsize=7)
    ax.set_title('(a) Obstacle map', fontsize=8,
                 fontweight='bold', loc='left', pad=6)

    # ── Panel (b): Elevation ──
    ax2 = axes[0, 1]
    colors_lunar = ['#1a1a2e', '#2d2d44', '#404060', '#5a5a7a',
                    '#7a7a9a', '#9a9ab0', '#b8b8c8', '#d0d0dc',
                    '#e8e8f0', '#f5f5fa']
    cmap_lunar = LinearSegmentedColormap.from_list('lunar', colors_lunar, N=256)
    elev_display = np.clip(env.elevation, -150, 150)
    im2 = ax2.pcolormesh(env.X, env.Y, elev_display, cmap=cmap_lunar,
                         shading='auto', rasterized=True)
    cbar2 = fig.colorbar(im2, ax=ax2, shrink=0.8, aspect=20, pad=0.02)
    cbar2.set_label('Elevation (m)', fontsize=6)
    cbar2.ax.tick_params(labelsize=5)
    ax2.set_xlim(0, env.size)
    ax2.set_ylim(0, env.size)
    ax2.set_aspect('equal')
    ax2.set_xlabel('X (km)', fontsize=7)
    ax2.set_ylabel('Y (km)', fontsize=7)
    ax2.set_title('(b) Elevation', fontsize=8,
                  fontweight='bold', loc='left', pad=6)

    # ── Panel (c): Science zones ──
    ax3 = axes[1, 0]
    ax3.pcolormesh(env.X, env.Y, elev_display, cmap=cmap_lunar,
                   shading='auto', rasterized=True, alpha=0.3)

    for zone in env.science_zones:
        color = ZONE_COLORS.get(zone.zone_type, '#666')
        marker = ZONE_MARKERS.get(zone.zone_type, 'o')
        circle = plt.Circle((zone.cx, zone.cy), zone.radius,
                             fill=False, color=color, lw=1.0, ls='--', alpha=0.8)
        ax3.add_patch(circle)
        ax3.plot(zone.cx, zone.cy, marker=marker, color=color, markersize=6,
                 markeredgecolor='white', markeredgewidth=0.5, zorder=5)
        ax3.annotate(zone.label, (zone.cx, zone.cy), fontsize=4,
                     ha='center', va='bottom', color=color,
                     xytext=(0, zone.radius * 3 + 2),
                     textcoords='offset points', fontweight='bold')

    for pa in env.patrol_areas:
        circle = plt.Circle((pa.cx, pa.cy), pa.radius, fill=False,
                            color='#1565C0', lw=0.6, ls=':', alpha=0.5)
        ax3.add_patch(circle)

    ax3.set_xlim(0, env.size)
    ax3.set_ylim(0, env.size)
    ax3.set_aspect('equal')
    ax3.set_xlabel('X (km)', fontsize=7)
    ax3.set_ylabel('Y (km)', fontsize=7)
    ax3.set_title('(c) Science zones & patrol areas', fontsize=8,
                  fontweight='bold', loc='left', pad=6)

    legend_sci = [
        plt.Line2D([0], [0], marker='s', color='w',
                    markerfacecolor='#1565C0', markersize=4, label='PSR (water ice)'),
        plt.Line2D([0], [0], marker='^', color='w',
                    markerfacecolor='#FF8F00', markersize=4, label='KREEP (Th)'),
        plt.Line2D([0], [0], marker='D', color='w',
                    markerfacecolor='#7B1FA2', markersize=4, label='Magnetic'),
        plt.Line2D([0], [0], marker='P', color='w',
                    markerfacecolor='#E53935', markersize=4, label='Volcanic'),
        plt.Line2D([0], [0], marker='h', color='w',
                    markerfacecolor='#00838F', markersize=4, label='Melt sheet'),
    ]
    ax3.legend(handles=legend_sci, loc='lower right', fontsize=4.5,
              framealpha=0.9, edgecolor='#CCCCCC')

    # ── Panel (d): Traversal cost ──
    ax4 = axes[1, 1]
    cost_display = np.clip(env.cost_map, 1, 10)
    colors_cost = ['#1B5E20', '#2E7D32', '#43A047', '#66BB6A',
                   '#A5D6A7', '#FFF9C4', '#FFD54F', '#FF8F00',
                   '#E53935', '#B71C1C']
    cmap_cost = LinearSegmentedColormap.from_list('cost', colors_cost, N=256)
    im4 = ax4.pcolormesh(env.X, env.Y, cost_display, cmap=cmap_cost,
                         shading='auto', rasterized=True, vmin=1, vmax=10)
    cbar4 = fig.colorbar(im4, ax=ax4, shrink=0.8, aspect=20, pad=0.02)
    cbar4.set_label('Traversal cost', fontsize=6)
    cbar4.ax.tick_params(labelsize=5)
    ax4.set_xlim(0, env.size)
    ax4.set_ylim(0, env.size)
    ax4.set_aspect('equal')
    ax4.set_xlabel('X (km)', fontsize=7)
    ax4.set_ylabel('Y (km)', fontsize=7)
    ax4.set_title('(d) Traversal cost', fontsize=8,
                  fontweight='bold', loc='left', pad=6)

    fig.suptitle('Lunar Surface: Shackleton-Aitken Corridor (100 x 100 km)',
                 fontsize=9, fontweight='bold', y=0.99)
    plt.tight_layout()

    if output_path:
        fig.savefig(output_path, dpi=300, bbox_inches='tight')
        print(f"Saved: {output_path}")
    plt.close(fig)
    return fig


if __name__ == '__main__':
    import os
    output_dir = 'figures'
    os.makedirs(output_dir, exist_ok=True)

    print("Generating dense lunar environment...")
    env = LunarEnvironment(size_km=100.0, resolution=500, seed=42)
    env.generate()

    print(f"  Craters: {len(env.craters)}")
    print(f"  Boulders: {len(env.boulders)}")
    print(f"  Ridges: {len(env.ridges)}")
    print(f"  Rilles: {len(env.rilles)}")
    print(f"  Science zones: {len(env.science_zones)}")
    print(f"  Charging stations: {len(env.charging_stations)}")
    print(f"  Patrol areas: {len(env.patrol_areas)}")

    print("\nPlotting...")
    plot_lunar_environment(env, os.path.join(output_dir, 'lunar_environment.png'))
    print("Done.")
