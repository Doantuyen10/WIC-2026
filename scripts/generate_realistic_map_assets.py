#!/usr/bin/env python3
"""
Generates high-resolution PBR textures and multi-story 3D SDF urban disaster scenery for the
Expanded Post-Disaster Emergency Communication City Map (280m x 280m Gazebo 3D):
  - Realistic Multi-Tier Urban Skyline:
      * Downtown High-Rise Skyscrapers & Stepped Towers (15.0m - 21.5m, 6-10 stories)
      * Mid-Rise Apartments, Offices & Emergency Hospital (7.5m - 14.5m, 3-6 stories)
      * Low-Rise Houses, Shops, Shelters & Collapsed Ruins (2.4m - 5.5m, 1-2 stories)
  - Active Urban Ring Zone  : [-94, 94] x [-94, 94] m (<-> [60, 1940] m wireless, 1:10 scale)
  - Outer Disaster Buffer   : [-140, -96] & [96, 140] m with suburban ruins, forests & hills
"""

import math
import os
import shutil
import numpy as np
from PIL import Image, ImageDraw

PROJECT_DIR = "/home/doantuyen/WIC-2026"
VALLEY_DIR = os.path.join(PROJECT_DIR, "models", "realistic_valley")
VALLEY_TEX_DIR = os.path.join(VALLEY_DIR, "textures")
IOT_TEX_DIR = os.path.join(PROJECT_DIR, "models", "iot_station", "textures")
BS_TEX_DIR = os.path.join(PROJECT_DIR, "models", "ground_base_station", "textures")
WEB_DIR = os.path.join(PROJECT_DIR, "web_dashboard")

os.makedirs(VALLEY_TEX_DIR, exist_ok=True)
os.makedirs(IOT_TEX_DIR, exist_ok=True)
os.makedirs(BS_TEX_DIR, exist_ok=True)
os.makedirs(WEB_DIR, exist_ok=True)

WORLD_SPAN_GZ = 280.0

# (name, bx, by, sx, sy, sz_height, kind)
# Suburban / Central Vietnam Low-Rise Flood-Disaster Residential Area (1-3 stories: 2.8m - 8.4m Gazebo)
# All rooftops stay strictly below UAV cruise altitude (10m - 20m Gazebo <-> 50m - 100m wireless),
# visually matching 3GPP TR 36.777 Table B-1 UMa-AV LoS physics.
URBAN_BUILDINGS = [
    # --- NW Quadrant (Low-rise flooded neighborhood, corrugated tin roofs & landslide ruins) ---
    ("bldg_nw_1", -63.0, 63.0, 10.5, 9.0, 6.2, "ruined"),
    ("bldg_nw_5", -80.0, 80.0, 8.5, 7.0, 4.2, "collapsed"),
    ("bldg_nw_7", -80.0, 61.0, 7.5, 6.8, 4.4, "tin_roof"),
    ("bldg_nw_2", -19.0, 65.0, 10.8, 9.2, 7.8, "office"),
    ("bldg_nw_6", -35.0, 80.0, 9.0, 7.0, 6.2, "residential"),
    ("bldg_nw_8", -35.0, 61.0, 8.0, 6.8, 5.4, "damaged"),
    ("bldg_nw_3", -74.0, 28.0, 10.5, 9.2, 4.8, "collapsed"),
    ("bldg_nw_9", -60.0, 14.0, 8.5, 7.2, 5.8, "damaged"),
    ("bldg_nw_4", -28.0, 28.0, 9.5, 8.6, 5.5, "ruined"),
    ("bldg_nw_10", -14.0, 15.0, 7.6, 6.8, 4.2, "tin_roof"),

    # --- NE Quadrant (Commune center, low-rise residential & flooded houses) ---
    ("bldg_ne_1", 20.0, 73.0, 11.2, 9.2, 8.0, "office"),
    ("bldg_ne_7", 36.0, 81.0, 8.2, 6.8, 4.6, "tin_roof"),
    ("bldg_ne_8", 16.0, 58.0, 8.0, 6.5, 6.4, "residential"),
    ("bldg_ne_6", 60.0, 81.0, 9.2, 7.6, 4.5, "collapsed"),
    ("bldg_ne_2", 79.0, 60.0, 10.0, 8.5, 6.4, "ruined"),
    ("bldg_ne_3", 75.0, 28.0, 10.2, 8.8, 6.8, "damaged"),
    ("bldg_ne_9", 60.0, 15.0, 8.5, 7.2, 4.3, "lowrise"),
    ("bldg_ne_4", 34.0, 15.0, 8.5, 7.2, 4.4, "collapsed"),
    ("bldg_ne_5", 15.0, 34.0, 8.4, 7.4, 6.8, "residential"),

    # --- SW Quadrant (Low-rise neighborhood near command post, open helipad takeoff corridor) ---
    ("bldg_sw_1", -74.0, -20.0, 10.2, 8.6, 7.2, "residential"),
    ("bldg_sw_5", -60.0, -35.0, 8.2, 7.0, 4.3, "tin_roof"),
    ("bldg_sw_2", -20.0, -74.0, 10.5, 8.8, 4.8, "collapsed"),
    ("bldg_sw_6", -36.0, -60.0, 8.6, 7.4, 6.0, "damaged"),
    ("bldg_sw_3", -34.0, -15.0, 8.6, 7.4, 5.2, "ruined"),
    ("bldg_sw_4", -15.0, -34.0, 8.4, 7.4, 4.2, "collapsed"),

    # --- SE Quadrant (2-3 story District Clinic/Hospital, low-rise residential & tin-roof houses) ---
    ("bldg_se_1", 22.0, -18.0, 11.0, 9.0, 8.2, "hospital"),
    ("bldg_se_2", 35.0, -34.0, 8.5, 7.2, 4.5, "tin_roof"),
    ("bldg_se_3", 20.0, -73.0, 10.5, 8.8, 7.2, "residential"),
    ("bldg_se_7", 36.0, -61.0, 8.4, 7.0, 5.6, "residential"),
    ("bldg_se_4", 73.0, -26.0, 10.2, 8.6, 6.5, "damaged"),
    ("bldg_se_8", 59.0, -14.0, 8.0, 6.8, 4.2, "lowrise"),
    ("bldg_se_5", 63.0, -64.0, 10.8, 8.8, 4.6, "collapsed"),
    ("bldg_se_6", 80.0, -80.0, 9.0, 7.4, 5.8, "ruined"),

    # --- Outer Suburban Village Ring (1-2 story houses & flood-damaged shelters outside +-94m Ring) ---
    ("bldg_out_n1", -56.0, 108.0, 9.8, 7.8, 4.2, "collapsed"),
    ("bldg_out_n2", 26.0, 108.0, 9.2, 7.5, 5.6, "ruined"),
    ("bldg_out_n3", 52.0, 106.0, 7.5, 6.5, 4.1, "tin_roof"),
    ("bldg_out_e1", 108.0, 58.0, 9.6, 8.2, 4.4, "collapsed"),
    ("bldg_out_e2", 108.0, -26.0, 9.4, 7.8, 5.8, "damaged"),
    ("bldg_out_e3", 106.0, -52.0, 7.6, 6.4, 4.2, "lowrise"),
    ("bldg_out_s1", -24.0, -108.0, 9.8, 7.8, 4.8, "ruined"),
    ("bldg_out_s2", 56.0, -108.0, 9.2, 7.6, 3.8, "collapsed"),
    ("bldg_out_w1", -108.0, 56.0, 9.6, 8.2, 5.0, "ruined"),
    ("bldg_out_w2", -108.0, -24.0, 9.4, 7.8, 4.0, "collapsed"),
]

FIRE_HOTSPOTS = [
    (-63.0, 63.0, 5.2),
    (73.0, -26.0, 5.5),
    (34.0, 15.0, 3.8),
]

MUD_FLOOD_ZONES = [
    (-108.0, 14.0, 16.5, 11.5),
    (108.0, -78.0, 17.0, 11.5),
    (18.0, -110.0, 19.0, 10.5),
    (-18.0, 110.0, 18.0, 10.5),
    (-68.0, -4.0, 11.5, 7.5),
    (68.0, 4.0, 12.0, 8.0),
    (44.0, 48.0, 14.5, 9.5),
    (-42.0, 46.0, 13.0, 8.5),
    (48.0, -48.0, 14.0, 9.0),
    (0.0, -96.0, 15.5, 8.5),
]

OUTER_HILLS = [
    ("hill_nw", -124.0, 118.0, 18.0, 6.5),
    ("hill_ne", 122.0, 120.0, 19.0, 7.2),
    ("hill_se", 124.0, -118.0, 18.5, 6.8),
    ("hill_sw", -134.0, -82.0, 13.0, 5.8),
    ("hill_n", -38.0, 128.0, 17.5, 7.2),
    ("hill_s", -62.0, -126.0, 17.0, 6.0),
    ("hill_e", 128.0, 28.0, 16.5, 6.6),
    ("hill_w", -128.0, -62.0, 17.0, 6.4),
]

RESCUE_VEHICLES = [
    ("firetruck_1", -32.0, 4.2, 0.0, "firetruck"),
    ("firetruck_2", 18.0, 22.5, 0.785, "firetruck"),
    ("ambulance_1", 12.0, -3.8, 3.1416, "ambulance"),
    ("ambulance_2", -38.0, -44.2, 0.0, "ambulance"),
    ("firetruck_3", 58.0, -3.8, 3.1416, "firetruck"),
    ("ambulance_3", -3.8, 62.0, -1.5708, "ambulance"),
]

STANDING_TREES = [
    # Outer greenbelt & perimeter trees (dense foliage for NLoS attenuation)
    (-114, 88, "pine"), (-98, 108, "broadleaf"), (-82, 112, "pine"), (-38, 114, "broadleaf"),
    (-110, 72, "broadleaf"), (-106, 96, "pine"), (-72, 116, "broadleaf"), (-54, 118, "pine"),
    (-22, 116, "pine"), (-8, 114, "broadleaf"), (12, 118, "pine"), (24, 114, "broadleaf"),
    (38, 116, "pine"), (64, 114, "broadleaf"), (84, 112, "pine"), (104, 104, "broadleaf"),
    (112, 88, "pine"), (118, 68, "broadleaf"), (116, 36, "broadleaf"), (118, 14, "pine"),
    (118, -14, "broadleaf"), (116, -40, "pine"), (118, -68, "broadleaf"), (112, -96, "broadleaf"),
    (102, -108, "pine"), (84, -114, "pine"), (64, -116, "broadleaf"), (36, -116, "broadleaf"),
    (14, -118, "pine"), (-12, -116, "broadleaf"), (-44, -114, "pine"), (-72, -114, "broadleaf"),
    (-86, -112, "broadleaf"), (-114, -84, "pine"), (-118, -62, "broadleaf"), (-116, -42, "broadleaf"),
    (-118, -14, "pine"), (-116, 12, "broadleaf"), (-116, 36, "pine"), (-114, 58, "broadleaf"),
    # NW Urban Quadrant trees
    (-84, 42, "broadleaf"), (-58, 82, "scorched"), (-38, 40, "pine"), (-10, 84, "broadleaf"),
    (-86, 68, "pine"), (-68, 84, "broadleaf"), (-54, 56, "pine"), (-26, 84, "broadleaf"),
    (-14, 54, "pine"), (-38, 18, "broadleaf"), (-66, 38, "pine"), (-84, 12, "pine"),
    (-78, 42, "broadleaf"), (-40, 14, "scorched"), (-20, 38, "broadleaf"), (-12, 68, "pine"),
    # NE Urban Quadrant trees
    (10, 84, "pine"), (38, 64, "broadleaf"), (60, 40, "scorched"), (84, 42, "pine"),
    (12, 64, "broadleaf"), (34, 62, "pine"), (58, 66, "broadleaf"), (82, 76, "pine"),
    (66, 46, "broadleaf"), (38, 38, "pine"), (84, 12, "pine"), (54, 24, "broadleaf"),
    (22, 46, "pine"), (14, 16, "broadleaf"), (44, 12, "pine"), (78, 46, "broadleaf"),
    # SW Urban Quadrant trees (keeping (-65, -65) helipad clear)
    (-84, -38, "broadleaf"), (-60, -14, "scorched"), (-38, -82, "pine"), (-14, -82, "broadleaf"),
    (-84, -14, "pine"), (-76, -40, "broadleaf"), (-42, -38, "pine"), (-18, -56, "broadleaf"),
    (-12, -16, "pine"), (-38, -28, "broadleaf"), (-82, -82, "pine"), (-56, -84, "broadleaf"),
    # SE Urban Quadrant trees
    (-10, -84, "pine"), (10, -84, "broadleaf"), (38, -82, "pine"), (60, -40, "scorched"),
    (84, -42, "broadleaf"), (84, -60, "pine"), (38, -12, "broadleaf"), (12, -36, "pine"),
    (14, -56, "broadleaf"), (36, -48, "pine"), (58, -82, "broadleaf"), (82, -16, "pine"),
    (62, -26, "broadleaf"), (40, -72, "pine"), (76, -54, "broadleaf"), (18, -84, "pine"),
]

FALLEN_TREES = [
    (-62.0, 78.0, 0.45, "uprooted"),
    (-84.0, 20.0, -0.85, "uprooted"),
    (-38.0, 20.0, 1.15, "snapped"),
    (-12.0, 38.0, -0.35, "uprooted"),
    (12.0, 24.0, 2.10, "uprooted"),
    (38.0, 70.0, -1.25, "snapped"),
    (84.0, 76.0, 0.65, "uprooted"),
    (58.0, 32.0, -2.35, "snapped"),
    (-38.0, -28.0, 0.92, "uprooted"),
    (-84.0, -6.0, -0.55, "uprooted"),
    (-12.0, -58.0, 1.75, "snapped"),
    (12.0, -38.0, -1.40, "uprooted"),
    (40.0, -72.0, 0.30, "uprooted"),
    (84.0, -52.0, -0.95, "snapped"),
    (84.0, -14.0, 2.55, "uprooted"),
    (-8.0, 78.0, -1.85, "uprooted"),
    (56.0, -82.0, 1.32, "snapped"),
    (-104.0, 72.0, 0.50, "uprooted"),
    (104.0, -8.0, -1.10, "uprooted"),
    (-40.0, 102.0, 1.45, "snapped"),
    (40.0, -102.0, -0.75, "uprooted"),
]

TILTED_POLES = [
    (-28.0, 5.4, 0.32, 0.18),
    (28.0, -5.4, -0.38, 0.15),
    (-5.4, 34.0, 0.14, -0.35),
    (5.4, -30.0, -0.22, 0.30),
    (-52.5, 28.0, 0.42, -0.12),
    (52.5, -24.0, -0.36, -0.20),
    (-76.0, 98.0, 0.28, 0.25),
    (76.0, -98.0, -0.30, -0.22),
]


def world_to_px(wx: float, wy: float, size: int = 2048, span: float = WORLD_SPAN_GZ):
    u = (wx + span / 2.0) / span
    v = (span / 2.0 - wy) / span
    return int(np.clip(u * size, 0, size - 1)), int(np.clip(v * size, 0, size - 1))


def generate_disaster_aerial_texture(size: int = 2048):
    print(f"[MapGen] Generating {size}x{size} Multi-Height Urban City Aerial Map (280m x 280m)...")
    span = WORLD_SPAN_GZ
    px_per_m = size / span

    xs = np.linspace(-span / 2.0, span / 2.0, size, dtype=np.float32)
    ys = np.linspace(span / 2.0, -span / 2.0, size, dtype=np.float32)
    X, Y = np.meshgrid(xs, ys)

    rng = np.random.default_rng(2026)
    grain = rng.normal(0.0, 1.0, (size, size)).astype(np.float32)
    n1 = np.sin(X * 0.045) * np.cos(Y * 0.045)
    n2 = np.sin((X + Y) * 0.095) * 0.5 + np.cos((X - Y) * 0.11) * 0.5
    n3 = np.sin(X * 0.23 - Y * 0.21) * 0.5

    urban_core = np.exp(-((X / 106.0) ** 2 + (Y / 106.0) ** 2))
    R = 140.0 * urban_core + 76.0 * (1.0 - urban_core) + 14.0 * n1 + 6.0 * n3 + 5.0 * grain
    G = 135.0 * urban_core + 98.0 * (1.0 - urban_core) + 12.0 * n1 + 5.0 * n3 + 5.0 * grain
    B = 122.0 * urban_core + 64.0 * (1.0 - urban_core) + 10.0 * n1 + 4.0 * n3 + 4.5 * grain

    for mx_c, my_c, rx, ry in MUD_FLOOD_ZONES:
        d_mud = np.hypot((X - mx_c) / rx, (Y - my_c) / ry)
        m_mud = d_mud < 1.08
        w_m = np.clip(1.08 - d_mud, 0.0, 1.0) * 0.86
        R = np.where(m_mud, R * (1 - w_m) + (58.0 + 10.0 * n3) * w_m, R)
        G = np.where(m_mud, G * (1 - w_m) + (92.0 + 12.0 * n3) * w_m, G)
        B = np.where(m_mud, B * (1 - w_m) + (114.0 + 14.0 * n3) * w_m, B)

    for fx, fy, _ in FIRE_HOTSPOTS:
        d_f = np.hypot(X - fx, Y - fy)
        m_scorch = d_f < 15.0
        w_s = np.clip(1.0 - d_f / 15.0, 0.0, 1.0) * 0.78
        R = np.where(m_scorch, R * (1 - w_s) + (72.0 + 18.0 * n2) * w_s, R)
        G = np.where(m_scorch, G * (1 - w_s) + (58.0 + 12.0 * n2) * w_s, G)
        B = np.where(m_scorch, B * (1 - w_s) + (48.0 + 10.0 * n2) * w_s, B)

    img_arr = np.stack(
        [np.clip(R, 0, 255), np.clip(G, 0, 255), np.clip(B, 0, 255)], axis=-1
    ).astype(np.uint8)
    img = Image.fromarray(img_arr, mode="RGB").convert("RGBA")
    draw = ImageDraw.Draw(img)

    # 16-block Paved Urban City Grid
    grid_spans = [(-90, -52), (-44, -6), (6, 44), (52, 90)]
    for gx1, gx2 in grid_spans:
        for gy1, gy2 in grid_spans:
            tl = world_to_px(gx1, gy2, size, span)
            br = world_to_px(gx2, gy1, size, span)
            draw.rounded_rectangle([tl, br], radius=10, fill=(148, 146, 140, 255), outline=(172, 170, 164, 255), width=2)

    # Road Network with Perimeter Ring Boulevard at +-94m
    roads = [
        (-132.0, 0.0, 132.0, 0.0, 8.4, True),
        (0.0, -132.0, 0.0, 132.0, 8.4, True),
        (-94.0, -94.0, 94.0, 94.0, 7.6, True),
        (-94.0, 94.0, 94.0, 94.0, 6.2, True),
        (-94.0, -94.0, 94.0, -94.0, 6.2, True),
        (-94.0, -94.0, -94.0, 94.0, 6.2, True),
        (94.0, -94.0, 94.0, 94.0, 6.2, True),
        (-94.0, 48.0, 94.0, 48.0, 5.2, False),
        (-94.0, -48.0, 94.0, -48.0, 5.2, False),
        (-48.0, -94.0, -48.0, 94.0, 5.2, False),
        (48.0, -94.0, 48.0, 94.0, 5.2, False),
    ]

    for x1, y1, x2, y2, width_m, _ in roads:
        p1 = world_to_px(x1, y1, size, span)
        p2 = world_to_px(x2, y2, size, span)
        w_px = int(width_m * px_per_m)
        draw.line([p1, p2], fill=(176, 176, 174, 255), width=w_px + 10)

    for x1, y1, x2, y2, width_m, _ in roads:
        p1 = world_to_px(x1, y1, size, span)
        p2 = world_to_px(x2, y2, size, span)
        w_px = int(width_m * px_per_m)
        draw.line([p1, p2], fill=(54, 57, 64, 255), width=w_px)

    for x1, y1, x2, y2, _, dashed in roads:
        if not dashed:
            continue
        steps = 56
        for i in range(steps):
            if i % 2 == 0:
                t0 = i / steps
                t1 = (i + 0.52) / steps
                mx = 0.5 * (x1 + (x2 - x1) * (t0 + t1))
                my = 0.5 * (y1 + (y2 - y1) * (t0 + t1))
                if math.hypot(mx, my) < 7.0:
                    continue
                p1 = world_to_px(x1 + (x2 - x1) * t0, y1 + (y2 - y1) * t0, size, span)
                p2 = world_to_px(x1 + (x2 - x1) * t1, y1 + (y2 - y1) * t1, size, span)
                draw.line([p1, p2], fill=(235, 238, 242, 255), width=max(2, int(0.24 * px_per_m)))

    # Earthquake Fault Fissures
    fissure_sites = [
        (-24.0, 0.0), (28.0, 28.0), (0.0, 56.0), (-48.0, 18.0),
        (48.0, -18.0), (-18.0, -48.0), (64.0, 0.0), (0.0, -64.0),
        (-68.0, 94.0), (68.0, -94.0),
    ]
    for cx_m, cy_m in fissure_sites:
        pts = [
            world_to_px(cx_m - 5.5, cy_m - 2.8, size, span),
            world_to_px(cx_m - 1.6, cy_m + 1.2, size, span),
            world_to_px(cx_m + 1.8, cy_m - 1.5, size, span),
            world_to_px(cx_m + 5.8, cy_m + 2.9, size, span),
        ]
        draw.line(pts, fill=(24, 24, 26, 255), width=5)

    # Pass 1 on Buildings: Height-proportional directional sun shadows so tall skyscrapers vs low houses pop!
    sh_layer = Image.new("RGBA", (size, size), (0, 0, 0, 0))
    sh_draw = ImageDraw.Draw(sh_layer)
    for _, bx, by, sx, sy, sz, kind in URBAN_BUILDINGS:
        eff_h = sz * 0.45 if kind == "collapsed" else sz
        sh_dx = eff_h * 0.34
        sh_dy = -eff_h * 0.28
        b_tl = world_to_px(bx - sx / 2, by + sy / 2, size, span)
        b_tr = world_to_px(bx + sx / 2, by + sy / 2, size, span)
        b_br = world_to_px(bx + sx / 2, by - sy / 2, size, span)
        b_bl = world_to_px(bx - sx / 2, by - sy / 2, size, span)
        s_tl = world_to_px(bx - sx / 2 + sh_dx, by + sy / 2 + sh_dy, size, span)
        s_tr = world_to_px(bx + sx / 2 + sh_dx, by + sy / 2 + sh_dy, size, span)
        s_br = world_to_px(bx + sx / 2 + sh_dx, by - sy / 2 + sh_dy, size, span)
        s_bl = world_to_px(bx - sx / 2 + sh_dx, by - sy / 2 + sh_dy, size, span)
        sh_draw.polygon([b_tr, s_tr, s_br, s_bl, b_bl, b_tl], fill=(12, 16, 24, 105))
    img = Image.alpha_composite(img, sh_layer)
    draw = ImageDraw.Draw(img)

    # Pass 2 on Buildings: Footprints, Rubble, Stepped Upper Towers & Rooftop Details (sorted low -> tall)
    r_rng = np.random.default_rng(99)
    for _, bx, by, sx, sy, sz, kind in sorted(URBAN_BUILDINGS, key=lambda b: b[5]):
        tl = world_to_px(bx - sx / 2 - 0.6, by + sy / 2 + 0.6, size, span)
        br = world_to_px(bx + sx / 2 + 0.6, by - sy / 2 - 0.6, size, span)

        if kind in ("collapsed", "ruined"):
            for _ in range(22):
                rx = bx + r_rng.uniform(-sx * 0.82, sx * 0.82)
                ry = by + r_rng.uniform(-sy * 0.82, sy * 0.82)
                rcx, rcy = world_to_px(rx, ry, size, span)
                rr = int(r_rng.uniform(0.6, 2.0) * px_per_m)
                col = int(r_rng.integers(78, 128))
                draw.ellipse([rcx - rr, rcy - rr, rcx + rr, rcy + rr], fill=(col + 12, col + 4, col - 4, 255))
            draw.rectangle([tl, br], fill=(104, 90, 80, 255), outline=(235, 92, 42, 255), width=3)
            if sz >= 11.0:
                utl = world_to_px(bx - sx * 0.34, by + sy * 0.34, size, span)
                ubr = world_to_px(bx + sx * 0.34, by - sy * 0.34, size, span)
                draw.rectangle([utl, ubr], fill=(126, 110, 98, 255), outline=(251, 146, 60, 255), width=2)

        elif kind == "skyscraper":
            # Podium + Stepped Glass High-Rise Tower + Penthouse/Helipad Roof Detail
            draw.rectangle([tl, br], fill=(86, 112, 142, 255), outline=(186, 214, 242, 255), width=3)
            off = min(2.2, sz * 0.08)
            utl = world_to_px(bx - sx * 0.36 - off * 0.3, by + sy * 0.36 + off * 0.3, size, span)
            ubr = world_to_px(bx + sx * 0.36 - off * 0.3, by - sy * 0.36 + off * 0.3, size, span)
            draw.rectangle([utl, ubr], fill=(118, 156, 196, 255), outline=(224, 242, 254, 255), width=3)
            ptl = world_to_px(bx - sx * 0.16 - off * 0.4, by + sy * 0.16 + off * 0.4, size, span)
            pbr = world_to_px(bx + sx * 0.16 - off * 0.4, by - sy * 0.16 + off * 0.4, size, span)
            draw.rectangle([ptl, pbr], fill=(182, 206, 228, 255), outline=(56, 189, 248, 255), width=2)

        elif kind == "highrise_damaged":
            draw.rectangle([tl, br], fill=(108, 100, 96, 255), outline=(245, 158, 11, 255), width=3)
            utl = world_to_px(bx - sx * 0.35, by + sy * 0.35, size, span)
            ubr = world_to_px(bx + sx * 0.30, by - sy * 0.30, size, span)
            draw.rectangle([utl, ubr], fill=(134, 122, 114, 255), outline=(251, 191, 36, 255), width=2)

        elif kind == "damaged":
            draw.rectangle([tl, br], fill=(116, 106, 98, 255), outline=(245, 158, 11, 255), width=3)

        elif kind == "hospital":
            draw.rectangle([tl, br], fill=(214, 228, 240, 255), outline=(56, 189, 248, 255), width=3)
            c1_tl = world_to_px(bx - 2.1, by + 0.65, size, span)
            c1_br = world_to_px(bx + 2.1, by - 0.65, size, span)
            c2_tl = world_to_px(bx - 0.65, by + 2.1, size, span)
            c2_br = world_to_px(bx + 0.65, by - 2.1, size, span)
            draw.rectangle([c1_tl, c1_br], fill=(220, 38, 38, 255))
            draw.rectangle([c2_tl, c2_br], fill=(220, 38, 38, 255))

        elif kind == "tin_roof":
            # Central Vietnam corrugated blue-steel low-rise house roof
            draw.rectangle([tl, br], fill=(64, 108, 152, 255), outline=(212, 228, 244, 255), width=2)
            ridge_l = world_to_px(bx - sx * 0.38, by, size, span)
            ridge_r = world_to_px(bx + sx * 0.38, by, size, span)
            draw.line([ridge_l, ridge_r], fill=(168, 204, 232, 255), width=3)

        elif kind == "lowrise":
            # Warm terracotta / slate 1-2 story low-rise house roof
            draw.rectangle([tl, br], fill=(166, 118, 94, 255), outline=(228, 196, 176, 255), width=2)
            ridge_l = world_to_px(bx - sx * 0.35, by, size, span)
            ridge_r = world_to_px(bx + sx * 0.35, by, size, span)
            draw.line([ridge_l, ridge_r], fill=(214, 174, 150, 255), width=2)

        else:
            draw.rectangle([tl, br], fill=(126, 136, 150, 255), outline=(198, 206, 216, 255), width=2)

    # Outer Hills
    for _, hx_m, hy_m, r_b, _ in OUTER_HILLS:
        hcx, hcy = world_to_px(hx_m, hy_m, size, span)
        hr = int(r_b * px_per_m)
        draw.ellipse([hcx - hr, hcy - hr, hcx + hr, hcy + hr], fill=(64, 88, 54, 255), outline=(88, 110, 74, 255), width=3)

    # Standing & Fallen Trees
    for tx, ty, tkind in STANDING_TREES:
        cx_t, cy_t = world_to_px(tx, ty, size, span)
        tr = int(2.2 * px_per_m)
        tcol = (92, 74, 54, 255) if tkind == "scorched" else (38, 108, 46, 255)
        draw.ellipse([cx_t - tr, cy_t - tr, cx_t + tr, cy_t + tr], fill=tcol, outline=(24, 68, 30, 255), width=2)

    for fx, fy, fyaw, _ in FALLEN_TREES:
        p1 = world_to_px(fx, fy, size, span)
        p2 = world_to_px(fx + 5.4 * math.cos(fyaw), fy + 5.4 * math.sin(fyaw), size, span)
        draw.line([p1, p2], fill=(96, 64, 36, 255), width=max(3, int(0.65 * px_per_m)))
        draw.ellipse([p2[0] - 11, p2[1] - 11, p2[0] + 11, p2[1] + 11], fill=(48, 96, 40, 255))

    # Paved access spur from outer SW Emergency Command Compound to the +-94m Ring Boulevard
    spur_p1 = world_to_px(-101.0, -101.0, size, span)
    spur_p2 = world_to_px(-94.0, -94.0, size, span)
    draw.line([spur_p1, spur_p2], fill=(176, 176, 174, 255), width=int(6.0 * px_per_m) + 10)
    draw.line([spur_p1, spur_p2], fill=(54, 57, 64, 255), width=int(6.0 * px_per_m))

    # Emergency Command Compound & Helipad outside active map at (-116, -116) / (-106, -106)
    cmd_tl = world_to_px(-124.0, -99.0, size, span)
    cmd_br = world_to_px(-99.0, -124.0, size, span)
    draw.rounded_rectangle([cmd_tl, cmd_br], radius=14, fill=(68, 76, 88, 255), outline=(56, 189, 248, 255), width=4)

    hx, hy = -106.0, -106.0
    cx, cy = world_to_px(hx, hy, size, span)
    rad = int(4.8 * px_per_m)
    draw.ellipse([cx - rad, cy - rad, cx + rad, cy + rad], fill=(44, 50, 58, 255), outline=(240, 244, 248, 255), width=4)
    irad = int(3.4 * px_per_m)
    draw.ellipse([cx - irad, cy - irad, cx + irad, cy + irad], outline=(34, 197, 94, 255), width=4)
    h_sz = int(1.7 * px_per_m)
    w_bar = max(3, int(0.42 * px_per_m))
    draw.line([(cx - h_sz, cy - h_sz), (cx - h_sz, cy + h_sz)], fill=(250, 250, 250, 255), width=w_bar)
    draw.line([(cx + h_sz, cy - h_sz), (cx + h_sz, cy + h_sz)], fill=(250, 250, 250, 255), width=w_bar)
    draw.line([(cx - h_sz, cy), (cx + h_sz, cy)], fill=(250, 250, 250, 255), width=w_bar)

    out_path = os.path.join(VALLEY_TEX_DIR, "valley_aerial.png")
    img.convert("RGB").save(out_path, "PNG")
    shutil.copyfile(out_path, os.path.join(WEB_DIR, "valley_aerial.png"))
    print(f"[MapGen] Saved Multi-Height Urban Aerial Texture -> {out_path}")


def generate_disaster_valley_sdf():
    """Generate 280m x 280m 3D Gazebo SDF scenery with multi-story skyscrapers, mid-rises & low-rise houses."""
    rng = np.random.default_rng(202604)
    parts = [
        '<?xml version="1.0" encoding="UTF-8"?>',
        '<sdf version="1.9">',
        '  <model name="realistic_valley">',
        '    <static>true</static>',
        '    <link name="valley_link">',
        '      <collision name="ground_collision">',
        '        <geometry><plane><normal>0 0 1</normal><size>280 280</size></plane></geometry>',
        '      </collision>',
        '      <visual name="satellite_terrain_visual">',
        '        <cast_shadows>false</cast_shadows>',
        '        <geometry><plane><normal>0 0 1</normal><size>280 280</size></plane></geometry>',
        '        <material>',
        '          <diffuse>1.0 1.0 1.0 1</diffuse>',
        '          <specular>0.08 0.08 0.08 1</specular>',
        '          <pbr><metal>',
        '            <albedo_map>model://realistic_valley/textures/valley_aerial.png</albedo_map>',
        '            <roughness>0.90</roughness><metalness>0.02</metalness>',
        '          </metal></pbr>',
        '        </material>',
        '      </visual>',
        '',
        '      <!-- Emergency Command Helipad outside active map at (-106, -106) => Wireless (-150, -150) -->',
        '      <visual name="helipad_1_pad">',
        '        <pose>-106.0 -106.0 0.03 0 0 0</pose>',
        '        <geometry><cylinder><radius>3.6</radius><length>0.06</length></cylinder></geometry>',
        '        <material><ambient>0.22 0.25 0.28 1</ambient><diffuse>0.28 0.31 0.35 1</diffuse></material>',
        '      </visual>',
        '      <visual name="helipad_1_ring">',
        '        <pose>-106.0 -106.0 0.065 0 0 0</pose>',
        '        <geometry><cylinder><radius>2.7</radius><length>0.02</length></cylinder></geometry>',
        '        <material><ambient>0.1 0.85 0.4 1</ambient><diffuse>0.15 0.92 0.45 1</diffuse><emissive>0.08 0.75 0.32 1</emissive></material>',
        '      </visual>',
    ]

    # Outer Perimeter Hills
    for hname, hx_m, hy_m, r_b, h_b in OUTER_HILLS:
        parts.append(f'      <visual name="{hname}_base">')
        parts.append(f'        <pose>{hx_m} {hy_m} {h_b*0.45:.2f} 0 0 0</pose>')
        parts.append(f'        <geometry><cylinder><radius>{r_b:.1f}</radius><length>{h_b*0.9:.2f}</length></cylinder></geometry>')
        parts.append('        <material><ambient>0.24 0.34 0.20 1</ambient><diffuse>0.30 0.42 0.24 1</diffuse></material>')
        parts.append('      </visual>')
        parts.append(f'      <visual name="{hname}_peak">')
        parts.append(f'        <pose>{hx_m} {hy_m} {h_b*0.95:.2f} 0 0 0</pose>')
        parts.append(f'        <geometry><sphere><radius>{r_b*0.62:.1f}</radius></sphere></geometry>')
        parts.append('        <material><ambient>0.34 0.38 0.30 1</ambient><diffuse>0.44 0.48 0.38 1</diffuse></material>')
        parts.append('      </visual>')

    # Muddy-Blue Floodwater Inundation Pools
    for midx, (mx, my, mrx, _) in enumerate(MUD_FLOOD_ZONES, start=1):
        parts.append(f'      <visual name="mud_pool_{midx}">')
        parts.append(f'        <pose>{mx} {my} 0.05 0 0 0</pose>')
        parts.append(f'        <geometry><cylinder><radius>{mrx * 0.72:.2f}</radius><length>0.05</length></cylinder></geometry>')
        parts.append('        <material><ambient>0.18 0.34 0.44 0.86</ambient><diffuse>0.24 0.44 0.56 0.86</diffuse><specular>0.75 0.80 0.85 1</specular></material>')
        parts.append('      </visual>')

    palette = {
        "skyscraper": ("0.26 0.38 0.52 1", "0.34 0.50 0.68 1"),
        "highrise_damaged": ("0.44 0.40 0.38 1", "0.56 0.51 0.47 1"),
        "office": ("0.68 0.72 0.76 1", "0.82 0.85 0.88 1"),
        "residential": ("0.76 0.72 0.64 1", "0.88 0.84 0.76 1"),
        "lowrise": ("0.74 0.70 0.64 1", "0.88 0.84 0.77 1"),
        "tin_roof": ("0.76 0.74 0.70 1", "0.90 0.88 0.84 1"),
        "hospital": ("0.84 0.90 0.95 1", "0.95 0.98 1.00 1"),
        "damaged": ("0.50 0.45 0.41 1", "0.62 0.56 0.51 1"),
        "ruined": ("0.44 0.39 0.36 1", "0.56 0.50 0.46 1"),
        "collapsed": ("0.38 0.34 0.31 1", "0.48 0.43 0.39 1"),
    }

    for name, bx, by, sx, sy, sz, kind in URBAN_BUILDINGS:
        amb, diff = palette[kind]

        if kind == "skyscraper":
            # 3-Tier Stepped Modern High-Rise Tower + Floor Bands + Rooftop Spire
            pod_h = sz * 0.24
            mid_h = sz * 0.50
            top_h = sz * 0.26

            parts.append(f'      <visual name="{name}_podium">')
            parts.append(f'        <pose>{bx} {by} {pod_h/2:.2f} 0 0 0</pose>')
            parts.append(f'        <geometry><box><size>{sx:.2f} {sy:.2f} {pod_h:.2f}</size></box></geometry>')
            parts.append('        <material><ambient>0.34 0.38 0.44 1</ambient><diffuse>0.46 0.50 0.56 1</diffuse></material>')
            parts.append('      </visual>')

            parts.append(f'      <visual name="{name}_tower">')
            parts.append(f'        <pose>{bx} {by} {pod_h + mid_h/2:.2f} 0 0 0</pose>')
            parts.append(f'        <geometry><box><size>{sx*0.78:.2f} {sy*0.78:.2f} {mid_h:.2f}</size></box></geometry>')
            parts.append(f'        <material><ambient>{amb}</ambient><diffuse>{diff}</diffuse><specular>0.55 0.65 0.75 1</specular></material>')
            parts.append('      </visual>')

            parts.append(f'      <visual name="{name}_crown">')
            parts.append(f'        <pose>{bx} {by} {pod_h + mid_h + top_h/2:.2f} 0 0 0</pose>')
            parts.append(f'        <geometry><box><size>{sx*0.58:.2f} {sy*0.58:.2f} {top_h:.2f}</size></box></geometry>')
            parts.append('        <material><ambient>0.32 0.46 0.62 1</ambient><diffuse>0.42 0.60 0.78 1</diffuse><specular>0.65 0.75 0.85 1</specular></material>')
            parts.append('      </visual>')

            # Architectural horizontal floor bands so stories are clearly visible in 3D
            n_bands = max(3, int(sz // 3.2))
            for b_i in range(1, n_bands):
                bz = (sz * 0.94) * (b_i / n_bands)
                scale_xy = 1.02 if bz <= pod_h else (0.80 if bz <= pod_h + mid_h else 0.60)
                parts.append(f'      <visual name="{name}_band_{b_i}">')
                parts.append(f'        <pose>{bx} {by} {bz:.2f} 0 0 0</pose>')
                parts.append(f'        <geometry><box><size>{sx*scale_xy:.2f} {sy*scale_xy:.2f} 0.18</size></box></geometry>')
                parts.append('        <material><ambient>0.72 0.78 0.84 1</ambient><diffuse>0.86 0.90 0.95 1</diffuse></material>')
                parts.append('      </visual>')

            # Rooftop Penthouse & Antenna Mast
            parts.append(f'      <visual name="{name}_penthouse">')
            parts.append(f'        <pose>{bx} {by} {sz + 0.55:.2f} 0 0 0</pose>')
            parts.append(f'        <geometry><box><size>{sx*0.30:.2f} {sy*0.30:.2f} 1.1</size></box></geometry>')
            parts.append('        <material><ambient>0.48 0.52 0.56 1</ambient><diffuse>0.62 0.66 0.70 1</diffuse></material>')
            parts.append('      </visual>')
            parts.append(f'      <visual name="{name}_spire">')
            parts.append(f'        <pose>{bx} {by} {sz + 2.2:.2f} 0 0 0</pose>')
            parts.append('        <geometry><cylinder><radius>0.09</radius><length>2.4</length></cylinder></geometry>')
            parts.append('        <material><ambient>0.75 0.78 0.82 1</ambient><diffuse>0.90 0.92 0.95 1</diffuse></material>')
            parts.append('      </visual>')

        elif kind == "highrise_damaged":
            # Tall earthquake-damaged tower with tilted fractured upper stories
            low_h = sz * 0.64
            up_h = sz * 0.36
            parts.append(f'      <visual name="{name}_base_tower">')
            parts.append(f'        <pose>{bx} {by} {low_h/2:.2f} 0.03 -0.02 0</pose>')
            parts.append(f'        <geometry><box><size>{sx:.2f} {sy:.2f} {low_h:.2f}</size></box></geometry>')
            parts.append(f'        <material><ambient>{amb}</ambient><diffuse>{diff}</diffuse></material>')
            parts.append('      </visual>')

            parts.append(f'      <visual name="{name}_tilted_upper">')
            parts.append(f'        <pose>{bx + sx*0.08:.2f} {by - sy*0.06:.2f} {low_h + up_h*0.44:.2f} 0.14 -0.11 0.08</pose>')
            parts.append(f'        <geometry><box><size>{sx*0.76:.2f} {sy*0.76:.2f} {up_h:.2f}</size></box></geometry>')
            parts.append('        <material><ambient>0.38 0.34 0.31 1</ambient><diffuse>0.48 0.43 0.39 1</diffuse></material>')
            parts.append('      </visual>')

            for b_i in range(1, 4):
                bz = low_h * (b_i / 4.0)
                parts.append(f'      <visual name="{name}_floor_{b_i}">')
                parts.append(f'        <pose>{bx} {by} {bz:.2f} 0.03 -0.02 0</pose>')
                parts.append(f'        <geometry><box><size>{sx*1.02:.2f} {sy*1.02:.2f} 0.16</size></box></geometry>')
                parts.append('        <material><ambient>0.30 0.28 0.26 1</ambient><diffuse>0.38 0.35 0.33 1</diffuse></material>')
                parts.append('      </visual>')

        elif kind == "tin_roof":
            # 1-2 story low-rise house with corrugated blue metal pitched roof
            wall_h = sz * 0.74
            roof_h = sz * 0.26
            parts.append(f'      <visual name="{name}_walls">')
            parts.append(f'        <pose>{bx} {by} {wall_h/2:.2f} 0 0 0</pose>')
            parts.append(f'        <geometry><box><size>{sx:.2f} {sy:.2f} {wall_h:.2f}</size></box></geometry>')
            parts.append(f'        <material><ambient>{amb}</ambient><diffuse>{diff}</diffuse></material>')
            parts.append('      </visual>')
            parts.append(f'      <visual name="{name}_roof_l">')
            parts.append(f'        <pose>{bx} {by + sy*0.24:.2f} {wall_h + roof_h*0.38:.2f} -0.26 0 0</pose>')
            parts.append(f'        <geometry><box><size>{sx*1.06:.2f} {sy*0.58:.2f} 0.22</size></box></geometry>')
            parts.append('        <material><ambient>0.18 0.38 0.58 1</ambient><diffuse>0.26 0.50 0.74 1</diffuse><specular>0.45 0.50 0.55 1</specular></material>')
            parts.append('      </visual>')
            parts.append(f'      <visual name="{name}_roof_r">')
            parts.append(f'        <pose>{bx} {by - sy*0.24:.2f} {wall_h + roof_h*0.38:.2f} 0.26 0 0</pose>')
            parts.append(f'        <geometry><box><size>{sx*1.06:.2f} {sy*0.58:.2f} 0.22</size></box></geometry>')
            parts.append('        <material><ambient>0.18 0.38 0.58 1</ambient><diffuse>0.26 0.50 0.74 1</diffuse><specular>0.45 0.50 0.55 1</specular></material>')
            parts.append('      </visual>')

        elif kind == "lowrise":
            # Cozy 1-2 story low-rise house/shop with terracotta pitched roof cap
            wall_h = sz * 0.76
            roof_h = sz * 0.28
            parts.append(f'      <visual name="{name}_walls">')
            parts.append(f'        <pose>{bx} {by} {wall_h/2:.2f} 0 0 0</pose>')
            parts.append(f'        <geometry><box><size>{sx:.2f} {sy:.2f} {wall_h:.2f}</size></box></geometry>')
            parts.append(f'        <material><ambient>{amb}</ambient><diffuse>{diff}</diffuse></material>')
            parts.append('      </visual>')
            parts.append(f'      <visual name="{name}_roof">')
            parts.append(f'        <pose>{bx} {by} {wall_h + roof_h*0.45:.2f} 0 0 0</pose>')
            parts.append(f'        <geometry><box><size>{sx*1.06:.2f} {sy*1.06:.2f} {roof_h:.2f}</size></box></geometry>')
            parts.append('        <material><ambient>0.58 0.32 0.22 1</ambient><diffuse>0.74 0.42 0.28 1</diffuse></material>')
            parts.append('      </visual>')

        elif kind == "collapsed":
            stump_h = sz * 0.42
            parts.append(f'      <visual name="{name}_stump">')
            parts.append(f'        <pose>{bx} {by} {stump_h/2:.2f} 0.08 -0.06 0.05</pose>')
            parts.append(f'        <geometry><box><size>{sx:.2f} {sy:.2f} {stump_h:.2f}</size></box></geometry>')
            parts.append(f'        <material><ambient>{amb}</ambient><diffuse>{diff}</diffuse></material>')
            parts.append('      </visual>')

            parts.append(f'      <visual name="{name}_fallen_slab_1">')
            parts.append(f'        <pose>{bx + sx*0.28:.2f} {by - sy*0.18:.2f} {stump_h*0.82:.2f} 0.42 0.35 0.22</pose>')
            parts.append(f'        <geometry><box><size>{sx*0.85:.2f} {sy*0.78:.2f} 0.42</size></box></geometry>')
            parts.append('        <material><ambient>0.50 0.47 0.44 1</ambient><diffuse>0.62 0.58 0.54 1</diffuse></material>')
            parts.append('      </visual>')

            parts.append(f'      <visual name="{name}_fallen_slab_2">')
            parts.append(f'        <pose>{bx - sx*0.22:.2f} {by + sy*0.20:.2f} {stump_h*1.05:.2f} -0.36 0.28 -0.30</pose>')
            parts.append(f'        <geometry><box><size>{sx*0.72:.2f} {sy*0.68:.2f} 0.38</size></box></geometry>')
            parts.append('        <material><ambient>0.44 0.41 0.38 1</ambient><diffuse>0.56 0.52 0.48 1</diffuse></material>')
            parts.append('      </visual>')

            for c_idx, (ox, oy) in enumerate([(-0.35, -0.35), (0.35, 0.35), (-0.35, 0.35)], start=1):
                parts.append(f'      <visual name="{name}_pillar_{c_idx}">')
                parts.append(f'        <pose>{bx + ox*sx:.2f} {by + oy*sy:.2f} {stump_h + 0.9:.2f} 0.12 -0.08 0</pose>')
                parts.append('        <geometry><cylinder><radius>0.22</radius><length>2.4</length></cylinder></geometry>')
                parts.append('        <material><ambient>0.52 0.50 0.48 1</ambient><diffuse>0.64 0.62 0.59 1</diffuse></material>')
                parts.append('      </visual>')

        elif kind == "ruined":
            low_h = sz * 0.58
            top_h = sz * 0.42
            parts.append(f'      <visual name="{name}_lower">')
            parts.append(f'        <pose>{bx} {by} {low_h/2:.2f} 0.03 -0.02 0</pose>')
            parts.append(f'        <geometry><box><size>{sx:.2f} {sy:.2f} {low_h:.2f}</size></box></geometry>')
            parts.append(f'        <material><ambient>{amb}</ambient><diffuse>{diff}</diffuse></material>')
            parts.append('      </visual>')

            parts.append(f'      <visual name="{name}_sheared_top">')
            parts.append(f'        <pose>{bx - sx*0.14:.2f} {by + sy*0.10:.2f} {low_h + top_h*0.42:.2f} 0.18 -0.15 0.12</pose>')
            parts.append(f'        <geometry><box><size>{sx*0.68:.2f} {sy*0.74:.2f} {top_h:.2f}</size></box></geometry>')
            parts.append('        <material><ambient>0.38 0.34 0.31 1</ambient><diffuse>0.48 0.43 0.39 1</diffuse></material>')
            parts.append('      </visual>')

            parts.append(f'      <visual name="{name}_cavity">')
            parts.append(f'        <pose>{bx + sx*0.32:.2f} {by - sy*0.32:.2f} {low_h*0.68:.2f} 0.1 0.1 0.2</pose>')
            parts.append(f'        <geometry><box><size>{sx*0.42:.2f} {sy*0.42:.2f} {low_h*0.55:.2f}</size></box></geometry>')
            parts.append('        <material><ambient>0.14 0.13 0.13 1</ambient><diffuse>0.18 0.16 0.16 1</diffuse></diffuse></material>'.replace("</diffuse></diffuse>", "</diffuse>"))
            parts.append('      </visual>')

        else:
            roll = 0.05 if kind == "damaged" else 0.0
            pitch = -0.04 if kind == "damaged" else 0.0
            parts.append(f'      <visual name="{name}_body">')
            parts.append(f'        <pose>{bx} {by} {sz/2.0:.2f} {roll} {pitch} 0</pose>')
            parts.append(f'        <geometry><box><size>{sx} {sy} {sz}</size></box></geometry>')
            parts.append(f'        <material><ambient>{amb}</ambient><diffuse>{diff}</diffuse></material>')
            parts.append('      </visual>')
            if sz >= 8.0:
                for b_i in range(1, int(sz // 3.0) + 1):
                    bz = b_i * 2.8
                    if bz < sz - 0.5:
                        parts.append(f'      <visual name="{name}_fband_{b_i}">')
                        parts.append(f'        <pose>{bx} {by} {bz:.2f} {roll} {pitch} 0</pose>')
                        parts.append(f'        <geometry><box><size>{sx*1.02:.2f} {sy*1.02:.2f} 0.14</size></box></geometry>')
                        parts.append('        <material><ambient>0.55 0.58 0.62 1</ambient><diffuse>0.70 0.74 0.78 1</diffuse></material>')
                        parts.append('      </visual>')

        if kind == "hospital":
            parts.append(f'      <visual name="{name}_cross_1">')
            parts.append(f'        <pose>{bx} {by} {sz + 0.08:.2f} 0 0 0</pose>')
            parts.append('        <geometry><box><size>4.2 1.2 0.14</size></box></geometry>')
            parts.append('        <material><ambient>0.85 0.12 0.12 1</ambient><diffuse>0.95 0.16 0.16 1</diffuse><emissive>0.5 0.05 0.05 1</emissive></material>')
            parts.append('      </visual>')
            parts.append(f'      <visual name="{name}_cross_2">')
            parts.append(f'        <pose>{bx} {by} {sz + 0.08:.2f} 0 0 0</pose>')
            parts.append('        <geometry><box><size>1.2 4.2 0.14</size></box></geometry>')
            parts.append('        <material><ambient>0.85 0.12 0.12 1</ambient><diffuse>0.95 0.16 0.16 1</diffuse><emissive>0.5 0.05 0.05 1</emissive></material>')
            parts.append('      </visual>')

        if kind in ("collapsed", "ruined", "damaged", "highrise_damaged"):
            n_chunks = 5 if kind in ("collapsed", "ruined", "highrise_damaged") else 3
            for r_i in range(n_chunks):
                ang = (2.0 * math.pi * r_i) / n_chunks + float(rng.uniform(-0.3, 0.3))
                dist_x = sx * 0.56 + float(rng.uniform(0.5, 2.4))
                dist_y = sy * 0.56 + float(rng.uniform(0.5, 2.4))
                rx = bx + math.cos(ang) * dist_x
                ry = by + math.sin(ang) * dist_y
                csx = float(rng.uniform(1.3, 2.9))
                csy = float(rng.uniform(1.0, 2.3))
                csz = float(rng.uniform(0.55, 1.45))
                rr = float(rng.uniform(-0.45, 0.45))
                rp = float(rng.uniform(-0.45, 0.45))
                ryaw = float(rng.uniform(0.0, 3.14))
                parts.append(f'      <visual name="{name}_rubble_{r_i}">')
                parts.append(f'        <pose>{rx:.2f} {ry:.2f} {csz*0.42:.2f} {rr:.2f} {rp:.2f} {ryaw:.2f}</pose>')
                parts.append(f'        <geometry><box><size>{csx:.2f} {csy:.2f} {csz:.2f}</size></box></geometry>')
                parts.append('        <material><ambient>0.40 0.37 0.34 1</ambient><diffuse>0.52 0.48 0.44 1</diffuse></material>')
                parts.append('      </visual>')

    # Fire & Smoke Plumes
    for idx, (fx, fy, fz) in enumerate(FIRE_HOTSPOTS, start=1):
        parts.append(f'      <visual name="fire_core_{idx}">')
        parts.append(f'        <pose>{fx} {fy} {fz:.2f} 0 0 0</pose>')
        parts.append('        <geometry><sphere><radius>1.55</radius></sphere></geometry>')
        parts.append('        <material><ambient>0.98 0.36 0.05 1</ambient><diffuse>1.0 0.45 0.08 1</diffuse><emissive>0.95 0.35 0.04 1</emissive></material>')
        parts.append('      </visual>')
        parts.append(f'      <visual name="smoke_low_{idx}">')
        parts.append(f'        <pose>{fx + 0.5:.2f} {fy + 0.4:.2f} {fz + 1.8:.2f} 0 0 0</pose>')
        parts.append('        <geometry><sphere><radius>1.95</radius></sphere></geometry>')
        parts.append('        <material><ambient>0.20 0.20 0.22 0.80</ambient><diffuse>0.26 0.26 0.28 0.80</diffuse></material>')
        parts.append('      </visual>')
        parts.append(f'      <visual name="smoke_high_{idx}">')
        parts.append(f'        <pose>{fx + 1.2:.2f} {fy + 0.9:.2f} {fz + 3.4:.2f} 0 0 0</pose>')
        parts.append('        <geometry><sphere><radius>2.45</radius></sphere></geometry>')
        parts.append('        <material><ambient>0.26 0.26 0.29 0.65</ambient><diffuse>0.32 0.32 0.35 0.65</diffuse></material>')
        parts.append('      </visual>')

    # Rescue Vehicles
    for vname, vx, vy, vyaw, vtype in RESCUE_VEHICLES:
        if vtype == "firetruck":
            parts.append(f'      <visual name="{vname}_chassis">')
            parts.append(f'        <pose>{vx} {vy} 0.95 0 0 {vyaw}</pose>')
            parts.append('        <geometry><box><size>5.2 2.1 1.7</size></box></geometry>')
            parts.append('        <material><ambient>0.82 0.10 0.10 1</ambient><diffuse>0.94 0.14 0.14 1</diffuse></material>')
            parts.append('      </visual>')
            parts.append(f'      <visual name="{vname}_ladder">')
            parts.append(f'        <pose>{vx} {vy} 1.95 0 0 {vyaw}</pose>')
            parts.append('        <geometry><box><size>4.6 0.7 0.25</size></box></geometry>')
            parts.append('        <material><ambient>0.85 0.88 0.90 1</ambient><diffuse>0.95 0.97 0.99 1</diffuse></material>')
            parts.append('      </visual>')
        else:
            parts.append(f'      <visual name="{vname}_chassis">')
            parts.append(f'        <pose>{vx} {vy} 0.85 0 0 {vyaw}</pose>')
            parts.append('        <geometry><box><size>4.2 1.9 1.55</size></box></geometry>')
            parts.append('        <material><ambient>0.90 0.92 0.95 1</ambient><diffuse>0.98 0.99 1.0 1</diffuse></material>')
            parts.append('      </visual>')
            parts.append(f'      <visual name="{vname}_stripe">')
            parts.append(f'        <pose>{vx} {vy} 1.70 0 0 {vyaw}</pose>')
            parts.append('        <geometry><box><size>1.4 0.6 0.18</size></box></geometry>')
            parts.append('        <material><ambient>0.90 0.12 0.12 1</ambient><diffuse>1.0 0.15 0.15 1</diffuse><emissive>0.8 0.1 0.1 1</emissive></material>')
            parts.append('      </visual>')

    # Standing Trees
    for tidx, (tx, ty, tkind) in enumerate(STANDING_TREES, start=1):
        parts.append(f'      <visual name="st_tree_{tidx:02d}_trunk">')
        parts.append(f'        <pose>{tx} {ty} 1.25 0 0 0</pose>')
        parts.append('        <geometry><cylinder><radius>0.26</radius><length>2.5</length></cylinder></geometry>')
        parts.append('        <material><ambient>0.30 0.19 0.10 1</ambient><diffuse>0.40 0.25 0.13 1</diffuse></material>')
        parts.append('      </visual>')

        if tkind == "pine":
            parts.append(f'      <visual name="st_tree_{tidx:02d}_p1">')
            parts.append(f'        <pose>{tx} {ty} 2.6 0 0 0</pose>')
            parts.append('        <geometry><cylinder><radius>1.85</radius><length>1.5</length></cylinder></geometry>')
            parts.append('        <material><ambient>0.10 0.34 0.14 1</ambient><diffuse>0.15 0.45 0.18 1</diffuse></material>')
            parts.append('      </visual>')
            parts.append(f'      <visual name="st_tree_{tidx:02d}_p2">')
            parts.append(f'        <pose>{tx} {ty} 3.9 0 0 0</pose>')
            parts.append('        <geometry><cylinder><radius>1.25</radius><length>1.4</length></cylinder></geometry>')
            parts.append('        <material><ambient>0.14 0.40 0.16 1</ambient><diffuse>0.18 0.52 0.22 1</diffuse></material>')
            parts.append('      </visual>')
        elif tkind == "scorched":
            parts.append(f'      <visual name="st_tree_{tidx:02d}_branch">')
            parts.append(f'        <pose>{tx + 0.3:.2f} {ty} 2.8 0.25 0.35 0</pose>')
            parts.append('        <geometry><cylinder><radius>0.15</radius><length>1.8</length></cylinder></geometry>')
            parts.append('        <material><ambient>0.26 0.18 0.12 1</ambient><diffuse>0.34 0.24 0.16 1</diffuse></material>')
            parts.append('      </visual>')
            parts.append(f'      <visual name="st_tree_{tidx:02d}_crown">')
            parts.append(f'        <pose>{tx + 0.4:.2f} {ty} 3.3 0 0 0</pose>')
            parts.append('        <geometry><sphere><radius>1.45</radius></sphere></geometry>')
            parts.append('        <material><ambient>0.38 0.34 0.16 1</ambient><diffuse>0.48 0.42 0.20 1</diffuse></material>')
            parts.append('      </visual>')
        else:
            parts.append(f'      <visual name="st_tree_{tidx:02d}_crown1">')
            parts.append(f'        <pose>{tx} {ty} 3.4 0 0 0</pose>')
            parts.append('        <geometry><sphere><radius>2.05</radius></sphere></geometry>')
            parts.append('        <material><ambient>0.13 0.42 0.15 1</ambient><diffuse>0.18 0.55 0.20 1</diffuse></material>')
            parts.append('      </visual>')
            parts.append(f'      <visual name="st_tree_{tidx:02d}_crown2">')
            parts.append(f'        <pose>{tx + 0.5:.2f} {ty + 0.4:.2f} 4.4 0 0 0</pose>')
            parts.append('        <geometry><sphere><radius>1.45</radius></sphere></geometry>')
            parts.append('        <material><ambient>0.16 0.48 0.18 1</ambient><diffuse>0.22 0.62 0.24 1</diffuse></material>')
            parts.append('      </visual>')

    # Fallen Trees
    for fidx, (fx, fy, fyaw, fstyle) in enumerate(FALLEN_TREES, start=1):
        cx_mid = fx + 2.3 * math.cos(fyaw)
        cy_mid = fy + 2.3 * math.sin(fyaw)
        cx_top = fx + 4.8 * math.cos(fyaw)
        cy_top = fy + 4.8 * math.sin(fyaw)

        if fstyle == "uprooted":
            parts.append(f'      <visual name="fall_tree_{fidx:02d}_roots">')
            parts.append(f'        <pose>{fx:.2f} {fy:.2f} 0.65 0 0 {fyaw:.2f}</pose>')
            parts.append('        <geometry><sphere><radius>0.85</radius></sphere></geometry>')
            parts.append('        <material><ambient>0.30 0.22 0.14 1</ambient><diffuse>0.38 0.28 0.18 1</diffuse></material>')
            parts.append('      </visual>')
        else:
            parts.append(f'      <visual name="fall_tree_{fidx:02d}_stump">')
            parts.append(f'        <pose>{fx:.2f} {fy:.2f} 0.65 0.12 -0.08 0</pose>')
            parts.append('        <geometry><cylinder><radius>0.28</radius><length>1.3</length></cylinder></geometry>')
            parts.append('        <material><ambient>0.32 0.20 0.11 1</ambient><diffuse>0.42 0.27 0.14 1</diffuse></material>')
            parts.append('      </visual>')

        parts.append(f'      <visual name="fall_tree_{fidx:02d}_trunk">')
        parts.append(f'        <pose>{cx_mid:.2f} {cy_mid:.2f} 0.42 0 1.48 {fyaw:.2f}</pose>')
        parts.append('        <geometry><cylinder><radius>0.25</radius><length>4.6</length></cylinder></geometry>')
        parts.append('        <material><ambient>0.30 0.19 0.10 1</ambient><diffuse>0.40 0.25 0.13 1</diffuse></material>')
        parts.append('      </visual>')

        parts.append(f'      <visual name="fall_tree_{fidx:02d}_canopy">')
        parts.append(f'        <pose>{cx_top:.2f} {cy_top:.2f} 1.05 0 0 0</pose>')
        parts.append('        <geometry><sphere><radius>1.65</radius></sphere></geometry>')
        parts.append('        <material><ambient>0.16 0.38 0.14 1</ambient><diffuse>0.22 0.48 0.18 1</diffuse></material>')
        parts.append('      </visual>')

    # Tilted Utility Poles
    for pidx, (px, py, proll, ppitch) in enumerate(TILTED_POLES, start=1):
        parts.append(f'      <visual name="tilted_pole_{pidx:02d}">')
        parts.append(f'        <pose>{px:.2f} {py:.2f} 2.6 {proll:.2f} {ppitch:.2f} 0</pose>')
        parts.append('        <geometry><cylinder><radius>0.12</radius><length>5.6</length></cylinder></geometry>')
        parts.append('        <material><ambient>0.36 0.36 0.38 1</ambient><diffuse>0.48 0.48 0.52 1</diffuse></material>')
        parts.append('      </visual>')

    parts.extend([
        '    </link>',
        '  </model>',
        '</sdf>',
    ])
    sdf_path = os.path.join(VALLEY_DIR, "model.sdf")
    with open(sdf_path, "w", encoding="utf-8") as f:
        f.write("\n".join(parts) + "\n")
    print(f"[MapGen] Saved Multi-Height Urban City 3D SDF -> {sdf_path}")


if __name__ == "__main__":
    generate_disaster_aerial_texture(2048)
    generate_disaster_valley_sdf()
