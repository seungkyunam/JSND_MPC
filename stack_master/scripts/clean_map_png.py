#!/usr/bin/env python3
"""
clean_map_png.py — turn a raw cartographer map PNG into the clean binary track
image that gb_optimizer's global_planner_node (raceline_generator.launch.xml)
expects.

WHY
  global_planner_node (create_map:=false) reads <map>.png as plain grayscale and
  feeds it straight into a 9x9 opening + skeletonize. It never thresholds, so
  every non-zero pixel counts as "track": the grey unknown area (128) and the
  light-grey laser streaks leaking out of the track all become drivable, and
  the skeleton / watershed track bounds come out wrong.

WHAT IT DOES (all in pixel space; size, resolution and origin are unchanged,
so <map>.yaml and the .pbstream stay aligned)
  1. free = pixel > free_thresh (map_server semantics: p_occ < 0.196 -> >205)
  2. small closing to bridge single-pixel speckle gaps in the walls' interior
  2b. wall barrier: pixels darker than --wall-thresh (dilated by --wall-dilate)
      are removed again AFTER the closing, so free space can never leak through
      a wall into the laser fans outside the track (11_30_1 bug)
  3. keep only the largest 4-connected free region (drops beam streaks / blobs),
     then give back the barrier dilation margin up to the real wall
  4. fill holes smaller than --min-hole (m^2); keeps the infield island
  5. smooth the outline (blur + re-threshold) and open away thin spurs
  6. verify topology: the track must be ONE region with exactly ONE hole
     (a ring), and run the planner's own opening+skeleton check
  Output: white (255) = track, black (0) = everything else.

The original is backed up once as <map>_raw.png (never overwritten), and every
run re-reads from that backup, so you can re-run with different options.

USAGE
  python3 clean_map_png.py 11_16_3                 # map name under stack_master/maps
  python3 clean_map_png.py 11_16_3 --preview       # also write <map>_clean_preview.png
  python3 clean_map_png.py /path/to/map_dir/name   # explicit path (no extension)
  options: --free-thresh 205 --min-hole 0.5 --smooth 2 --close 1 --dry-run
           --wall-thresh 185 --wall-dilate 1   (--wall-thresh 0 = old leaky behaviour)
"""
import argparse
import os
import shutil
import sys

import cv2
import numpy as np

MAPS_DIR = os.path.abspath(os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'maps'))


def resolve(name):
    if os.sep in name:
        base = os.path.abspath(name)
    else:
        base = os.path.join(MAPS_DIR, name, name)
    for ext in ('.png', '.yaml'):
        if ext and base.endswith(ext):
            base = base[:-len(ext)]
    return base


def read_resolution(yaml_path):
    try:
        with open(yaml_path) as f:
            for line in f:
                if line.strip().startswith('resolution'):
                    return float(line.split(':', 1)[1])
    except OSError:
        pass
    return 0.05


def largest_component(mask, connectivity=8):
    n, lab, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=connectivity)
    if n <= 1:
        return mask
    idx = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    return np.where(lab == idx, 255, 0).astype(np.uint8)


def fill_small_holes(mask, min_hole_px):
    """Fill every hole (non-track region not touching the border) smaller than min_hole_px."""
    inv = cv2.bitwise_not(mask)
    n, lab, stats, _ = cv2.connectedComponentsWithStats(inv, connectivity=4)
    h, w = mask.shape
    out = mask.copy()
    holes = []
    for i in range(1, n):
        x, y, bw, bh, area = stats[i]
        touches_border = x == 0 or y == 0 or x + bw >= w or y + bh >= h
        if touches_border:
            continue
        if area < min_hole_px:
            out[lab == i] = 255
        else:
            holes.append(area)
    return out, holes


def count_holes(mask):
    inv = cv2.bitwise_not(mask)
    n, lab, stats, _ = cv2.connectedComponentsWithStats(inv, connectivity=4)
    h, w = mask.shape
    holes = []
    for i in range(1, n):
        x, y, bw, bh, area = stats[i]
        if not (x == 0 or y == 0 or x + bw >= w or y + bh >= h):
            holes.append(int(area))
    return holes


def planner_check(clean):
    """Replicate global_planner_node: flip, 9x9 opening, skeletonize, closed contours."""
    try:
        from skimage.morphology import skeletonize
    except ImportError:
        return None, 'scikit-image not available, skipped planner check'
    bw = cv2.flip(clean, 0)
    opening = cv2.morphologyEx(bw, cv2.MORPH_OPEN, np.ones((9, 9), np.uint8), iterations=1)
    sk = skeletonize(opening > 0, method='lee').astype(np.uint8) * 255
    contours, hier = cv2.findContours(sk, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_NONE)
    closed = 0
    if hier is not None:
        for i in range(len(contours)):
            if not (hier[0][i][2] < 0 and hier[0][i][3] < 0):
                closed += 1
    return closed, f'{closed} closed skeleton contour(s) after the planner\'s 9x9 opening'


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('map', help='map name (folder under stack_master/maps) or path without extension')
    ap.add_argument('--free-thresh', type=int, default=205, help='pixel > this is free (default 205)')
    ap.add_argument('--close', type=int, default=1, help='closing radius px before component pick (0=off)')
    ap.add_argument('--min-hole', type=float, default=0.5, help='fill holes smaller than this many m^2')
    ap.add_argument('--smooth', type=int, default=2, help='outline smoothing radius px (0=off)')
    ap.add_argument('--wall-thresh', type=int, default=185,
                    help='pixel < this is wall and is never crossed (0=off, old behaviour)')
    ap.add_argument('--wall-dilate', type=int, default=1, help='wall barrier dilation radius px')
    ap.add_argument('--preview', action='store_true', help='write <map>_clean_preview.png (raw | clean)')
    ap.add_argument('--dry-run', action='store_true', help='do not overwrite <map>.png')
    a = ap.parse_args()

    base = resolve(a.map)
    png, raw, yaml = base + '.png', base + '_raw.png', base + '.yaml'
    if not os.path.exists(raw):
        if not os.path.exists(png):
            sys.exit(f'not found: {png}')
        if not a.dry_run:
            shutil.copy2(png, raw)
            print(f'backup  : {raw}')
    src = raw if os.path.exists(raw) else png
    img = cv2.imread(src, cv2.IMREAD_GRAYSCALE)
    if img is None:
        sys.exit(f'cannot read {src}')
    res = read_resolution(yaml)
    print(f'input   : {src}  {img.shape[1]}x{img.shape[0]} px @ {res} m/px')

    free = np.where(img > a.free_thresh, 255, 0).astype(np.uint8)
    if a.close > 0:
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * a.close + 1,) * 2)
        free = cv2.morphologyEx(free, cv2.MORPH_CLOSE, k)
    if a.wall_thresh > 0:
        wall = np.where(img < a.wall_thresh, 255, 0).astype(np.uint8)
        not_wall = cv2.bitwise_not(wall)
        if a.wall_dilate > 0:
            kw = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * a.wall_dilate + 1,) * 2)
            wall = cv2.dilate(wall, kw)
        free = cv2.bitwise_and(free, cv2.bitwise_not(wall))
        track = largest_component(free, connectivity=4)
        if a.wall_dilate > 0:
            # give back the barrier margin, but never onto the wall itself
            track = cv2.bitwise_and(cv2.dilate(track, kw), not_wall)
    else:
        track = largest_component(free)
    track, _ = fill_small_holes(track, a.min_hole / (res * res))

    if a.smooth > 0:
        k = 2 * a.smooth + 1
        track = np.where(cv2.GaussianBlur(track, (k * 2 + 1,) * 2, 0) > 127, 255, 0).astype(np.uint8)
        ko = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))
        track = cv2.morphologyEx(track, cv2.MORPH_OPEN, ko)
        track = largest_component(track, connectivity=4 if a.wall_thresh > 0 else 8)
        track, _ = fill_small_holes(track, a.min_hole / (res * res))

    holes = count_holes(track)
    area_m2 = np.count_nonzero(track) * res * res
    print(f'track   : {area_m2:.1f} m^2, {len(holes)} hole(s) '
          f'{[round(h * res * res, 2) for h in holes]} m^2')

    # Narrowest corridor = 2 x max inscribed distance along the skeleton's minimum.
    dist = cv2.distanceTransform(track, cv2.DIST_L2, 5)
    ok = True
    if len(holes) != 1:
        ok = False
        print('WARN    : track should be a ring with exactly 1 hole (the infield). '
              'Got %d -> try --min-hole / --close, or touch up the PNG by hand.' % len(holes))
    closed, msg = planner_check(track)
    print(f'planner : {msg}')
    if closed is not None and closed == 0:
        ok = False
        print('WARN    : no closed centerline -> track is too narrow for the 9x9 opening or not a loop.')
    if dist.max() * 2 * res < 9 * res:
        print('WARN    : corridor narrower than the planner\'s 9x9 opening.')

    if a.preview:
        prev = np.hstack([img, np.full((img.shape[0], 4), 0, np.uint8), track])
        pp = base + '_clean_preview.png'
        cv2.imwrite(pp, prev)
        print(f'preview : {pp}')

    if a.dry_run:
        print('dry-run : <map>.png not modified')
    else:
        cv2.imwrite(png, track)
        print(f'written : {png}')
    print('result  : ' + ('OK' if ok else 'CHECK WARNINGS'))
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
