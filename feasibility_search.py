#!/usr/bin/env python3
"""Offline geometric feasibility search for the four-place loop.

Question (frank, 2026-12-31): can the car run the loop
door -> sofa_side -> wall_side -> long_table_side -> door forward-only
(no reversing, 24 cm minimum arc radius, 28 cm car radius)?

This is NOT the policy and uses ground-truth geometry on purpose: it
asks whether any forward-only path exists at all, before blaming the
policy. A* over (x, y, heading, stage) with forward arc primitives
(curvature -1/24..1/24 per cm, 4 cm primitives), centre clearance
>= margin everywhere (checked every 2 cm). State discretisation:
3 cm cells, 7.5 deg heading bins. "No path" therefore means: no path
in this discretisation, which is fine enough that a real path with
>= ~1 cm clearance slack would be found; it is strong evidence, not a
formal proof.

Findings (2026-12-31, see ITERATION_LOG.md):
- Joint loop at margin 28.05: no path. Same at 26 and 24; a path
  appears only at margin 20 (effective car radius ~20 cm).
- sofa_side is a dead-end pocket (sofa west, round table east, north
  wall) open only to the south. Arriving there heading north/east,
  no forward arc sequence exits: a heading reversal needs a 48 cm
  U-turn diameter, the feasible centre channel is 37 cm wide
  (x 174..211). Departure only works if already heading >= ~60 deg
  (south-east/south), a heading that cannot be reached inside the
  pocket forward-only.
- Reversing straight out to y>=145 (about 82 cm) then driving
  forward does work -- that is frank's "reverse out, then arc" idea,
  quantified. It is NOT implemented in the policy; the no-reverse
  rule stands until frank changes it.

Run: python3 feasibility_search.py   (a few minutes; exhaustive
searches are the slow part)
"""
import heapq
import math

FURN = [(138, 272, 317, 350), (251, 222, 317, 272),
        (0, 0, 146, 104), (239, 0, 317, 83)]


def clear(x, y):
    m = min(x, 317 - x, y, 350 - y)
    for x0, y0, x1, y1 in FURN:
        dx = max(x0 - x, 0, x - x1)
        dy = max(y0 - y, 0, y - y1)
        d = math.hypot(dx, dy) if dx > 0 or dy > 0 else -min(
            x - x0, x1 - x, y - y0, y1 - y)
        m = min(m, d)
    return m


def search(start, goals, margin=28.05, arclen=4.0, cell=3.0,
           phibin=math.pi / 24):
    """start=(x,y,phi rad); goals=[(x,y,tol), ...] visited in order.
    Returns (path_cost, nodes, stage_transitions, min_clearance) or
    (None, nodes, None, None) if the discretised space is exhausted."""
    sx, sy, sphi = start

    def heur(x, y, st):
        if st >= len(goals):
            return 0
        d = math.hypot(goals[st][0] - x, goals[st][1] - y)
        for i in range(st, len(goals) - 1):
            d += math.hypot(goals[i + 1][0] - goals[i][0],
                            goals[i + 1][1] - goals[i][1])
        return d

    nodes = [(0, sx, sy, sphi, 0, -1)]
    openh = [(heur(sx, sy, 0), 0, 0)]
    best = {}
    curvs = [k / 24 for k in (-1, -0.75, -0.5, -0.25, 0,
                              0.25, 0.5, 0.75, 1)]
    while openh:
        _f, g, idx = heapq.heappop(openh)
        _g, x, y, phi, st, _par = nodes[idx]
        if st >= len(goals):
            path, i = [], idx
            while i >= 0:
                path.append(nodes[i])
                i = nodes[i][5]
            path.reverse()
            trans, prev, minc = [], -1, 999
            for nd in path:
                minc = min(minc, clear(nd[1], nd[2]))
                if nd[4] != prev:
                    trans.append((nd[4], round(nd[1]), round(nd[2]),
                                  round(math.degrees(nd[3]))))
                    prev = nd[4]
            return round(g), len(nodes), trans, round(minc, 2)
        key = (round(x / cell), round(y / cell),
               round(phi / phibin) % 48, st)
        if best.get(key, 1e18) < g - 1:
            continue
        for k in curvs:
            nx, ny, nphi, ok = x, y, phi, True
            for _s in range(2):
                dphi = k * arclen / 2
                mid = nphi + dphi / 2
                nx += arclen / 2 * math.cos(mid)
                ny += arclen / 2 * math.sin(mid)
                nphi += dphi
                if clear(nx, ny) < margin:
                    ok = False
                    break
            if not ok:
                continue
            nst = st
            while nst < len(goals) and math.hypot(
                    goals[nst][0] - nx, goals[nst][1] - ny) <= goals[nst][2]:
                nst += 1
            ng = g + arclen + (1 if k != 0 else 0)
            nkey = (round(nx / cell), round(ny / cell),
                    round(nphi / phibin) % 48, nst)
            if best.get(nkey, 1e18) <= ng:
                continue
            best[nkey] = ng
            nodes.append((ng, nx, ny, nphi, nst, idx))
            heapq.heappush(openh, (ng + heur(nx, ny, nst), ng,
                                   len(nodes) - 1))
    return None, len(nodes), None, None


SOFA = (203, 63, 10)
WALL = (262, 136, 10)
LONG = (64, 306, 10)
DOOR = (32, 175, 10)

if __name__ == "__main__":
    print("joint loop margin28.05",
          search((32, 175, math.radians(-33)), [SOFA, WALL, LONG, DOOR]),
          flush=True)
    for deg in (90, 60, 45, 0, -90):
        print(f"sofa_side heading {deg} -> wall",
              search((203, 63, math.radians(deg)), [WALL]), flush=True)
    for y in (113, 130, 145):
        print(f"post-reverse (203,{y},north) -> wall",
              search((203, y, math.radians(-90)), [WALL]), flush=True)
    for margin in (24.05, 20.05):
        print(f"joint loop margin{margin}",
              search((32, 175, math.radians(-33)),
                     [SOFA, WALL, LONG, DOOR], margin=margin), flush=True)
