#!/usr/bin/env python3
"""
PaceNav Radar ETL (Milestone 1: Spain - Geofabrik OSM PBF + DGT INVIVE).
Uses C++ osmium-tool for all full-PBF passes so processing takes ~30s after download.
"""

from __future__ import annotations

import gzip
import hashlib
import heapq
import json
import math
import os
import re
import subprocess
import sys
import time
import xml.etree.ElementTree as ET
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

import osmium
import requests

START_TS = time.monotonic()

OUT_DIR = Path(os.environ.get("OUT_DIR", "out"))
WORK_DIR = Path(os.environ.get("WORK_DIR", "/tmp/pacenav-radars-work"))

GEOFABRIK_ES_URL = "https://download.geofabrik.de/europe/spain-latest.osm.pbf"
DGT_INVIVE_URLS = [
    "https://nap.dgt.es/datex2/dgt/PredefinedLocationsPublication/tramos_invive/content.xml",
    "http://infocar.dgt.es/datex2/dgt/PredefinedLocationsPublication/tramos_invive/content.xml",
]

HIGHWAY_FILTER = (
    "w/highway=motorway,motorway_link,trunk,trunk_link,"
    "primary,primary_link,secondary,secondary_link,"
    "tertiary,tertiary_link,unclassified,residential,living_street,service"
)
ROUTING_HIGHWAY_FILTER = (
    "w/highway=motorway,motorway_link,trunk,trunk_link,"
    "primary,primary_link,secondary,secondary_link,"
    "tertiary,tertiary_link,unclassified,residential"
)
ROUTING_LOCAL_HIGHWAYS = {"unclassified", "residential"}
ROUTING_LINK_HIGHWAYS = {"motorway_link", "trunk_link", "primary_link", "secondary_link", "tertiary_link"}
GRID_CELL_DEG = 0.05
NODE_GRID_CELL_DEG = 0.01
ROAD_CODE_RE = re.compile(r"\b([A-Z]{1,3})[\s-]?(\d{1,4})\b")

CARDINAL_BEARINGS: dict[str, int] = {
    "N": 0, "NNE": 22, "NE": 45, "ENE": 67,
    "E": 90, "ESE": 112, "SE": 135, "SSE": 157,
    "S": 180, "SSW": 202, "SW": 225, "WSW": 247,
    "W": 270, "WNW": 292, "NW": 315, "NNW": 337,
}

USER_AGENT = "PaceNav-RadarETL/1.0 (+https://nialva.com/pacenav)"


def log(msg: str) -> None:
    elapsed = time.monotonic() - START_TS
    print(f"[{elapsed:6.1f}s] {msg}", flush=True)


def run_cmd(cmd: list[str]) -> None:
    log(f"Running: {' '.join(cmd)}")
    subprocess.run(cmd, check=True)


def download_file(url: str, dest: Path, timeout: tuple[int, int] = (30, 300)) -> None:
    log(f"Downloading {url} ...")
    with requests.get(
        url,
        headers={"User-Agent": USER_AGENT},
        stream=True,
        timeout=timeout,
    ) as resp:
        resp.raise_for_status()
        total = int(resp.headers.get("Content-Length", "0"))
        downloaded = 0
        next_log_mb = 200
        with dest.open("wb") as f:
            for chunk in resp.iter_content(chunk_size=1024 * 1024):
                if chunk:
                    f.write(chunk)
                    downloaded += len(chunk)
                    if downloaded >= next_log_mb * 1024 * 1024:
                        pct = f" ({downloaded * 100 / total:.0f}%)" if total else ""
                        log(f"  ... {downloaded / (1024 * 1024):.0f} MB{pct}")
                        next_log_mb += 200
    log(f"Downloaded {dest.name} ({dest.stat().st_size / (1024 * 1024):.1f} MB)")


def haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    r = 6371000.0
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp = math.radians(lat2 - lat1)
    dl = math.radians(lon2 - lon1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * r * math.atan2(math.sqrt(a), math.sqrt(1 - a))


def initial_bearing(lat1: float, lon1: float, lat2: float, lon2: float) -> int:
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dl = math.radians(lon2 - lon1)
    y = math.sin(dl) * math.cos(p2)
    x = math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dl)
    deg = (math.degrees(math.atan2(y, x)) + 360.0) % 360.0
    return int(round(deg)) % 360


def polyline_length_m(coords: list[tuple[float, float]]) -> float:
    if len(coords) < 2:
        return 0.0
    return sum(haversine_m(a[0], a[1], b[0], b[1]) for a, b in zip(coords, coords[1:]))


def _point_segment_dist_m(
    p: tuple[float, float],
    a: tuple[float, float],
    b: tuple[float, float],
) -> float:
    lat_scale = 111_320.0
    lon_scale = 111_320.0 * max(1e-6, math.cos(math.radians(p[0])))
    ax = (a[1] - p[1]) * lon_scale
    ay = (a[0] - p[0]) * lat_scale
    bx = (b[1] - p[1]) * lon_scale
    by = (b[0] - p[0]) * lat_scale
    dx = bx - ax
    dy = by - ay
    len_sq = dx * dx + dy * dy
    if len_sq <= 1e-9:
        return math.hypot(ax, ay)
    t = max(0.0, min(1.0, (-ax * dx - ay * dy) / len_sq))
    return math.hypot(ax + t * dx, ay + t * dy)


def simplify_douglas_peucker(
    coords: list[tuple[float, float]],
    tolerance_m: float,
) -> list[tuple[float, float]]:
    n = len(coords)
    if n <= 2 or tolerance_m <= 0.0:
        return coords
    keep = [False] * n
    keep[0] = True
    keep[-1] = True
    stack = [(0, n - 1)]
    while stack:
        start, end = stack.pop()
        if end <= start + 1:
            continue
        max_dist = -1.0
        max_idx = -1
        a = coords[start]
        b = coords[end]
        for i in range(start + 1, end):
            d = _point_segment_dist_m(coords[i], a, b)
            if d > max_dist:
                max_dist = d
                max_idx = i
        if max_dist > tolerance_m and max_idx != -1:
            keep[max_idx] = True
            stack.append((start, max_idx))
            stack.append((max_idx, end))
    return [pt for pt, k in zip(coords, keep) if k]


def _encode_signed_value(val: int) -> str:
    v = ~(val << 1) if val < 0 else (val << 1)
    chars: list[str] = []
    while v >= 0x20:
        chars.append(chr((0x20 | (v & 0x1F)) + 63))
        v >>= 5
    chars.append(chr(v + 63))
    return "".join(chars)


def encode_polyline5(coords: list[tuple[float, float]]) -> str:
    last_lat = 0
    last_lon = 0
    out: list[str] = []
    prev_q: tuple[int, int] | None = None
    for lat, lon in coords:
        q_lat = int(round(lat * 1e5))
        q_lon = int(round(lon * 1e5))
        if prev_q == (q_lat, q_lon):
            continue
        prev_q = (q_lat, q_lon)
        out.append(_encode_signed_value(q_lat - last_lat))
        out.append(_encode_signed_value(q_lon - last_lon))
        last_lat = q_lat
        last_lon = q_lon
    return "".join(out)


def extract_road_codes(raw: str | None) -> frozenset[str]:
    if not raw:
        return frozenset()
    codes: set[str] = set()
    for m in ROAD_CODE_RE.finditer(raw.upper()):
        codes.add(f"{m.group(1)}{m.group(2)}")
    return frozenset(codes)


def normalize_way_ref(raw: str | None) -> str | None:
    if not raw:
        return None
    parts: list[str] = []
    seen: set[str] = set()
    for token in re.split(r"[;,/]+", raw):
        cleaned = token.strip()
        if not cleaned:
            continue
        key = cleaned.upper().replace(" ", "")
        if key not in seen:
            seen.add(key)
            parts.append(cleaned)
    return ";".join(parts) if parts else None


def extract_section_road(
    section_ways: list[int],
    ways: dict[int, tuple[list[int], dict[str, str]]],
) -> str | None:
    counts: dict[str, int] = {}
    labels: dict[str, str] = {}
    for wid in section_ways:
        w_data = ways.get(wid)
        if not w_data:
            continue
        _, w_tags = w_data
        ref = normalize_way_ref(w_tags.get("ref"))
        if not ref:
            continue
        for token in ref.split(";"):
            key = token.upper().replace(" ", "")
            counts[key] = counts.get(key, 0) + 1
            labels.setdefault(key, token)
    if not counts:
        return None
    ordered = sorted(counts.keys(), key=lambda k: (-counts[k], k))
    return ";".join(labels[k] for k in ordered)


def way_oneway_dir(tags: dict[str, str] | osmium.osm.TagList) -> int:
    ow_tag = tags.get("oneway", "")
    if ow_tag in ("yes", "true", "1"):
        return 1
    if ow_tag in ("-1", "reverse"):
        return -1
    if ow_tag == "no":
        return 0
    hw = tags.get("highway", "")
    if hw in ("motorway", "motorway_link") or tags.get("junction") == "roundabout":
        return 1
    return 0


def parse_maxspeed(raw: str | None) -> int | None:
    if not raw:
        return None
    m = re.search(r"\b(\d{2,3})\b", raw)
    if not m:
        return None
    val = int(m.group(1))
    return val if 10 <= val <= 150 else None


def parse_direction_tag(raw: str | None) -> tuple[int | None, str | None, bool]:
    """Returns (explicit_bearing, relative_dir ['forward'|'backward'|None], is_explicit_bidir)."""
    if not raw:
        return None, None, False
    val = raw.strip()
    low = val.lower()
    if low in ("both", "all"):
        return None, None, True
    if low in ("forward", "backward"):
        return None, low, False
    if ";" in val:
        parts = [p.strip() for p in val.split(";") if p.strip()]
        if len(parts) >= 2:
            b0, _, _ = parse_direction_tag(parts[0])
            return b0, None, True
    upper = val.upper()
    if upper in CARDINAL_BEARINGS:
        return CARDINAL_BEARINGS[upper], None, False
    try:
        deg = float(val.replace("°", "").strip())
        if 0.0 <= deg <= 360.0:
            return int(round(deg)) % 360, None, False
    except ValueError:
        pass
    return None, None, False


class CameraAndRelHandler(osmium.SimpleHandler):
    def __init__(self) -> None:
        super().__init__()
        self.node_coords: dict[int, tuple[float, float]] = {}
        self.camera_nodes: dict[int, dict[str, str]] = {}
        self.ways: dict[int, tuple[list[int], dict[str, str]]] = {}
        self.relations: list[dict[str, Any]] = []

    def node(self, n: osmium.osm.Node) -> None:
        if n.location.valid():
            self.node_coords[n.id] = (n.location.lat, n.location.lon)
        if n.tags.get("highway") == "speed_camera":
            self.camera_nodes[n.id] = {t.k: t.v for t in n.tags}

    def way(self, w: osmium.osm.Way) -> None:
        nids = [nd.ref for nd in w.nodes]
        tags = {t.k: t.v for t in w.tags if t.k in ("maxspeed", "oneway", "highway", "ref", "junction")}
        self.ways[w.id] = (nids, tags)

    def relation(self, r: osmium.osm.Relation) -> None:
        if r.tags.get("type") != "enforcement":
            return
        self.relations.append(
            {
                "id": r.id,
                "tags": {t.k: t.v for t in r.tags},
                "members": [(m.type, m.ref, m.role) for m in r.members],
            }
        )


class WayNeighborLookupHandler(osmium.SimpleHandler):
    """Defines ONLY way() so libosmium skips nodes completely in C++."""

    def __init__(self, target_camera_ids: set[int]) -> None:
        super().__init__()
        self.targets = target_camera_ids
        # nid -> (prev_id, next_id, oneway_dir, way_speed, way_ref)
        self.found: dict[int, tuple[int | None, int | None, int, int | None, str | None]] = {}

    def way(self, w: osmium.osm.Way) -> None:
        nodes = w.nodes
        n_len = len(nodes)
        if n_len < 2:
            return
        ow_tag = w.tags.get("oneway", "")
        if ow_tag in ("yes", "true", "1"):
            ow = 1
        elif ow_tag in ("-1", "reverse"):
            ow = -1
        elif w.tags.get("highway") in ("motorway", "motorway_link"):
            ow = 1
        else:
            ow = 0
        way_speed = parse_maxspeed(w.tags.get("maxspeed"))
        way_ref = normalize_way_ref(w.tags.get("ref"))

        for i, nd in enumerate(nodes):
            ref = nd.ref
            if ref not in self.targets:
                continue
            prev_id = nodes[i - 1].ref if i > 0 else None
            next_id = nodes[i + 1].ref if i + 1 < n_len else None
            existing = self.found.get(ref)
            if existing is None:
                self.found[ref] = (prev_id, next_id, ow, way_speed, way_ref)
            else:
                ex_prev, ex_next, ex_ow, ex_speed, ex_ref = existing
                if (ex_ref is None and way_ref is not None) or (ex_speed is None and way_speed is not None):
                    self.found[ref] = (
                        ex_prev,
                        ex_next,
                        ex_ow,
                        ex_speed if ex_speed is not None else way_speed,
                        ex_ref if ex_ref is not None else way_ref,
                    )


class NodeCoordResolverHandler(osmium.SimpleHandler):
    def __init__(self, out_coords: dict[int, tuple[float, float]]) -> None:
        super().__init__()
        self.out_coords = out_coords

    def node(self, n: osmium.osm.Node) -> None:
        if n.location.valid():
            self.out_coords[n.id] = (n.location.lat, n.location.lon)


def _dijkstra_node_path(
    adj: dict[int, list[tuple[int, float]]],
    start_nid: int,
    end_nid: int,
) -> list[int] | None:
    if start_nid == end_nid:
        return None
    dist: dict[int, float] = {start_nid: 0.0}
    prev: dict[int, int] = {}
    pq: list[tuple[float, int]] = [(0.0, start_nid)]
    while pq:
        d, u = heapq.heappop(pq)
        if u == end_nid:
            path = [u]
            while u in prev:
                u = prev[u]
                path.append(u)
            path.reverse()
            return path
        if d > dist.get(u, float("inf")):
            continue
        for v, w in adj.get(u, ()):
            nd = d + w
            if nd < dist.get(v, float("inf")):
                dist[v] = nd
                prev[v] = u
                heapq.heappush(pq, (nd, v))
    return None


def stitch_section_ways(
    section_ways: list[int],
    ways: dict[int, tuple[list[int], dict[str, str]]],
    node_coords: dict[int, tuple[float, float]],
    from_nid: int | None,
    to_nid: int | None,
    start_coord: tuple[float, float] | None,
    end_coord: tuple[float, float] | None,
) -> list[tuple[float, float]]:
    if not section_ways:
        return []

    dir_adj: dict[int, list[tuple[int, float]]] = {}
    undir_adj: dict[int, list[tuple[int, float]]] = {}
    way_node_ids: set[int] = set()

    for wid in section_ways:
        w_data = ways.get(wid)
        if not w_data:
            continue
        nids, w_tags = w_data
        ow = way_oneway_dir(w_tags)
        for u, v in zip(nids, nids[1:]):
            cu = node_coords.get(u)
            cv = node_coords.get(v)
            if not cu or not cv:
                continue
            way_node_ids.add(u)
            way_node_ids.add(v)
            d = haversine_m(cu[0], cu[1], cv[0], cv[1])
            undir_adj.setdefault(u, []).append((v, d))
            undir_adj.setdefault(v, []).append((u, d))
            if ow >= 0:
                dir_adj.setdefault(u, []).append((v, d))
            if ow <= 0:
                dir_adj.setdefault(v, []).append((u, d))

    if len(way_node_ids) < 2:
        return []

    def resolve_endpoint(nid: int | None, coord: tuple[float, float] | None) -> int | None:
        if nid is not None and nid in way_node_ids:
            return nid
        if coord is None:
            return None
        best_id: int | None = None
        best_d = 150.0
        for cand in way_node_ids:
            c = node_coords[cand]
            d = haversine_m(coord[0], coord[1], c[0], c[1])
            if d < best_d:
                best_d = d
                best_id = cand
        return best_id

    s_nid = resolve_endpoint(from_nid, start_coord)
    e_nid = resolve_endpoint(to_nid, end_coord)
    if s_nid is not None and e_nid is not None and s_nid != e_nid:
        node_path = _dijkstra_node_path(dir_adj, s_nid, e_nid) or _dijkstra_node_path(undir_adj, s_nid, e_nid)
        if node_path and len(node_path) >= 2:
            return [node_coords[nid] for nid in node_path]

    # Fallback when relation has no from/to nodes: greedily chain section ways
    chains: list[list[int]] = []
    for wid in section_ways:
        w_data = ways.get(wid)
        if not w_data:
            continue
        valid_nids = [nid for nid in w_data[0] if nid in node_coords]
        if len(valid_nids) >= 2:
            chains.append(valid_nids)
    if not chains:
        return []

    merged = list(chains.pop(0))
    progressed = True
    while chains and progressed:
        progressed = False
        for i, seg in enumerate(chains):
            if seg[0] == merged[-1]:
                merged.extend(seg[1:])
                chains.pop(i)
                progressed = True
                break
            if seg[-1] == merged[-1]:
                merged.extend(reversed(seg[:-1]))
                chains.pop(i)
                progressed = True
                break
            if seg[-1] == merged[0]:
                merged = seg[:-1] + merged
                chains.pop(i)
                progressed = True
                break
            if seg[0] == merged[0]:
                merged = list(reversed(seg[1:])) + merged
                chains.pop(i)
                progressed = True
                break
    if chains:
        return []
    return [node_coords[nid] for nid in merged]


def extract_osm_spain(raw_pbf: Path) -> tuple[list[dict[str, Any]], list[dict[str, Any]]]:
    cams_pbf = WORK_DIR / "es_cameras_and_rels.osm.pbf"
    ways_pbf = WORK_DIR / "es_highways_ways_only.osm.pbf"
    needed_txt = WORK_DIR / "es_needed_nodes.txt"
    needed_pbf = WORK_DIR / "es_needed_nodes.osm.pbf"

    # Pass 1 (C++): cameras + enforcement relations + referenced objects
    run_cmd([
        "osmium", "tags-filter", "--overwrite",
        str(raw_pbf),
        "n/highway=speed_camera", "r/type=enforcement",
        "-o", str(cams_pbf),
    ])

    log("Parsing cameras and enforcement relations...")
    h = CameraAndRelHandler()
    h.apply_file(str(cams_pbf))
    log(
        f"OSM filtered: {len(h.camera_nodes)} speed_camera nodes, "
        f"{len(h.relations)} enforcement relations, {len(h.node_coords)} cached nodes"
    )

    fixed: list[dict[str, Any]] = []
    sections: list[dict[str, Any]] = []
    handled_cameras: set[int] = set()
    rel_fixed_lookup_nodes: list[tuple[dict[str, Any], list[int]]] = []

    # 1) Process enforcement relations first
    for rel in h.relations:
        tags = rel["tags"]
        enf = tags.get("enforcement", "").lower()
        rel_speed = parse_maxspeed(tags.get("maxspeed"))
        members = rel["members"]

        device_nodes = [ref for t, ref, role in members if t == "n" and role == "device"]
        from_nodes = [ref for t, ref, role in members if t == "n" and role == "from"]
        to_nodes = [ref for t, ref, role in members if t == "n" and role == "to"]
        section_ways = [ref for t, ref, role in members if t == "w" and role == "section"]

        if enf == "average_speed":
            from_nid = from_nodes[0] if from_nodes else None
            to_nid = to_nodes[-1] if to_nodes else None
            start_coord = h.node_coords.get(from_nid) if from_nid is not None else None
            end_coord = h.node_coords.get(to_nid) if to_nid is not None else None
            length_m = 0.0
            first_seg_bearing: int | None = None

            stitched_coords = stitch_section_ways(
                section_ways=section_ways,
                ways=h.ways,
                node_coords=h.node_coords,
                from_nid=from_nid,
                to_nid=to_nid,
                start_coord=start_coord,
                end_coord=end_coord,
            )
            if len(stitched_coords) >= 2:
                start_coord = start_coord or stitched_coords[0]
                end_coord = end_coord or stitched_coords[-1]
                length_m = polyline_length_m(stitched_coords)
                first_seg_bearing = initial_bearing(
                    stitched_coords[0][0], stitched_coords[0][1],
                    stitched_coords[1][0], stitched_coords[1][1],
                )

            if (not start_coord or not end_coord) and len(device_nodes) >= 2:
                start_coord = start_coord or h.node_coords.get(device_nodes[0])
                end_coord = end_coord or h.node_coords.get(device_nodes[-1])

            if start_coord and end_coord:
                direct_m = haversine_m(
                    start_coord[0], start_coord[1], end_coord[0], end_coord[1]
                )
                if length_m < direct_m:
                    length_m = direct_m
                if 50.0 <= length_m <= 100_000.0:
                    bearing = first_seg_bearing
                    if bearing is None and direct_m >= 5.0:
                        bearing = initial_bearing(
                            start_coord[0], start_coord[1], end_coord[0], end_coord[1]
                        )
                    speed = rel_speed
                    if speed is None:
                        for dn in device_nodes:
                            speed = parse_maxspeed(h.camera_nodes.get(dn, {}).get("maxspeed"))
                            if speed is not None:
                                break
                    sec_item: dict[str, Any] = {
                        "id": f"osm_r_{rel['id']}",
                        "maxSpeed": speed,
                        "sLat": round(start_coord[0], 6),
                        "sLon": round(start_coord[1], 6),
                        "eLat": round(end_coord[0], 6),
                        "eLon": round(end_coord[1], 6),
                        "bearing": bearing,
                        "lengthM": int(round(length_m)),
                    }
                    sec_road = extract_section_road(section_ways, h.ways)
                    if sec_road:
                        sec_item["road"] = sec_road
                    if len(stitched_coords) >= 2 and length_m <= max(direct_m * 3.0 + 1500.0, direct_m + 3000.0):
                        simplified = simplify_douglas_peucker(stitched_coords, tolerance_m=1.5)
                        if len(simplified) >= 2:
                            sec_item["poly"] = encode_polyline5(simplified)
                    sections.append(sec_item)
                    handled_cameras.update(device_nodes)
            continue

        if enf not in ("maxspeed", "traffic_signals", "red_light", ""):
            continue

        cam_nid = device_nodes[0] if device_nodes else (to_nodes[0] if to_nodes else None)
        if cam_nid is None or cam_nid not in h.node_coords:
            continue

        cam_lat, cam_lon = h.node_coords[cam_nid]
        cam_tags = h.camera_nodes.get(cam_nid, {})
        speed = rel_speed or parse_maxspeed(cam_tags.get("maxspeed"))
        kind = (
            "RED_LIGHT"
            if enf in ("traffic_signals", "red_light")
            or cam_tags.get("camera:type") == "red_light"
            else "SPEED"
        )

        bearing: int | None = None
        from_c = h.node_coords.get(from_nodes[0]) if from_nodes else None
        to_c = h.node_coords.get(to_nodes[0]) if to_nodes else None

        if from_c and haversine_m(from_c[0], from_c[1], cam_lat, cam_lon) >= 2.0:
            bearing = initial_bearing(from_c[0], from_c[1], cam_lat, cam_lon)
        elif from_c and to_c and haversine_m(from_c[0], from_c[1], to_c[0], to_c[1]) >= 2.0:
            bearing = initial_bearing(from_c[0], from_c[1], to_c[0], to_c[1])
        elif to_c and haversine_m(cam_lat, cam_lon, to_c[0], to_c[1]) >= 2.0:
            bearing = initial_bearing(cam_lat, cam_lon, to_c[0], to_c[1])

        rel_road = normalize_way_ref(tags.get("ref")) or normalize_way_ref(cam_tags.get("ref"))
        fixed_item: dict[str, Any] = {
            "id": f"osm_r_{rel['id']}",
            "lat": round(cam_lat, 6),
            "lon": round(cam_lon, 6),
            "kind": kind,
            "maxSpeed": speed,
            "bearing": bearing,
            "bidir": bearing is None,
        }
        if rel_road:
            fixed_item["road"] = rel_road
        else:
            lookup_candidates = [nid for nid in (from_nodes[:1] + [cam_nid] + to_nodes[:1]) if nid is not None]
            if lookup_candidates:
                rel_fixed_lookup_nodes.append((fixed_item, lookup_candidates))

        fixed.append(fixed_item)
        handled_cameras.add(cam_nid)

    # 2) Standalone speed_camera nodes not covered by any enforcement relation
    standalone_ids = [nid for nid in h.camera_nodes if nid not in handled_cameras]
    cams_needing_neighbor_coords: set[int] = set()
    cams_needing_way: set[int] = set(standalone_ids)
    for _, nids in rel_fixed_lookup_nodes:
        cams_needing_way.update(nids)
    parsed_dir_cache: dict[int, tuple[int | None, str | None, bool]] = {}

    for nid in standalone_ids:
        tags = h.camera_nodes[nid]
        dir_raw = tags.get("direction") or tags.get("traffic_signals:direction")
        exp_b, rel_dir, exp_bidir = parse_direction_tag(dir_raw)
        parsed_dir_cache[nid] = (exp_b, rel_dir, exp_bidir)
        needs_speed = parse_maxspeed(tags.get("maxspeed")) is None
        if exp_b is None or rel_dir is not None or needs_speed:
            cams_needing_neighbor_coords.add(nid)

    log(
        f"Standalone cameras: {len(standalone_ids)} "
        f"({len(cams_needing_neighbor_coords)} need bearing/speed, "
        f"{len(cams_needing_way)} total nodes for host way/road lookup)"
    )

    way_info: dict[int, tuple[int | None, int | None, int, int | None, str | None]] = {}
    if cams_needing_way:
        # Pass 2 (C++, single-pass -R): extract ONLY road ways without nodes
        run_cmd([
            "osmium", "tags-filter", "--overwrite", "-R",
            str(raw_pbf),
            HIGHWAY_FILTER,
            "-o", str(ways_pbf),
        ])

        log("Scanning filtered road ways for host way, road ref & neighbor nodes...")
        wl = WayNeighborLookupHandler(cams_needing_way)
        wl.apply_file(str(ways_pbf))
        way_info = wl.found
        log(f"Matched host ways for {len(way_info)}/{len(cams_needing_way)} lookup nodes")

        needed_node_ids: set[int] = set()
        for nid in cams_needing_neighbor_coords:
            info = way_info.get(nid)
            if not info:
                continue
            prev_id, next_id, _, _, _ = info
            if prev_id is not None and prev_id not in h.node_coords:
                needed_node_ids.add(prev_id)
            if next_id is not None and next_id not in h.node_coords:
                needed_node_ids.add(next_id)

        if needed_node_ids:
            with needed_txt.open("w", encoding="utf-8") as f:
                for nid in sorted(needed_node_ids):
                    f.write(f"n{nid}\n")
            # Pass 3 (C++, single-pass): fetch coordinates of ONLY the needed neighbor nodes
            run_cmd([
                "osmium", "getid", "--overwrite",
                str(raw_pbf),
                "-i", str(needed_txt),
                "-o", str(needed_pbf),
            ])
            nr = NodeCoordResolverHandler(h.node_coords)
            nr.apply_file(str(needed_pbf))
            log(f"Resolved coordinates for {len(needed_node_ids)} neighbor nodes")

    # Fill missing road refs on enforcement-relation fixed cameras
    for fixed_item, nids in rel_fixed_lookup_nodes:
        for cand_nid in nids:
            info = way_info.get(cand_nid)
            if info and info[4]:
                fixed_item["road"] = info[4]
                break

    for nid in standalone_ids:
        coord = h.node_coords.get(nid)
        if not coord:
            continue
        lat, lon = coord
        tags = h.camera_nodes[nid]
        exp_b, rel_dir, exp_bidir = parsed_dir_cache[nid]

        speed = parse_maxspeed(tags.get("maxspeed"))
        kind = (
            "RED_LIGHT"
            if tags.get("camera:type") == "red_light"
            or tags.get("enforcement") in ("traffic_signals", "red_light")
            else "SPEED"
        )

        bearing: int | None = exp_b
        bidir = exp_bidir
        road: str | None = normalize_way_ref(tags.get("ref"))

        info = way_info.get(nid)
        if info:
            prev_id, next_id, ow, way_speed, way_ref = info
            if speed is None:
                speed = way_speed
            if road is None:
                road = way_ref

            if bearing is None:
                prev_c = h.node_coords.get(prev_id) if prev_id is not None else None
                next_c = h.node_coords.get(next_id) if next_id is not None else None
                way_b: int | None = None
                if prev_c and haversine_m(prev_c[0], prev_c[1], lat, lon) >= 1.5:
                    way_b = initial_bearing(prev_c[0], prev_c[1], lat, lon)
                elif next_c and haversine_m(lat, lon, next_c[0], next_c[1]) >= 1.5:
                    way_b = initial_bearing(lat, lon, next_c[0], next_c[1])
                elif prev_c and next_c and haversine_m(prev_c[0], prev_c[1], next_c[0], next_c[1]) >= 1.5:
                    way_b = initial_bearing(prev_c[0], prev_c[1], next_c[0], next_c[1])

                if way_b is not None:
                    if rel_dir == "forward":
                        bearing = way_b
                        bidir = False
                    elif rel_dir == "backward":
                        bearing = (way_b + 180) % 360
                        bidir = False
                    elif ow == 1:
                        bearing = way_b
                        bidir = False
                    elif ow == -1:
                        bearing = (way_b + 180) % 360
                        bidir = False
                    else:
                        bearing = way_b
                        bidir = True

        if bearing is None:
            bidir = True

        fixed_item = {
            "id": f"osm_n_{nid}",
            "lat": round(lat, 6),
            "lon": round(lon, 6),
            "kind": kind,
            "maxSpeed": speed,
            "bearing": bearing,
            "bidir": bidir,
        }
        if road:
            fixed_item["road"] = road
        fixed.append(fixed_item)

    fixed.sort(key=lambda item: item["id"])
    sections.sort(key=lambda item: item["id"])
    fixed_with_road = sum(1 for item in fixed if item.get("road"))
    sections_with_road = sum(1 for item in sections if item.get("road"))
    log(
        f"OSM Spain extracted: {len(fixed)} fixed ({fixed_with_road} with road), "
        f"{len(sections)} sections ({sections_with_road} with road)"
    )
    return fixed, sections


def local_name(tag: str) -> str:
    return tag.rsplit("}", 1)[-1] if "}" in tag else tag


def find_descendant_text(elem: ET.Element, target: str) -> str | None:
    for child in elem.iter():
        if local_name(child.tag) == target and child.text:
            return child.text.strip()
    return None


def find_coords_under(elem: ET.Element, container_name: str) -> tuple[float, float] | None:
    for child in elem.iter():
        if local_name(child.tag) == container_name:
            lat_s = find_descendant_text(child, "latitude")
            lon_s = find_descendant_text(child, "longitude")
            if lat_s and lon_s:
                try:
                    return float(lat_s), float(lon_s)
                except ValueError:
                    return None
    return None


def extract_dgt_invive() -> tuple[list[dict[str, Any]], str]:
    xml_bytes: bytes | None = None
    last_err: Exception | None = None
    for url in DGT_INVIVE_URLS:
        try:
            log(f"Downloading DGT INVIVE from {url} ...")
            resp = requests.get(
                url,
                headers={"User-Agent": USER_AGENT},
                timeout=(15, 45),
            )
            resp.raise_for_status()
            xml_bytes = resp.content
            log(f"Downloaded DGT INVIVE ({len(xml_bytes) / 1024:.0f} KB)")
            break
        except Exception as exc:
            log(f"DGT INVIVE attempt failed ({url}): {exc}")
            last_err = exc

    if not xml_bytes:
        raise RuntimeError(f"Could not download DGT INVIVE XML: {last_err}")

    root = ET.fromstring(xml_bytes)
    pub_time = find_descendant_text(root, "publicationTime") or datetime.now(timezone.utc).isoformat()

    zones: list[dict[str, Any]] = []
    skipped = 0

    for elem in root.iter():
        if local_name(elem.tag) != "predefinedLocation":
            continue

        loc_id = elem.attrib.get("id", "").strip()
        if not loc_id:
            continue

        start_c = find_coords_under(elem, "from")
        end_c = find_coords_under(elem, "to")
        if not start_c or not end_c:
            skipped += 1
            continue

        s_lat, s_lon = start_c
        e_lat, e_lon = end_c

        if not (27.0 <= s_lat <= 44.5 and -19.0 <= s_lon <= 5.0):
            skipped += 1
            continue
        if not (27.0 <= e_lat <= 44.5 and -19.0 <= e_lon <= 5.0):
            skipped += 1
            continue

        dist_m = haversine_m(s_lat, s_lon, e_lat, e_lon)
        if dist_m < 50.0 or dist_m > 150_000.0:
            skipped += 1
            continue

        road = find_descendant_text(elem, "roadNumber") or ""
        tpeg_dir = (find_descendant_text(elem, "tpegDirection") or "").lower()
        if "positive" in tpeg_dir or "increasing" in tpeg_dir:
            direction = "POS"
        elif "negative" in tpeg_dir or "decreasing" in tpeg_dir:
            direction = "NEG"
        else:
            direction = "BOTH"

        zones.append(
            {
                "id": f"dgt_{loc_id}",
                "road": road,
                "sLat": round(s_lat, 6),
                "sLon": round(s_lon, 6),
                "eLat": round(e_lat, 6),
                "eLon": round(e_lon, 6),
                "dir": direction,
                "lengthM": int(round(dist_m)),
                "maxSpeed": None,
            }
        )

    zones.sort(key=lambda item: item["id"])
    log(f"DGT INVIVE parsed: {len(zones)} mobile zones ({skipped} skipped as invalid/collapsed)")
    return zones, pub_time


def _grid_cell(lat: float, lon: float, step: float = GRID_CELL_DEG) -> tuple[int, int]:
    return int(math.floor(lat / step)), int(math.floor(lon / step))


def _mark_corridor_cells(
    s_lat: float,
    s_lon: float,
    e_lat: float,
    e_lon: float,
    margin_m: float,
    out_cells: set[tuple[int, int]],
) -> None:
    direct_m = haversine_m(s_lat, s_lon, e_lat, e_lon)
    steps = max(1, int(math.ceil(direct_m / 2000.0)))
    lat_margin_deg = margin_m / 111_320.0
    mid_lat = (s_lat + e_lat) * 0.5
    lon_margin_deg = margin_m / (111_320.0 * max(0.15, math.cos(math.radians(mid_lat))))
    lat_r = max(1, int(math.ceil(lat_margin_deg / GRID_CELL_DEG)))
    lon_r = max(1, int(math.ceil(lon_margin_deg / GRID_CELL_DEG)))

    for i in range(steps + 1):
        t = i / steps
        lat = s_lat + (e_lat - s_lat) * t
        lon = s_lon + (e_lon - s_lon) * t
        c_lat, c_lon = _grid_cell(lat, lon)
        for dl in range(-lat_r, lat_r + 1):
            for dn in range(-lon_r, lon_r + 1):
                out_cells.add((c_lat + dl, c_lon + dn))


class RoutingGraphHandler(osmium.SimpleHandler):
    """Builds a memory-bounded directed road graph restricted to target spatial cells."""

    def __init__(
        self,
        all_cells: set[tuple[int, int]],
        section_cells: set[tuple[int, int]],
    ) -> None:
        super().__init__()
        self.all_cells = all_cells
        self.section_cells = section_cells
        self.node_coords: dict[int, tuple[float, float]] = {}
        self.adj: dict[int, list[tuple[int, float, frozenset[str], int]]] = {}
        self._ref_intern: dict[frozenset[str], frozenset[str]] = {}

    def node(self, n: osmium.osm.Node) -> None:
        if not n.location.valid():
            return
        lat = n.location.lat
        lon = n.location.lon
        if _grid_cell(lat, lon) in self.all_cells:
            self.node_coords[n.id] = (lat, lon)

    def way(self, w: osmium.osm.Way) -> None:
        nids = [nd.ref for nd in w.nodes]
        if len(nids) < 2:
            return
        sample_coord: tuple[float, float] | None = None
        for nid in nids:
            c = self.node_coords.get(nid)
            if c is not None:
                sample_coord = c
                break
        if sample_coord is None:
            return

        hw = w.tags.get("highway", "")
        if hw in ROUTING_LOCAL_HIGHWAYS:
            if _grid_cell(sample_coord[0], sample_coord[1]) not in self.section_cells:
                return
            tier = 2
        elif hw in ROUTING_LINK_HIGHWAYS:
            tier = 1
        else:
            tier = 0

        raw_codes = extract_road_codes(w.tags.get("ref"))
        codes = self._ref_intern.setdefault(raw_codes, raw_codes)
        ow = way_oneway_dir(w.tags)

        for u, v in zip(nids, nids[1:]):
            cu = self.node_coords.get(u)
            cv = self.node_coords.get(v)
            if cu is None or cv is None:
                continue
            d = haversine_m(cu[0], cu[1], cv[0], cv[1])
            if ow >= 0:
                self.adj.setdefault(u, []).append((v, d, codes, tier))
            if ow <= 0:
                self.adj.setdefault(v, []).append((u, d, codes, tier))


def _build_node_grid(
    adj: dict[int, list[tuple[int, float, frozenset[str], int]]],
    node_coords: dict[int, tuple[float, float]],
) -> dict[tuple[int, int], list[int]]:
    graph_nodes: set[int] = set(adj.keys())
    for edges in adj.values():
        for v, _, _, _ in edges:
            graph_nodes.add(v)
    grid: dict[tuple[int, int], list[int]] = {}
    for nid in graph_nodes:
        lat, lon = node_coords[nid]
        grid.setdefault(_grid_cell(lat, lon, NODE_GRID_CELL_DEG), []).append(nid)
    return grid


def _find_candidate_nodes(
    coord: tuple[float, float],
    node_grid: dict[tuple[int, int], list[int]],
    node_coords: dict[int, tuple[float, float]],
    adj: dict[int, list[tuple[int, float, frozenset[str], int]]],
    target_codes: frozenset[str],
    max_radius_m: float = 350.0,
) -> dict[int, float]:
    lat, lon = coord
    c_lat, c_lon = _grid_cell(lat, lon, NODE_GRID_CELL_DEG)
    lat_r = max(1, int(math.ceil((max_radius_m / 111_320.0) / NODE_GRID_CELL_DEG)))
    lon_r = max(1, int(math.ceil((max_radius_m / (111_320.0 * max(0.15, math.cos(math.radians(lat))))) / NODE_GRID_CELL_DEG)))

    candidates: dict[int, float] = {}
    for dl in range(-lat_r, lat_r + 1):
        for dn in range(-lon_r, lon_r + 1):
            for nid in node_grid.get((c_lat + dl, c_lon + dn), ()):
                n_lat, n_lon = node_coords[nid]
                d = haversine_m(lat, lon, n_lat, n_lon)
                if d > max_radius_m:
                    continue
                if target_codes:
                    edges = adj.get(nid, ())
                    has_match = any(bool(e[2] & target_codes) for e in edges)
                    penalty = d * (1.0 if has_match else 2.5)
                else:
                    penalty = d
                prev = candidates.get(nid)
                if prev is None or penalty < prev:
                    candidates[nid] = penalty
    return candidates


def route_road_polyline(
    origin: tuple[float, float],
    dest: tuple[float, float],
    target_codes: frozenset[str],
    adj: dict[int, list[tuple[int, float, frozenset[str], int]]],
    node_coords: dict[int, tuple[float, float]],
    node_grid: dict[tuple[int, int], list[int]],
) -> list[tuple[float, float]] | None:
    starts = _find_candidate_nodes(origin, node_grid, node_coords, adj, target_codes, 250.0)
    if not starts:
        starts = _find_candidate_nodes(origin, node_grid, node_coords, adj, target_codes, 500.0)
    targets = _find_candidate_nodes(dest, node_grid, node_coords, adj, target_codes, 250.0)
    if not targets:
        targets = _find_candidate_nodes(dest, node_grid, node_coords, adj, target_codes, 500.0)
    if not starts or not targets:
        return None

    direct_m = haversine_m(origin[0], origin[1], dest[0], dest[1])
    max_expansions = min(250_000, max(20_000, int(direct_m * 4.0)))
    max_cost = max(direct_m * 3.5 + 3000.0, direct_m + 5000.0)

    mid_lat = (origin[0] + dest[0]) * 0.5
    lat_scale = 111_320.0
    lon_scale = 111_320.0 * max(0.15, math.cos(math.radians(mid_lat)))
    dest_lat, dest_lon = dest

    def heuristic(nid: int) -> float:
        n_lat, n_lon = node_coords[nid]
        return math.hypot((n_lat - dest_lat) * lat_scale, (n_lon - dest_lon) * lon_scale)

    VIRTUAL_TARGET = -1
    g_score: dict[int, float] = {}
    prev: dict[int, int] = {}
    pq: list[tuple[float, int]] = []

    for s_nid, init_g in starts.items():
        g_score[s_nid] = init_g
        heapq.heappush(pq, (init_g + heuristic(s_nid), s_nid))

    expansions = 0
    while pq and expansions < max_expansions:
        f, u = heapq.heappop(pq)
        if u == VIRTUAL_TARGET:
            path: list[int] = []
            cur = prev.get(VIRTUAL_TARGET)
            while cur is not None:
                path.append(cur)
                cur = prev.get(cur)
            path.reverse()
            return [node_coords[nid] for nid in path] if len(path) >= 2 else None

        g_u = g_score.get(u, float("inf"))
        if f > g_u + heuristic(u) + 1e-3:
            continue
        if g_u > max_cost:
            break

        expansions += 1
        if u in targets and u in prev:
            cand_g = g_u + targets[u]
            if cand_g < g_score.get(VIRTUAL_TARGET, float("inf")):
                g_score[VIRTUAL_TARGET] = cand_g
                prev[VIRTUAL_TARGET] = u
                heapq.heappush(pq, (cand_g, VIRTUAL_TARGET))

        for v, edge_dist, edge_codes, tier in adj.get(u, ()):
            if target_codes:
                if edge_codes & target_codes:
                    mult = 1.0
                elif not edge_codes and tier <= 1:
                    mult = 1.4
                elif tier == 2:
                    mult = 6.0
                else:
                    mult = 4.5
            else:
                if tier == 0:
                    mult = 1.0
                elif tier == 1:
                    mult = 1.3
                else:
                    mult = 2.0

            ng = g_u + edge_dist * mult
            if ng < g_score.get(v, float("inf")) and ng <= max_cost:
                g_score[v] = ng
                prev[v] = u
                heapq.heappush(pq, (ng + heuristic(v), v))

    return None


def enrich_with_road_polylines(
    raw_pbf: Path,
    sections: list[dict[str, Any]],
    mobile_zones: list[dict[str, Any]],
) -> tuple[int, int]:
    unresolved_sections = [s for s in sections if "poly" not in s]
    if not unresolved_sections and not mobile_zones:
        return sum(1 for s in sections if "poly" in s), 0

    section_cells: set[tuple[int, int]] = set()
    all_cells: set[tuple[int, int]] = set()

    for s in unresolved_sections:
        direct_m = haversine_m(s["sLat"], s["sLon"], s["eLat"], s["eLon"])
        margin_m = max(3_000.0, min(10_000.0, direct_m * 0.25))
        _mark_corridor_cells(s["sLat"], s["sLon"], s["eLat"], s["eLon"], margin_m, section_cells)
    all_cells.update(section_cells)

    for z in mobile_zones:
        direct_m = haversine_m(z["sLat"], z["sLon"], z["eLat"], z["eLon"])
        margin_m = max(4_000.0, min(16_000.0, direct_m * 0.25))
        _mark_corridor_cells(z["sLat"], z["sLon"], z["eLat"], z["eLon"], margin_m, all_cells)

    routing_pbf = WORK_DIR / "es_routing_highways.osm.pbf"
    run_cmd([
        "osmium", "tags-filter", "--overwrite",
        str(raw_pbf),
        ROUTING_HIGHWAY_FILTER,
        "-o", str(routing_pbf),
    ])

    log(f"Building localized routing graph across {len(all_cells)} spatial cells...")
    rg = RoutingGraphHandler(all_cells=all_cells, section_cells=section_cells)
    rg.apply_file(str(routing_pbf))
    node_grid = _build_node_grid(rg.adj, rg.node_coords)
    log(f"Routing graph ready: {len(rg.adj)} vertices, {len(rg.node_coords)} buffered nodes")

    def is_plausible_route(
        coords: list[tuple[float, float]] | None,
        s_coord: tuple[float, float],
        e_coord: tuple[float, float],
    ) -> list[tuple[float, float]] | None:
        if not coords or len(coords) < 2:
            return None
        if haversine_m(s_coord[0], s_coord[1], coords[0][0], coords[0][1]) > 500.0:
            return None
        if haversine_m(e_coord[0], e_coord[1], coords[-1][0], coords[-1][1]) > 500.0:
            return None
        direct_m = haversine_m(s_coord[0], s_coord[1], e_coord[0], e_coord[1])
        path_m = polyline_length_m(coords)
        if path_m < direct_m * 0.80:
            return None
        if path_m > max(direct_m * 2.5 + 1500.0, direct_m + 3000.0):
            return None
        return coords

    for s in unresolved_sections:
        s_c = (s["sLat"], s["sLon"])
        e_c = (s["eLat"], s["eLon"])
        coords = is_plausible_route(
            route_road_polyline(s_c, e_c, frozenset(), rg.adj, rg.node_coords, node_grid),
            s_c,
            e_c,
        )
        if coords is not None:
            path_m = polyline_length_m(coords)
            simplified = simplify_douglas_peucker(coords, tolerance_m=1.5)
            if len(simplified) >= 2:
                s["poly"] = encode_polyline5(simplified)
                s["lengthM"] = int(round(path_m))
                if s.get("bearing") is None:
                    s["bearing"] = initial_bearing(
                        simplified[0][0], simplified[0][1],
                        simplified[1][0], simplified[1][1],
                    )

    mobile_poly_count = 0
    for z in mobile_zones:
        s_c = (z["sLat"], z["sLon"])
        e_c = (z["eLat"], z["eLon"])
        road_codes = extract_road_codes(z.get("road"))
        direction = z.get("dir", "BOTH")

        raw_coords: list[tuple[float, float]] | None = None
        if direction == "NEG":
            rev = route_road_polyline(e_c, s_c, road_codes, rg.adj, rg.node_coords, node_grid)
            if rev:
                raw_coords = list(reversed(rev))
        elif direction == "POS":
            raw_coords = route_road_polyline(s_c, e_c, road_codes, rg.adj, rg.node_coords, node_grid)
        else:
            raw_coords = route_road_polyline(s_c, e_c, road_codes, rg.adj, rg.node_coords, node_grid)
            if is_plausible_route(raw_coords, s_c, e_c) is None:
                rev = route_road_polyline(e_c, s_c, road_codes, rg.adj, rg.node_coords, node_grid)
                if rev:
                    raw_coords = list(reversed(rev))

        coords = is_plausible_route(raw_coords, s_c, e_c)
        if coords is not None:
            path_m = polyline_length_m(coords)
            simplified = simplify_douglas_peucker(coords, tolerance_m=8.0)
            if len(simplified) >= 2:
                z["poly"] = encode_polyline5(simplified)
                z["lengthM"] = int(round(path_m))
                mobile_poly_count += 1

    section_poly_count = sum(1 for s in sections if "poly" in s)
    log(
        f"Road geometry resolved: {section_poly_count}/{len(sections)} sections, "
        f"{mobile_poly_count}/{len(mobile_zones)} mobile zones"
    )
    return section_poly_count, mobile_poly_count


def write_deterministic_gzip_json(path: Path, payload: dict[str, Any]) -> tuple[str, int]:
    raw_json = json.dumps(payload, ensure_ascii=False, separators=(",", ":")).encode("utf-8")
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("wb") as raw_f:
        with gzip.GzipFile(filename="", mode="wb", fileobj=raw_f, compresslevel=9, mtime=0) as gz:
            gz.write(raw_json)
    data = path.read_bytes()
    return hashlib.sha256(data).hexdigest(), len(data)


def write_step_summary(manifest: dict[str, Any], section_poly: int, mobile_poly: int) -> None:
    summary_file = os.environ.get("GITHUB_STEP_SUMMARY")
    if not summary_file:
        return
    es = manifest["countries"]["ES"]
    c = es["counts"]
    lines = [
        "### PaceNav Radars Build Summary",
        "",
        "| Country | Policy | Fixed | Section | Mobile Zones | Size | SHA-256 |",
        "| --- | --- | ---: | ---: | ---: | ---: | --- |",
        f"| **ES** | `{es['policy']}` | {c['fixed']} | {c['section']} ({section_poly} poly) | {c['mobileZone']} ({mobile_poly} poly) | "
        f"{es['bytes'] / 1024:.1f} KB | `{es['sha256'][:12]}…` |",
        "",
        f"- **Updated at:** `{manifest['updatedAt']}`",
        f"- **OSM Geofabrik date:** `{es['sources']['osm']}`",
        f"- **DGT INVIVE publication:** `{es['sources']['dgtInvive']}`",
        "",
    ]
    with open(summary_file, "a", encoding="utf-8") as f:
        f.write("\n".join(lines))


def main() -> int:
    WORK_DIR.mkdir(parents=True, exist_ok=True)
    OUT_DIR.mkdir(parents=True, exist_ok=True)

    raw_pbf = WORK_DIR / "spain-latest.osm.pbf"
    download_file(GEOFABRIK_ES_URL, raw_pbf)

    fixed, sections = extract_osm_spain(raw_pbf)
    mobile_zones, dgt_pub_time = extract_dgt_invive()
    section_poly, mobile_poly = enrich_with_road_polylines(raw_pbf, sections, mobile_zones)

    if len(fixed) < 500:
        raise RuntimeError(f"Safety abort: too few OSM fixed cameras ({len(fixed)} < 500)")
    if len(mobile_zones) < 100:
        raise RuntimeError(f"Safety abort: too few DGT INVIVE mobile zones ({len(mobile_zones)} < 100)")

    today_iso = datetime.now(timezone.utc).strftime("%Y-%m-%d")
    now_iso = datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")

    es_payload = {
        "schemaVersion": 1,
        "country": "ES",
        "fixed": fixed,
        "sections": sections,
        "mobileZones": mobile_zones,
    }

    es_gz_path = OUT_DIR / "v1" / "es.json.gz"
    sha256_hex, size_bytes = write_deterministic_gzip_json(es_gz_path, es_payload)
    log(f"Wrote {es_gz_path} ({size_bytes / 1024:.1f} KB, sha256={sha256_hex[:12]}...)")

    manifest = {
        "schemaVersion": 1,
        "updatedAt": now_iso,
        "countries": {
            "ES": {
                "policy": "FULL",
                "file": "v1/es.json.gz",
                "sha256": sha256_hex,
                "bytes": size_bytes,
                "sources": {
                    "osm": today_iso,
                    "dgtInvive": dgt_pub_time,
                },
                "counts": {
                    "fixed": len(fixed),
                    "section": len(sections),
                    "mobileZone": len(mobile_zones),
                },
            }
        },
    }
    (OUT_DIR / "manifest.json").write_text(
        json.dumps(manifest, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )

    status = {
        "schemaVersion": 1,
        "countries": {
            "ES": {
                "sha256": sha256_hex,
                "bytes": size_bytes,
                "counts": manifest["countries"]["ES"]["counts"],
            }
        },
    }
    (OUT_DIR / "status.json").write_text(
        json.dumps(status, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )

    write_step_summary(manifest, section_poly, mobile_poly)
    log("Build finished successfully.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
