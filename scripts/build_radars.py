#!/usr/bin/env python3
"""
PaceNav Radar ETL (Milestone 1: Spain - Geofabrik OSM PBF + DGT INVIVE).
Uses C++ osmium-tool for all full-PBF passes so processing takes ~30s after download.
"""

from __future__ import annotations

import gzip
import hashlib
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
        tags = {t.k: t.v for t in w.tags if t.k in ("maxspeed", "oneway", "highway")}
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
        self.found: dict[int, tuple[int | None, int | None, int, int | None]] = {}

    def way(self, w: osmium.osm.Way) -> None:
        nodes = w.nodes
        n_len = len(nodes)
        if n_len < 2:
            return
        for i, nd in enumerate(nodes):
            ref = nd.ref
            if ref in self.targets and ref not in self.found:
                prev_id = nodes[i - 1].ref if i > 0 else None
                next_id = nodes[i + 1].ref if i + 1 < n_len else None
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
                self.found[ref] = (prev_id, next_id, ow, way_speed)


class NodeCoordResolverHandler(osmium.SimpleHandler):
    def __init__(self, out_coords: dict[int, tuple[float, float]]) -> None:
        super().__init__()
        self.out_coords = out_coords

    def node(self, n: osmium.osm.Node) -> None:
        if n.location.valid():
            self.out_coords[n.id] = (n.location.lat, n.location.lon)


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
            start_coord = h.node_coords.get(from_nodes[0]) if from_nodes else None
            end_coord = h.node_coords.get(to_nodes[-1]) if to_nodes else None
            length_m = 0.0
            first_seg_bearing: int | None = None

            if section_ways:
                all_way_coords: list[tuple[float, float]] = []
                for wid in section_ways:
                    w_data = h.ways.get(wid)
                    if not w_data:
                        continue
                    for nid in w_data[0]:
                        c = h.node_coords.get(nid)
                        if c:
                            all_way_coords.append(c)
                if len(all_way_coords) >= 2:
                    if not start_coord:
                        start_coord = all_way_coords[0]
                    if not end_coord:
                        end_coord = all_way_coords[-1]
                    for a, b in zip(all_way_coords, all_way_coords[1:]):
                        length_m += haversine_m(a[0], a[1], b[0], b[1])
                    first_seg_bearing = initial_bearing(
                        all_way_coords[0][0], all_way_coords[0][1],
                        all_way_coords[1][0], all_way_coords[1][1],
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
                    sections.append(
                        {
                            "id": f"osm_r_{rel['id']}",
                            "maxSpeed": speed,
                            "sLat": round(start_coord[0], 6),
                            "sLon": round(start_coord[1], 6),
                            "eLat": round(end_coord[0], 6),
                            "eLon": round(end_coord[1], 6),
                            "bearing": bearing,
                            "lengthM": int(round(length_m)),
                        }
                    )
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

        fixed.append(
            {
                "id": f"osm_r_{rel['id']}",
                "lat": round(cam_lat, 6),
                "lon": round(cam_lon, 6),
                "kind": kind,
                "maxSpeed": speed,
                "bearing": bearing,
                "bidir": bearing is None,
            }
        )
        handled_cameras.add(cam_nid)

    # 2) Standalone speed_camera nodes not covered by any enforcement relation
    standalone_ids = [nid for nid in h.camera_nodes if nid not in handled_cameras]
    cams_needing_way: set[int] = set()
    parsed_dir_cache: dict[int, tuple[int | None, str | None, bool]] = {}

    for nid in standalone_ids:
        tags = h.camera_nodes[nid]
        dir_raw = tags.get("direction") or tags.get("traffic_signals:direction")
        exp_b, rel_dir, exp_bidir = parse_direction_tag(dir_raw)
        parsed_dir_cache[nid] = (exp_b, rel_dir, exp_bidir)
        needs_speed = parse_maxspeed(tags.get("maxspeed")) is None
        if exp_b is None or rel_dir is not None or needs_speed:
            cams_needing_way.add(nid)

    log(f"Standalone cameras: {len(standalone_ids)} ({len(cams_needing_way)} need host way lookup)")

    way_info: dict[int, tuple[int | None, int | None, int, int | None]] = {}
    if cams_needing_way:
        # Pass 2 (C++, single-pass -R): extract ONLY road ways without nodes
        run_cmd([
            "osmium", "tags-filter", "--overwrite", "-R",
            str(raw_pbf),
            HIGHWAY_FILTER,
            "-o", str(ways_pbf),
        ])

        log("Scanning filtered road ways for host way & neighbor nodes...")
        wl = WayNeighborLookupHandler(cams_needing_way)
        wl.apply_file(str(ways_pbf))
        way_info = wl.found
        log(f"Matched host ways for {len(way_info)}/{len(cams_needing_way)} cameras")

        needed_node_ids: set[int] = set()
        for prev_id, next_id, _, _ in way_info.values():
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

        info = way_info.get(nid)
        if info:
            prev_id, next_id, ow, way_speed = info
            if speed is None:
                speed = way_speed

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

        fixed.append(
            {
                "id": f"osm_n_{nid}",
                "lat": round(lat, 6),
                "lon": round(lon, 6),
                "kind": kind,
                "maxSpeed": speed,
                "bearing": bearing,
                "bidir": bidir,
            }
        )

    fixed.sort(key=lambda item: item["id"])
    sections.sort(key=lambda item: item["id"])
    log(f"OSM Spain extracted: {len(fixed)} fixed, {len(sections)} sections")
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


def write_deterministic_gzip_json(path: Path, payload: dict[str, Any]) -> tuple[str, int]:
    raw_json = json.dumps(payload, ensure_ascii=False, separators=(",", ":")).encode("utf-8")
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("wb") as raw_f:
        with gzip.GzipFile(filename="", mode="wb", fileobj=raw_f, compresslevel=9, mtime=0) as gz:
            gz.write(raw_json)
    data = path.read_bytes()
    return hashlib.sha256(data).hexdigest(), len(data)


def write_step_summary(manifest: dict[str, Any]) -> None:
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
        f"| **ES** | `{es['policy']}` | {c['fixed']} | {c['section']} | {c['mobileZone']} | "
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

    write_step_summary(manifest)
    log("Build finished successfully.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
