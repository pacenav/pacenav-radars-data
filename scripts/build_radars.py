#!/usr/bin/env python3
"""Build PaceNav radar pack for Spain (OSM fixed/section + DGT INVIVE mobile zones)."""

from __future__ import annotations

import gzip
import hashlib
import json
import math
import os
import subprocess
import sys
import urllib.request
import xml.etree.ElementTree as ET
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

import osmium

GEOFABRIK_PBF_URL = "https://download.geofabrik.de/europe/spain-latest.osm.pbf"
GEOFABRIK_MD5_URL = "https://download.geofabrik.de/europe/spain-latest.osm.pbf.md5"

DGT_INVIVE_URLS = [
    "https://nap.dgt.es/datex2/dgt/PredefinedLocationsPublication/tramos_invive/content.xml",
    "http://infocar.dgt.es/datex2/dgt/PredefinedLocationsPublication/tramos_invive/content.xml",
]

MIN_EXPECTED_FIXED = 1000
MIN_EXPECTED_SECTIONS = 30
MIN_EXPECTED_MOBILE_ZONES = 500

CARDINALS = {
    "N": 0, "NORTH": 0,
    "NNE": 22, "NE": 45, "ENE": 68,
    "E": 90, "EAST": 90,
    "ESE": 112, "SE": 135, "SSE": 158,
    "S": 180, "SOUTH": 180,
    "SSW": 202, "SW": 225, "WSW": 248,
    "W": 270, "WEST": 270,
    "WNW": 292, "NW": 315, "NNW": 338,
}


def haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    r = 6_371_000.0
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp = math.radians(lat2 - lat1)
    dl = math.radians(lon2 - lon1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * r * math.asin(min(1.0, math.sqrt(a)))


def initial_bearing_deg(lat1: float, lon1: float, lat2: float, lon2: float) -> int:
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dl = math.radians(lon2 - lon1)
    y = math.sin(dl) * math.cos(p2)
    x = math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dl)
    deg = (math.degrees(math.atan2(y, x)) + 360.0) % 360.0
    return int(round(deg)) % 360


def angle_diff_deg(a: float, b: float) -> float:
    return abs((a - b + 180.0) % 360.0 - 180.0)


def download_file(url: str, dest: Path, timeout: int = 120) -> None:
    req = urllib.request.Request(url, headers={"User-Agent": "PaceNav-Radars-ETL/1.0"})
    with urllib.request.urlopen(req, timeout=timeout) as resp, dest.open("wb") as f:
        while chunk := resp.read(1024 * 256):
            f.write(chunk)


def download_bytes(urls: list[str], timeout: int = 60) -> bytes:
    last_err: Exception | None = None
    for url in urls:
        try:
            req = urllib.request.Request(url, headers={"User-Agent": "PaceNav-Radars-ETL/1.0"})
            with urllib.request.urlopen(req, timeout=timeout) as resp:
                return resp.read()
        except Exception as err:
            print(f"WARN: failed {url}: {err}", file=sys.stderr)
            last_err = err
    raise RuntimeError(f"All URLs failed: {urls}") from last_err


def verify_md5(file_path: Path, md5_path: Path) -> None:
    expected = md5_path.read_text(encoding="utf-8").strip().split()[0].lower()
    h = hashlib.md5()
    with file_path.open("rb") as f:
        while chunk := f.read(1024 * 1024):
            h.update(chunk)
    actual = h.hexdigest().lower()
    if actual != expected:
        raise RuntimeError(f"MD5 mismatch for {file_path}: expected {expected}, got {actual}")


def parse_maxspeed(tags: dict[str, str]) -> int | None:
    raw = tags.get("maxspeed")
    if not raw:
        return None
    token = raw.strip().split(";")[0].strip().lower()
    if token in ("es:motorway", "motorway"):
        return 120
    if token in ("es:trunk", "es:rural"):
        return 90
    if token == "es:urban":
        return 50
    if token.endswith("km/h"):
        token = token[:-4].strip()
    elif token.endswith("mph"):
        try:
            v = int(round(float(token[:-3].strip()) * 1.60934))
            return v if 20 <= v <= 150 else None
        except ValueError:
            return None
    try:
        v = int(round(float(token)))
        return v if 20 <= v <= 150 else None
    except ValueError:
        return None


def parse_direction_tag(raw: str | None) -> tuple[int | None, bool, str | None]:
    """Returns (bearing_deg, is_bidirectional, relative_hint)."""
    if not raw:
        return None, False, None
    val = raw.strip()
    low = val.lower()
    if low == "both":
        return None, True, None
    if low in ("forward", "backward"):
        return None, False, low

    parts = [p.strip() for p in val.replace(",", ";").split(";") if p.strip()]
    angles: list[int] = []
    for p in parts:
        up = p.upper()
        if up in CARDINALS:
            angles.append(CARDINALS[up])
            continue
        try:
            angles.append(int(round(float(p))) % 360)
        except ValueError:
            pass

    if not angles:
        return None, False, None
    if len(angles) == 1:
        return angles[0], False, None
    if max(angle_diff_deg(angles[0], a) for a in angles[1:]) > 60:
        return None, True, None
    return angles[0], False, None


class FilteredOsmHandler(osmium.SimpleHandler):
    def __init__(self) -> None:
        super().__init__()
        self.cameras: dict[int, dict[str, Any]] = {}
        self.nodes: dict[int, tuple[float, float]] = {}
        self.ways: dict[int, dict[str, Any]] = {}
        self.relations: list[dict[str, Any]] = []

    def node(self, n: osmium.osm.Node) -> None:
        if not n.location.valid():
            return
        lat = round(n.location.lat, 6)
        lon = round(n.location.lon, 6)
        self.nodes[n.id] = (lat, lon)
        if n.tags.get("highway") == "speed_camera":
            self.cameras[n.id] = {
                "id": n.id,
                "lat": lat,
                "lon": lon,
                "tags": dict(n.tags),
            }

    def way(self, w: osmium.osm.Way) -> None:
        coords = [(round(nd.lat, 6), round(nd.lon, 6)) for nd in w.nodes if nd.location.valid()]
        if len(coords) >= 2:
            self.ways[w.id] = {
                "coords": coords,
                "node_ids": [nd.ref for nd in w.nodes],
                "tags": dict(w.tags),
            }

    def relation(self, r: osmium.osm.Relation) -> None:
        if r.tags.get("type") != "enforcement":
            return
        members = [(m.type, m.ref, m.role) for m in r.members]
        self.relations.append({
            "id": r.id,
            "tags": dict(r.tags),
            "members": members,
        })


class WayNeighborLookupHandler(osmium.SimpleHandler):
    """Finds parent highway ways containing standalone speed_camera nodes without bearing."""

    def __init__(self, target_camera_ids: set[int]) -> None:
        super().__init__()
        self.targets = target_camera_ids
        self.camera_way_context: dict[int, tuple[int, int, str | None]] = {}
        self.needed_node_ids: set[int] = set()

    def way(self, w: osmium.osm.Way) -> None:
        if "highway" not in w.tags:
            return
        refs = [nd.ref for nd in w.nodes]
        if len(refs) < 2:
            return
        oneway = w.tags.get("oneway")
        for idx, ref in enumerate(refs):
            if ref in self.targets and ref not in self.camera_way_context:
                prev_id = refs[idx - 1] if idx > 0 else ref
                next_id = refs[idx + 1] if idx + 1 < len(refs) else ref
                if prev_id != next_id:
                    self.camera_way_context[ref] = (prev_id, next_id, oneway)
                    self.needed_node_ids.add(prev_id)
                    self.needed_node_ids.add(next_id)


class NodeCoordResolverHandler(osmium.SimpleHandler):
    def __init__(self, needed_ids: set[int]) -> None:
        super().__init__()
        self.needed = needed_ids
        self.coords: dict[int, tuple[float, float]] = {}

    def node(self, n: osmium.osm.Node) -> None:
        if n.id in self.needed and n.location.valid():
            self.coords[n.id] = (round(n.location.lat, 6), round(n.location.lon, 6))


def extract_osm_spain(raw_pbf: Path, work_dir: Path) -> tuple[list[dict[str, Any]], list[dict[str, Any]]]:
    filtered_pbf = work_dir / "spain-radars.osm.pbf"
    subprocess.run(
        [
            "osmium",
            "tags-filter",
            "--overwrite",
            str(raw_pbf),
            "n/highway=speed_camera",
            "r/type=enforcement",
            "-o",
            str(filtered_pbf),
        ],
        check=True,
    )

    h = FilteredOsmHandler()
    h.apply_file(str(filtered_pbf), locations=True, idx="flex_mem")

    sections: list[dict[str, Any]] = []
    section_device_node_ids: set[int] = set()
    camera_bearing_from_rel: dict[int, tuple[int, int | None]] = {}

    for rel in h.relations:
        rtags = rel["tags"]
        enf = rtags.get("enforcement", "").strip().lower()
        rel_maxspeed = parse_maxspeed(rtags)

        by_role: dict[str, list[tuple[str, int]]] = {}
        for m_type, m_ref, m_role in rel["members"]:
            by_role.setdefault(m_role, []).append((m_type, m_ref))

        device_cam_ids = [
            m_ref for m_type, m_ref in by_role.get("device", [])
            if m_type == "n" and m_ref in h.cameras
        ]

        if enf == "average_speed":
            for cid in device_cam_ids:
                section_device_node_ids.add(cid)

            start_coord = None
            end_coord = None
            from_nodes = [m_ref for m_type, m_ref in by_role.get("from", []) if m_type == "n" and m_ref in h.nodes]
            to_nodes = [m_ref for m_type, m_ref in by_role.get("to", []) if m_type == "n" and m_ref in h.nodes]

            if from_nodes and to_nodes:
                start_coord = h.nodes[from_nodes[0]]
                end_coord = h.nodes[to_nodes[0]]
            elif len(device_cam_ids) >= 2:
                start_coord = h.nodes[device_cam_ids[0]]
                end_coord = h.nodes[device_cam_ids[-1]]

            section_ways = [
                h.ways[m_ref]["coords"]
                for m_type, m_ref in by_role.get("section", [])
                if m_type == "w" and m_ref in h.ways
            ]

            length_m = 0.0
            if section_ways:
                for coords in section_ways:
                    for i in range(1, len(coords)):
                        length_m += haversine_m(coords[i - 1][0], coords[i - 1][1], coords[i][0], coords[i][1])
                if start_coord is None:
                    start_coord = section_ways[0][0]
                if end_coord is None:
                    end_coord = section_ways[-1][-1]

            if start_coord and end_coord:
                straight_m = haversine_m(start_coord[0], start_coord[1], end_coord[0], end_coord[1])
                if length_m < 100.0:
                    length_m = straight_m
                if length_m >= 150.0:
                    sec_speed = rel_maxspeed
                    if sec_speed is None:
                        for cid in device_cam_ids:
                            sec_speed = parse_maxspeed(h.cameras[cid]["tags"])
                            if sec_speed is not None:
                                break
                    sections.append({
                        "id": f"osm_r{rel['id']}",
                        "maxSpeed": sec_speed,
                        "sLat": start_coord[0],
                        "sLon": start_coord[1],
                        "eLat": end_coord[0],
                        "eLon": end_coord[1],
                        "bearing": initial_bearing_deg(start_coord[0], start_coord[1], end_coord[0], end_coord[1]),
                        "lengthM": int(round(length_m)),
                    })
            continue

        # Fixed / point enforcement relations
        if enf not in ("", "maxspeed"):
            continue
        if not device_cam_ids:
            continue

        from_nodes = [m_ref for m_type, m_ref in by_role.get("from", []) if m_type == "n" and m_ref in h.nodes]
        to_nodes = [m_ref for m_type, m_ref in by_role.get("to", []) if m_type == "n" and m_ref in h.nodes]
        bearing = None
        if from_nodes and to_nodes:
            fc, tc = h.nodes[from_nodes[0]], h.nodes[to_nodes[0]]
            if haversine_m(fc[0], fc[1], tc[0], tc[1]) >= 2.0:
                bearing = initial_bearing_deg(fc[0], fc[1], tc[0], tc[1])
        elif from_nodes:
            fc = h.nodes[from_nodes[0]]
            dc = h.nodes[device_cam_ids[0]]
            if haversine_m(fc[0], fc[1], dc[0], dc[1]) >= 2.0:
                bearing = initial_bearing_deg(fc[0], fc[1], dc[0], dc[1])

        if bearing is not None:
            for cid in device_cam_ids:
                camera_bearing_from_rel[cid] = (bearing, rel_maxspeed)

    # Identify cameras needing parent way lookup (no relation bearing and no absolute direction tag)
    cams_needing_way: dict[int, str | None] = {}
    for cid, cam in h.cameras.items():
        if cid in section_device_node_ids or cid in camera_bearing_from_rel:
            continue
        bearing, bidir, rel_hint = parse_direction_tag(
            cam["tags"].get("direction") or cam["tags"].get("traffic_signals:direction")
        )
        if not bidir and bearing is None:
            cams_needing_way[cid] = rel_hint

    way_ctx: dict[int, tuple[int, int, str | None]] = {}
    way_node_coords: dict[int, tuple[float, float]] = {}
    if cams_needing_way:
        wl = WayNeighborLookupHandler(set(cams_needing_way.keys()))
        wl.apply_file(str(raw_pbf))
        way_ctx = wl.camera_way_context
        if wl.needed_node_ids:
            nr = NodeCoordResolverHandler(wl.needed_node_ids)
            nr.apply_file(str(raw_pbf))
            way_node_coords = nr.coords

    fixed: list[dict[str, Any]] = []
    for cid, cam in h.cameras.items():
        if cid in section_device_node_ids:
            continue

        tags = cam["tags"]
        max_speed = parse_maxspeed(tags)
        bearing: int | None = None
        bidir = False

        if cid in camera_bearing_from_rel:
            bearing, rel_speed = camera_bearing_from_rel[cid]
            if max_speed is None:
                max_speed = rel_speed
        else:
            bearing, bidir, rel_hint = parse_direction_tag(
                tags.get("direction") or tags.get("traffic_signals:direction")
            )
            if not bidir and bearing is None and cid in way_ctx:
                prev_id, next_id, oneway = way_ctx[cid]
                c_prev = way_node_coords.get(prev_id)
                c_next = way_node_coords.get(next_id)
                if c_prev and c_next and haversine_m(c_prev[0], c_prev[1], c_next[0], c_next[1]) >= 2.0:
                    way_bearing = initial_bearing_deg(c_prev[0], c_prev[1], c_next[0], c_next[1])
                    if rel_hint == "forward":
                        bearing = way_bearing
                    elif rel_hint == "backward":
                        bearing = (way_bearing + 180) % 360
                    elif oneway in ("yes", "1", "true"):
                        bearing = way_bearing
                    elif oneway == "-1":
                        bearing = (way_bearing + 180) % 360

            if not bidir and bearing is None:
                bidir = True

        fixed.append({
            "id": f"osm_n{cid}",
            "lat": cam["lat"],
            "lon": cam["lon"],
            "kind": "SPEED",
            "maxSpeed": max_speed,
            "bearing": bearing,
            "bidir": bidir,
        })

    fixed.sort(key=lambda x: x["id"])
    sections.sort(key=lambda x: x["id"])
    return fixed, sections


def local_name(tag: str) -> str:
    return tag.rsplit("}", 1)[-1] if "}" in tag else tag


def find_first_text(elem: ET.Element, target: str) -> str | None:
    for node in elem.iter():
        if local_name(node.tag) == target and node.text:
            txt = node.text.strip()
            if txt:
                return txt
    return None


def find_child(elem: ET.Element, target: str) -> ET.Element | None:
    for child in elem:
        if local_name(child.tag) == target:
            return child
    return None


def extract_coords_from_tpeg(parent: ET.Element | None) -> tuple[float, float] | None:
    if parent is None:
        return None
    lat_s = find_first_text(parent, "latitude")
    lon_s = find_first_text(parent, "longitude")
    if lat_s is None or lon_s is None:
        return None
    try:
        lat, lon = round(float(lat_s), 6), round(float(lon_s), 6)
        if 27.0 <= lat <= 44.5 and -19.0 <= lon <= 5.0:
            return lat, lon
    except ValueError:
        pass
    return None


def parse_dgt_invive(xml_bytes: bytes) -> tuple[str | None, list[dict[str, Any]]]:
    root = ET.fromstring(xml_bytes)
    pub_time = find_first_text(root, "publicationTime")
    zones: list[dict[str, Any]] = []

    for outer in root.iter():
        if local_name(outer.tag) != "predefinedLocation":
            continue
        loc_id = outer.attrib.get("id")
        if not loc_id:
            continue

        tpeg = None
        ref_linear = None
        for node in outer.iter():
            ln = local_name(node.tag)
            if ln == "tpeglinearLocation" and tpeg is None:
                tpeg = node
            elif ln == "referencePointLinear" and ref_linear is None:
                ref_linear = node

        if tpeg is None:
            continue

        from_coords = extract_coords_from_tpeg(find_child(tpeg, "from"))
        to_coords = extract_coords_from_tpeg(find_child(tpeg, "to"))
        if not from_coords or not to_coords:
            continue

        tpeg_dir = (find_first_text(tpeg, "tpegDirection") or "").lower()
        road = ""
        pk1: float | None = None
        pk2: float | None = None
        dir_rel = ""

        if ref_linear is not None:
            primary = find_child(ref_linear, "referencePointPrimaryLocation")
            secondary = find_child(ref_linear, "referencePointSecondaryLocation")
            if primary is not None:
                road = find_first_text(primary, "roadNumber") or ""
                dir_rel = (find_first_text(primary, "directionRelative") or "").lower()
                d1 = find_first_text(primary, "referencePointDistance")
                if d1:
                    try:
                        pk1 = float(d1)
                    except ValueError:
                        pass
            if secondary is not None:
                d2 = find_first_text(secondary, "referencePointDistance")
                if d2:
                    try:
                        pk2 = float(d2)
                    except ValueError:
                        pass

        straight_m = haversine_m(from_coords[0], from_coords[1], to_coords[0], to_coords[1])
        pk_span_m = abs(pk2 - pk1) if (pk1 is not None and pk2 is not None) else 0.0

        # Plausibility check against collapsed/corrupt DGT stretches
        if straight_m < 50.0:
            continue
        if pk_span_m > 0.0 and straight_m > max(pk_span_m * 2.0, 5000.0):
            continue

        if "both" in tpeg_dir or "both" in dir_rel:
            direction = "BOTH"
        elif "positive" in dir_rel or "creciente" in dir_rel:
            direction = "POS"
        elif "negative" in dir_rel or "decreciente" in dir_rel:
            direction = "NEG"
        else:
            direction = "BOTH"

        length_m = int(round(pk_span_m if pk_span_m >= 100.0 else straight_m))
        zones.append({
            "id": f"dgt_{loc_id}",
            "road": road,
            "sLat": from_coords[0],
            "sLon": from_coords[1],
            "eLat": to_coords[0],
            "eLon": to_coords[1],
            "dir": direction,
            "lengthM": length_m,
            "maxSpeed": None,
        })

    zones.sort(key=lambda z: z["id"])
    return pub_time, zones


def main() -> int:
    work_dir = Path(os.environ.get("WORK_DIR", "/tmp/pacenav-radars-work"))
    out_dir = Path(os.environ.get("OUT_DIR", "out"))
    work_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "v1").mkdir(parents=True, exist_ok=True)

    pbf_path = work_dir / "spain-latest.osm.pbf"
    md5_path = work_dir / "spain-latest.osm.pbf.md5"

    print("Downloading Geofabrik Spain PBF...")
    download_file(GEOFABRIK_PBF_URL, pbf_path, timeout=300)
    download_file(GEOFABRIK_MD5_URL, md5_path, timeout=60)
    verify_md5(pbf_path, md5_path)

    print("Extracting OSM speed cameras & section controls...")
    fixed, sections = extract_osm_spain(pbf_path, work_dir)
    print(f"OSM extracted: fixed={len(fixed)}, sections={len(sections)}")

    print("Downloading DGT INVIVE XML...")
    invive_bytes = download_bytes(DGT_INVIVE_URLS, timeout=90)
    invive_pub_time, mobile_zones = parse_dgt_invive(invive_bytes)
    print(f"DGT INVIVE extracted: mobileZones={len(mobile_zones)} (pub={invive_pub_time})")

    if len(fixed) < MIN_EXPECTED_FIXED:
        raise RuntimeError(f"Aborted: fixed={len(fixed)} < {MIN_EXPECTED_FIXED}")
    if len(sections) < MIN_EXPECTED_SECTIONS:
        raise RuntimeError(f"Aborted: sections={len(sections)} < {MIN_EXPECTED_SECTIONS}")
    if len(mobile_zones) < MIN_EXPECTED_MOBILE_ZONES:
        raise RuntimeError(f"Aborted: mobileZones={len(mobile_zones)} < {MIN_EXPECTED_MOBILE_ZONES}")

    now_iso = datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
    es_payload = {
        "country": "ES",
        "schemaVersion": 1,
        "updatedAt": now_iso,
        "fixed": fixed,
        "sections": sections,
        "mobileZones": mobile_zones,
    }
    raw_json = json.dumps(es_payload, separators=(",", ":"), ensure_ascii=False).encode("utf-8")
    es_gz_path = out_dir / "v1" / "es.json.gz"
    with gzip.GzipFile(filename="", mode="wb", fileobj=es_gz_path.open("wb"), mtime=0) as gz:
        gz.write(raw_json)

    es_bytes = es_gz_path.read_bytes()
    es_sha256 = hashlib.sha256(es_bytes).hexdigest()

    manifest = {
        "schemaVersion": 1,
        "updatedAt": now_iso,
        "countries": {
            "ES": {
                "policy": "FULL",
                "file": "v1/es.json.gz",
                "sha256": es_sha256,
                "bytes": len(es_bytes),
                "sources": {
                    "osmDate": now_iso[:10],
                    "dgtInvivePublicationTime": invive_pub_time,
                },
                "counts": {
                    "fixed": len(fixed),
                    "section": len(sections),
                    "mobileZone": len(mobile_zones),
                },
            },
            "DE": {"policy": "DISABLED"},
            "CH": {"policy": "DISABLED"},
        },
    }
    (out_dir / "manifest.json").write_text(
        json.dumps(manifest, indent=2, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )

    status = {
        "country": "ES",
        "sha256": es_sha256,
        "bytes": len(es_bytes),
        "counts": manifest["countries"]["ES"]["counts"],
        "dgtInvivePublicationTime": invive_pub_time,
        "month": now_iso[:7],
    }
    Path("status.json").write_text(
        json.dumps(status, indent=2, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )

    print(f"Done: es.json.gz={len(es_bytes)} bytes, sha256={es_sha256}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
