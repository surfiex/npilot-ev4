#!/usr/bin/env python3
"""Ultra-lightweight offline Korea OSM full-spec vector map engine for FFSD HUD.

Zero external dependencies (Python stdlib sqlite3 + struct + math only) so it runs natively
on comma 4 AGNOS with ~0.4-1.5 ms/frame CPU and 0% GPU usage.

Backward-compatible with both:
  - Schema v1 (`roads(cell_id, road_class, pts)`, `crosswalks`)
  - Schema v2 Rich (`roads(cell_id, road_class, flags, layer, name, pts)`,
                    `polygons(cell_id, kind, height_m, pts)` [water/parks/2.5D buildings/rivers],
                    `labels(cell_id, kind, lat_e6, lon_e6, name)` [IC/JC, stations, places],
                    `crosswalks`)
"""
from __future__ import annotations

import math
import os
import sqlite3
import struct
import time
from typing import Any

CELL_DEG = 0.01  # default cell size (~1.11 km x ~0.88 km); full/rich DBs use 0.005 (~550m)
DEFAULT_OSM_DB_CANDIDATES: tuple[str, ...] = (
  "/data/media/0/ffsd_korea_roads_full.sqlite",
  "/data/media/0/ffsd_korea_roads.sqlite",
  "/data/params/d/ffsd_korea_roads_full.sqlite",
  "/data/params/d/ffsd_korea_roads.sqlite",
  os.path.join(os.path.dirname(os.path.abspath(__file__)), "hud_assets", "ffsd_korea_roads_full.sqlite"),
  os.path.join(os.path.dirname(os.path.abspath(__file__)), "hud_assets", "ffsd_korea_roads.sqlite"),
)

# Road hierarchy class mapping for Korea major + street-level residential/alley roads
OSM_HIGHWAY_CLASS: dict[str, int] = {
  "motorway": 1,
  "motorway_link": 1,
  "trunk": 2,
  "trunk_link": 2,
  "primary": 3,
  "primary_link": 3,
  "secondary": 4,
  "secondary_link": 4,
  "tertiary": 5,
  "tertiary_link": 5,
  "unclassified": 6,
  "residential": 6,
  "living_street": 7,
  "service": 7,
}

# Polygon & label kind constants (Schema v2 Rich)
POLY_WATER = 1       # closed water body (riverbank, lake, reservoir, sea)
POLY_PARK = 2        # closed park, forest, green area
POLY_BUILDING = 3    # closed 2.5D building footprint (height_m = meters)
POLY_RIVER_LINE = 4  # linear river/canal polyline (height_m = width_m)

LABEL_IC = 1         # motorway_junction (e.g. 양재IC, 판교JC)
LABEL_STATION = 2    # subway / rail station (e.g. 강남역)
LABEL_PLACE = 3      # neighborhood / suburb / landmark


def pack_road_flags(*, oneway: int = 0, lanes: int = 0, bridge: bool = False, tunnel: bool = False) -> int:
  ow = int(oneway) & 0x3
  ln = max(0, min(15, int(lanes)))
  return ow | (ln << 2) | (0x40 if bridge else 0) | (0x80 if tunnel else 0)


def unpack_road_flags(flags: int) -> tuple[int, int, bool, bool]:
  f = int(flags or 0)
  return (f & 0x3), ((f >> 2) & 0xF), bool(f & 0x40), bool(f & 0x80)


def _seg_bearing_dist(lat0: float, lon0: float, lat1: float, lon1: float) -> tuple[float, float]:
  """Return (clockwise compass bearing deg 0..360, distance in meters) from p0 to p1."""
  dn = (lat1 - lat0) * 110540.0
  de = (lon1 - lon0) * 111320.0 * math.cos(math.radians(lat0))
  dist = math.hypot(dn, de)
  if dist < 1e-4:
    return 0.0, 0.0
  return (math.degrees(math.atan2(de, dn)) + 360.0) % 360.0, dist


def _angle_diff_deg(a: float, b: float) -> float:
  """Signed shortest angle difference (a - b) in [-180, 180). Positive = clockwise (right turn)."""
  return ((a - b + 180.0) % 360.0) - 180.0


def _lod_params_for_speed(v_kph: float, road_radius_m: float = 360.0) -> tuple[int, float]:
  if v_kph >= 78.0:
    return 5, max(float(road_radius_m), 440.0)
  if v_kph >= 55.0:
    return 6, float(road_radius_m)
  return 7, min(float(road_radius_m), 330.0)


def cell_coords(lat: float, lon: float, cell_deg: float = CELL_DEG) -> tuple[int, int]:
  return int(math.floor(lat / cell_deg)), int(math.floor(lon / cell_deg))


def pack_cell_id(lat_idx: int, lon_idx: int) -> int:
  return ((lat_idx & 0xFFFFF) << 20) | (lon_idx & 0xFFFFF)


def cell_id_for(lat: float, lon: float, cell_deg: float = CELL_DEG) -> int:
  li, lj = cell_coords(lat, lon, cell_deg)
  return pack_cell_id(li, lj)


def pack_polyline(coords: list[tuple[float, float]]) -> bytes:
  """Pack [(lat, lon), ...] into compact little-endian int32 micro-degree binary."""
  if not coords:
    return b""
  vals: list[int] = []
  for lat, lon in coords:
    vals.append(int(round(lat * 1_000_000.0)))
    vals.append(int(round(lon * 1_000_000.0)))
  return struct.pack(f"<{len(vals)}i", *vals)


def unpack_polyline(blob: bytes) -> list[tuple[float, float]]:
  n = len(blob) // 8
  if n < 2:
    return []
  ints = struct.unpack(f"<{n * 2}i", blob[: n * 8])
  return [(ints[i] * 1e-6, ints[i + 1] * 1e-6) for i in range(0, n * 2, 2)]


def _cells_for_pts(pts: list[tuple[float, float]], cell_deg: float, *, fill_bbox_cap: int = 0) -> set[int]:
  cells: set[int] = set()
  if fill_bbox_cap > 0 and len(pts) >= 3:
    min_lat = min(p[0] for p in pts)
    max_lat = max(p[0] for p in pts)
    min_lon = min(p[1] for p in pts)
    max_lon = max(p[1] for p in pts)
    i0, j0 = cell_coords(min_lat, min_lon, cell_deg)
    i1, j1 = cell_coords(max_lat, max_lon, cell_deg)
    if (i1 - i0 + 1) * (j1 - j0 + 1) <= fill_bbox_cap:
      for ci in range(i0, i1 + 1):
        for cj in range(j0, j1 + 1):
          cells.add(pack_cell_id(ci, cj))
      return cells
  for lat, lon in pts:
    cells.add(cell_id_for(lat, lon, cell_deg))
  for i in range(len(pts) - 1):
    mlat = 0.5 * (pts[i][0] + pts[i + 1][0])
    mlon = 0.5 * (pts[i][1] + pts[i + 1][1])
    cells.add(cell_id_for(mlat, mlon, cell_deg))
  return cells


def write_osm_db(
  db_path: str,
  roads: list[tuple[Any, ...]],
  crosswalks: list[tuple[float, float, int]] | None = None,
  meta: dict[str, str] | None = None,
  *,
  cell_deg: float = CELL_DEG,
  polygons: list[tuple[int, int, list[tuple[float, float]]]] | None = None,
  labels: list[tuple[int, float, float, str]] | None = None,
) -> dict[str, int]:
  """Create an indexed SQLite vector DB (Schema v2 Rich with roads, polygons, labels & crosswalks).

  Each item in `roads` may be either:
    - v1 2-tuple: (road_class, pts)
    - v2 5-tuple: (road_class, flags, layer, name, pts)
  """
  parent = os.path.dirname(os.path.abspath(db_path))
  if parent:
    os.makedirs(parent, exist_ok=True)
  tmp_path = f"{db_path}.tmp"
  if os.path.exists(tmp_path):
    os.remove(tmp_path)

  conn = sqlite3.connect(tmp_path)
  try:
    cur = conn.cursor()
    cur.executescript("""
      PRAGMA journal_mode = OFF;
      PRAGMA synchronous = OFF;
      PRAGMA page_size = 4096;
      CREATE TABLE meta (key TEXT PRIMARY KEY, value TEXT);
      CREATE TABLE roads (
        cell_id INTEGER NOT NULL,
        road_class INTEGER NOT NULL,
        flags INTEGER NOT NULL DEFAULT 0,
        layer INTEGER NOT NULL DEFAULT 0,
        name TEXT NOT NULL DEFAULT '',
        pts BLOB NOT NULL
      );
      CREATE TABLE polygons (
        cell_id INTEGER NOT NULL,
        kind INTEGER NOT NULL,
        height_m INTEGER NOT NULL DEFAULT 0,
        pts BLOB NOT NULL
      );
      CREATE TABLE labels (
        cell_id INTEGER NOT NULL,
        kind INTEGER NOT NULL,
        lat_e6 INTEGER NOT NULL,
        lon_e6 INTEGER NOT NULL,
        name TEXT NOT NULL
      );
      CREATE TABLE crosswalks (
        cell_id INTEGER NOT NULL,
        lat_e6 INTEGER NOT NULL,
        lon_e6 INTEGER NOT NULL,
        bearing_deg INTEGER NOT NULL
      );
    """)

    road_rows_cnt = 0
    batch_r: list[tuple[int, int, int, int, str, bytes]] = []
    for item in roads:
      if len(item) == 2:
        road_cls, pts = item
        flags, layer, name = 0, 0, ""
      else:
        road_cls, flags, layer, name, pts = item
      if len(pts) < 2:
        continue
      blob = pack_polyline(pts)
      for cid in _cells_for_pts(pts, cell_deg):
        batch_r.append((cid, int(road_cls), int(flags), int(layer), str(name or ""), blob))
        road_rows_cnt += 1
      if len(batch_r) >= 40000:
        cur.executemany(
          "INSERT INTO roads(cell_id, road_class, flags, layer, name, pts) VALUES (?, ?, ?, ?, ?, ?)",
          batch_r,
        )
        batch_r.clear()
    if batch_r:
      cur.executemany(
        "INSERT INTO roads(cell_id, road_class, flags, layer, name, pts) VALUES (?, ?, ?, ?, ?, ?)",
        batch_r,
      )
      batch_r.clear()

    poly_cnt = 0
    poly_rows_cnt = 0
    batch_p: list[tuple[int, int, int, bytes]] = []
    for pkind, h_m, pts in (polygons or ()):
      min_v = 2 if pkind == POLY_RIVER_LINE else 3
      if len(pts) < min_v:
        continue
      poly_cnt += 1
      blob = pack_polyline(pts)
      # Buildings index by centroid cell (compact & fast); water/parks span overlapping cells
      if pkind == POLY_BUILDING:
        clat = sum(p[0] for p in pts) / len(pts)
        clon = sum(p[1] for p in pts) / len(pts)
        cids = {cell_id_for(clat, clon, cell_deg)}
      elif pkind in (POLY_WATER, POLY_PARK):
        cids = _cells_for_pts(pts, cell_deg, fill_bbox_cap=36)
      else:
        cids = _cells_for_pts(pts, cell_deg)
      for cid in cids:
        batch_p.append((cid, int(pkind), int(h_m), blob))
        poly_rows_cnt += 1
      if len(batch_p) >= 40000:
        cur.executemany("INSERT INTO polygons(cell_id, kind, height_m, pts) VALUES (?, ?, ?, ?)", batch_p)
        batch_p.clear()
    if batch_p:
      cur.executemany("INSERT INTO polygons(cell_id, kind, height_m, pts) VALUES (?, ?, ?, ?)", batch_p)
      batch_p.clear()

    lbl_rows: list[tuple[int, int, int, int, str]] = []
    for lkind, lat, lon, lname in (labels or ()):
      ln_clean = str(lname or "").strip()
      if not ln_clean:
        continue
      lbl_rows.append((
        cell_id_for(lat, lon, cell_deg),
        int(lkind),
        int(round(lat * 1_000_000.0)),
        int(round(lon * 1_000_000.0)),
        ln_clean[:24],
      ))
    if lbl_rows:
      cur.executemany("INSERT INTO labels(cell_id, kind, lat_e6, lon_e6, name) VALUES (?, ?, ?, ?, ?)", lbl_rows)

    cw_rows: list[tuple[int, int, int, int]] = []
    for lat, lon, brg in (crosswalks or ()):
      cw_rows.append((
        cell_id_for(lat, lon, cell_deg),
        int(round(lat * 1_000_000.0)),
        int(round(lon * 1_000_000.0)),
        int(brg) % 360,
      ))
    if cw_rows:
      cur.executemany("INSERT INTO crosswalks(cell_id, lat_e6, lon_e6, bearing_deg) VALUES (?, ?, ?, ?)", cw_rows)

    cur.execute("CREATE INDEX idx_roads_cell ON roads(cell_id)")
    cur.execute("CREATE INDEX idx_polys_cell ON polygons(cell_id)")
    cur.execute("CREATE INDEX idx_labels_cell ON labels(cell_id)")
    cur.execute("CREATE INDEX idx_cw_cell ON crosswalks(cell_id)")

    m = dict(meta or {})
    m["schema"] = "ffsd_korea_osm_v2_rich"
    m["schema_version"] = "2"
    m["cell_deg"] = str(cell_deg)
    m.setdefault("built_wall", str(int(time.time())))
    m["road_segments"] = str(len(roads))
    m["road_index_rows"] = str(road_rows_cnt)
    m["polygons"] = str(poly_cnt)
    m["polygon_index_rows"] = str(poly_rows_cnt)
    m["labels"] = str(len(lbl_rows))
    m["crosswalks"] = str(len(cw_rows))
    cur.executemany("INSERT OR REPLACE INTO meta(key, value) VALUES (?, ?)", list(m.items()))
    conn.commit()
    cur.execute("VACUUM")
    conn.commit()
  finally:
    conn.close()

  os.replace(tmp_path, db_path)
  return {
    "roads": len(roads),
    "road_rows": road_rows_cnt,
    "polygons": poly_cnt,
    "polygon_rows": poly_rows_cnt,
    "labels": len(lbl_rows),
    "crosswalks": len(cw_rows),
  }


def resolve_osm_db_path(explicit_path: str | None = None) -> str | None:
  cands = []
  if explicit_path:
    cands.append(explicit_path)
  env_p = os.environ.get("FFSD_OSM_DB_PATH", "").strip()
  if env_p:
    cands.append(env_p)
  cands.extend(DEFAULT_OSM_DB_CANDIDATES)
  for p in cands:
    if p and os.path.isfile(p):
      return p
  return None


class FfsdOsmMapReader:
  """Cached spatial-grid reader for full-spec Korea OSM roads, water, parks, 2.5D buildings & labels."""

  def __init__(self, db_path: str | None = None, *, refresh_move_m: float = 28.0) -> None:
    self._explicit_path = db_path
    self._db_path: str | None = None
    self._conn: sqlite3.Connection | None = None
    self._last_probe_mono: float = 0.0
    self._refresh_move_m = max(5.0, float(refresh_move_m))
    self._cache_lat: float = 0.0
    self._cache_lon: float = 0.0
    self._cache_cell: tuple[int, int] | None = None
    # Uniform v2 tuples: (road_class, flags, layer, name, pts)
    self._cached_roads: list[tuple[int, int, int, str, list[tuple[float, float]]]] = []
    self._cached_polys: list[tuple[int, int, list[tuple[float, float]]]] = []
    self._cached_labels: list[tuple[int, float, float, str]] = []
    self._cached_cws: list[tuple[float, float, int]] = []
    self._meta: dict[str, str] = {}
    self._cell_deg: float = CELL_DEG
    self._has_rich_roads: bool = False
    self._has_polygons: bool = False
    self._has_labels: bool = False
    self._ensure_open(force=True)

  @property
  def is_loaded(self) -> bool:
    return self._conn is not None and self._db_path is not None

  @property
  def db_path(self) -> str | None:
    return self._db_path

  @property
  def meta(self) -> dict[str, str]:
    return dict(self._meta)

  def close(self) -> None:
    if self._conn is not None:
      try:
        self._conn.close()
      except Exception:
        pass
      self._conn = None

  def _ensure_open(self, *, force: bool = False) -> bool:
    if self._conn is not None:
      return True
    now = time.monotonic()
    if not force and (now - self._last_probe_mono) < 8.0:
      return False
    self._last_probe_mono = now
    found = resolve_osm_db_path(self._explicit_path)
    if not found:
      return False
    try:
      uri = f"file:{found}?mode=ro"
      conn = sqlite3.connect(uri, uri=True, check_same_thread=False)
      cur = conn.cursor()
      cur.execute("SELECT key, value FROM meta")
      self._meta = {str(k): str(v) for k, v in cur.fetchall()}
      try:
        cd = float(self._meta.get("cell_deg", CELL_DEG))
        self._cell_deg = cd if 0.001 <= cd <= 0.05 else CELL_DEG
      except Exception:
        self._cell_deg = CELL_DEG
      cols = {str(r[1]) for r in cur.execute("PRAGMA table_info(roads)").fetchall()}
      tables = {str(r[0]) for r in cur.execute("SELECT name FROM sqlite_master WHERE type='table'").fetchall()}
      self._has_rich_roads = ("flags" in cols and "layer" in cols and "name" in cols)
      self._has_polygons = ("polygons" in tables)
      self._has_labels = ("labels" in tables)
      self._conn = conn
      self._db_path = found
      self._cache_cell = None
      return True
    except Exception:
      self._conn = None
      self._db_path = None
      return False

  def _refresh_tile_cache(self, lat: float, lon: float) -> None:
    if self._conn is None:
      return
    ci, cj = cell_coords(lat, lon, self._cell_deg)
    if self._cache_cell == (ci, cj):
      dlat_m = (lat - self._cache_lat) * 110540.0
      dlon_m = (lon - self._cache_lon) * 111320.0 * math.cos(math.radians(lat))
      if (dlat_m * dlat_m + dlon_m * dlon_m) < (self._refresh_move_m * self._refresh_move_m):
        return

    cids = [pack_cell_id(ci + di, cj + dj) for di in (-1, 0, 1) for dj in (-1, 0, 1)]
    ph = ",".join("?" for _ in cids)
    cur = self._conn.cursor()

    # 1) Roads (deduplicated by raw BLOB bytes across adjacent cells)
    seen_blobs: set[bytes] = set()
    roads: list[tuple[int, int, int, str, list[tuple[float, float]]]] = []
    if self._has_rich_roads:
      for rcls, flags, layer, name, blob in cur.execute(
        f"SELECT road_class, flags, layer, name, pts FROM roads WHERE cell_id IN ({ph})", cids
      ):
        if blob in seen_blobs:
          continue
        seen_blobs.add(blob)
        pts = unpack_polyline(blob)
        if len(pts) >= 2:
          roads.append((int(rcls), int(flags), int(layer), str(name or ""), pts))
    else:
      for rcls, blob in cur.execute(f"SELECT road_class, pts FROM roads WHERE cell_id IN ({ph})", cids):
        if blob in seen_blobs:
          continue
        seen_blobs.add(blob)
        pts = unpack_polyline(blob)
        if len(pts) >= 2:
          roads.append((int(rcls), 0, 0, "", pts))

    # 2) Polygons: water, parks, linear rivers, 2.5D buildings
    polys: list[tuple[int, int, list[tuple[float, float]]]] = []
    if self._has_polygons:
      seen_p: set[bytes] = set()
      for pkind, h_m, blob in cur.execute(
        f"SELECT kind, height_m, pts FROM polygons WHERE cell_id IN ({ph})", cids
      ):
        if blob in seen_p:
          continue
        seen_p.add(blob)
        pts = unpack_polyline(blob)
        min_v = 2 if int(pkind) == POLY_RIVER_LINE else 3
        if len(pts) >= min_v:
          polys.append((int(pkind), int(h_m), pts))

    # 3) Korean POI / IC / Station labels
    lbls: list[tuple[int, float, float, str]] = []
    if self._has_labels:
      for lkind, lat_e6, lon_e6, lname in cur.execute(
        f"SELECT kind, lat_e6, lon_e6, name FROM labels WHERE cell_id IN ({ph})", cids
      ):
        lbls.append((int(lkind), lat_e6 * 1e-6, lon_e6 * 1e-6, str(lname or "")))

    # 4) Crosswalks
    cws: list[tuple[float, float, int]] = []
    for lat_e6, lon_e6, brg in cur.execute(
      f"SELECT lat_e6, lon_e6, bearing_deg FROM crosswalks WHERE cell_id IN ({ph})", cids
    ):
      cws.append((lat_e6 * 1e-6, lon_e6 * 1e-6, int(brg)))

    self._cached_roads = roads
    self._cached_polys = polys
    self._cached_labels = lbls
    self._cached_cws = cws
    self._cache_cell = (ci, cj)
    self._cache_lat = lat
    self._cache_lon = lon

  def snap_to_road(
    self,
    lat: float,
    lon: float,
    heading_deg: float,
    *,
    v_kph: float = 0.0,
    max_snap_m: float = 18.0,
    max_hdg_diff_deg: float = 42.0,
    hdg_blend: float = 0.85,
  ) -> dict[str, Any]:
    """Map-match raw GPS onto the closest heading- & oneway-compatible OSM road centerline."""
    if not self._ensure_open():
      return {"matched": False, "lat": lat, "lon": lon, "heading_deg": heading_deg, "dist_m": 0.0, "road_cls": 0}
    self._refresh_tile_cache(lat, lon)
    max_cls, _ = _lod_params_for_speed(v_kph)
    cos_lat = math.cos(math.radians(lat))
    m_per_lon = 111320.0 * max(0.1, cos_lat)
    cls_pen = 1.4 if v_kph >= 55.0 else 0.7

    best_score = 1e9
    best_match: tuple[float, float, float, float, int, int, int, bool] | None = None
    for r_idx, (rcls, flags, _layer, _name, pts) in enumerate(self._cached_roads):
      if rcls > max_cls or len(pts) < 2:
        continue
      oneway, _lanes, _br, _tun = unpack_road_flags(flags)
      for i in range(len(pts) - 1):
        lat0, lon0 = pts[i]
        lat1, lon1 = pts[i + 1]
        e0 = (lon0 - lon) * m_per_lon
        n0 = (lat0 - lat) * 110540.0
        e1 = (lon1 - lon) * m_per_lon
        n1 = (lat1 - lat) * 110540.0
        if (
          min(e0, e1) > max_snap_m + 4.0
          or max(e0, e1) < -max_snap_m - 4.0
          or min(n0, n1) > max_snap_m + 4.0
          or max(n0, n1) < -max_snap_m - 4.0
        ):
          continue
        dx = e1 - e0
        dy = n1 - n0
        l2 = dx * dx + dy * dy
        if l2 < 0.25:
          continue
        u = max(0.0, min(1.0, -(e0 * dx + n0 * dy) / l2))
        pe = e0 + u * dx
        pn = n0 + u * dy
        dist = math.hypot(pe, pn)
        if dist > max_snap_m:
          continue
        brg_fwd = (math.degrees(math.atan2(dx, dy)) + 360.0) % 360.0
        brg_rev = (brg_fwd + 180.0) % 360.0
        d_fwd = abs(_angle_diff_deg(brg_fwd, heading_deg))
        d_rev = abs(_angle_diff_deg(brg_rev, heading_deg))
        # Respect real OSM oneway direction (prevents snapping to opposite-direction carriageway!)
        if oneway == 1:
          brg_best, d_hdg, seg_fwd = brg_fwd, d_fwd, True
        elif oneway == 2:
          brg_best, d_hdg, seg_fwd = brg_rev, d_rev, False
        elif d_fwd <= d_rev:
          brg_best, d_hdg, seg_fwd = brg_fwd, d_fwd, True
        else:
          brg_best, d_hdg, seg_fwd = brg_rev, d_rev, False
        if d_hdg > max_hdg_diff_deg:
          continue
        score = dist + 0.14 * d_hdg + cls_pen * (rcls - 1)
        if score < best_score:
          best_score = score
          snap_lat = lat + pn / 110540.0
          snap_lon = lon + pe / m_per_lon
          best_match = (snap_lat, snap_lon, brg_best, dist, rcls, r_idx, i, seg_fwd)

    if best_match is None:
      return {"matched": False, "lat": lat, "lon": lon, "heading_deg": heading_deg, "dist_m": 0.0, "road_cls": 0}

    s_lat, s_lon, brg_b, dist_m, rcls_b, r_idx_b, seg_i_b, seg_fwd_b = best_match
    aligned_hdg = (heading_deg + _angle_diff_deg(brg_b, heading_deg) * max(0.0, min(1.0, hdg_blend))) % 360.0
    return {
      "matched": True,
      "lat": s_lat,
      "lon": s_lon,
      "heading_deg": aligned_hdg,
      "road_bearing_deg": brg_b,
      "dist_m": dist_m,
      "road_cls": rcls_b,
      "road_idx": r_idx_b,
      "seg_idx": seg_i_b,
      "seg_forward": seg_fwd_b,
    }

  def trace_road_corridor(
    self,
    lat: float,
    lon: float,
    heading_deg: float,
    *,
    forward_m: float = 520.0,
    backward_m: float = 120.0,
    v_kph: float = 50.0,
    turn_dir: str = "none",
    turn_at_m: float = 0.0,
    search_radius_m: float = 160.0,
  ) -> list[tuple[float, float]]:
    """Trace a continuous, real connected OSM road corridor passing through the road nearest (lat, lon)."""
    if not self._ensure_open():
      return []
    snap = self.snap_to_road(
      lat, lon, heading_deg,
      v_kph=v_kph, max_snap_m=search_radius_m, max_hdg_diff_deg=85.0, hdg_blend=1.0,
    )
    if not snap.get("matched"):
      return []

    def _walk(
      start_lat: float,
      start_lon: float,
      start_brg: float,
      r_idx: int,
      seg_idx: int,
      forward_on_way: bool,
      target_m: float,
      desired_turn: str = "none",
      desired_turn_m: float = 0.0,
      is_reverse_walk: bool = False,
    ) -> list[tuple[float, float]]:
      out: list[tuple[float, float]] = [(start_lat, start_lon)]
      visited: set[bytes] = set()
      rcls0, _fl0, _ly0, nm0, pts0 = self._cached_roads[r_idx]
      cur_cls = rcls0
      cur_name = str(nm0 or "")
      visited.add(pack_polyline(pts0))
      tail = list(pts0[seg_idx + 1 :]) if forward_on_way else list(reversed(pts0[: seg_idx + 1]))
      accum = 0.0
      cur_brg = start_brg
      turned = False

      def _consume(vlist: list[tuple[float, float]]) -> None:
        nonlocal accum, cur_brg
        for v in vlist:
          prev = out[-1]
          b, d = _seg_bearing_dist(prev[0], prev[1], v[0], v[1])
          if d < 0.35:
            continue
          if accum + d > target_m and d > 1.0:
            frac = max(0.0, (target_m - accum) / d)
            v_clip = (prev[0] + (v[0] - prev[0]) * frac, prev[1] + (v[1] - prev[1]) * frac)
            out.append(v_clip)
            accum = target_m
            cur_brg = b
            return
          out.append(v)
          accum += d
          cur_brg = b

      _consume(tail)

      for _ in range(32):
        if accum >= target_m - 1.0:
          break
        end_lat, end_lon = out[-1]
        self._refresh_tile_cache(end_lat, end_lon)
        cos_l = math.cos(math.radians(end_lat))
        m_lon = 111320.0 * max(0.1, cos_l)

        best_c: tuple[float, int, str, list[tuple[float, float]], bytes, bool] | None = None
        want_turn_now = (not turned) and (desired_turn in ("left", "right")) and (accum >= desired_turn_m)
        for cand_cls, cand_flags, _cly, cnm, cand_pts in self._cached_roads:
          if len(cand_pts) < 2:
            continue
          bkey = pack_polyline(cand_pts)
          if bkey in visited:
            continue
          ow_c, _, _, _ = unpack_road_flags(cand_flags)
          cand_name = str(cnm or "")
          same_name_bonus = -24.0 if (cur_name and cand_name == cur_name) else 0.0
          for vi, (vlat, vlon) in enumerate(cand_pts):
            de = (vlon - end_lon) * m_lon
            dn = (vlat - end_lat) * 110540.0
            if de * de + dn * dn > 81.0:
              continue
            branches: list[list[tuple[float, float]]] = []
            # Allow legally directed branches (flipped during backward walk!)
            allow_fwd = (ow_c != 2) if not is_reverse_walk else (ow_c != 1)
            allow_rev = (ow_c != 1) if not is_reverse_walk else (ow_c != 2)
            if allow_fwd and vi < len(cand_pts) - 1:
              branches.append(list(cand_pts[vi + 1 :]))
            if allow_rev and vi > 0:
              branches.append(list(reversed(cand_pts[:vi])))
            for br_pts in branches:
              if not br_pts:
                continue
              nb, nd = _seg_bearing_dist(end_lat, end_lon, br_pts[0][0], br_pts[0][1])
              if nd < 0.8 and len(br_pts) >= 2:
                nb, nd = _seg_bearing_dist(end_lat, end_lon, br_pts[1][0], br_pts[1][1])
              if nd < 0.5:
                continue
              da = _angle_diff_deg(nb, cur_brg)
              if want_turn_now:
                if desired_turn == "left" and (-130.0 <= da <= -42.0):
                  sc = abs(da + 90.0) + 5.0 * abs(cand_cls - cur_cls) - 200.0
                  did_turn = True
                elif desired_turn == "right" and (42.0 <= da <= 130.0):
                  sc = abs(da - 90.0) + 5.0 * abs(cand_cls - cur_cls) - 200.0
                  did_turn = True
                elif abs(da) <= 48.0:
                  sc = 1.4 * abs(da) + 7.0 * abs(cand_cls - cur_cls) + 2.0 * cand_cls + same_name_bonus
                  did_turn = False
                else:
                  continue
              else:
                if abs(da) > 48.0:
                  continue
                sc = 1.6 * abs(da) + 8.0 * abs(cand_cls - cur_cls) + 2.5 * cand_cls + same_name_bonus
                did_turn = False
              if best_c is None or sc < best_c[0]:
                best_c = (sc, cand_cls, cand_name, br_pts, bkey, did_turn)

        if best_c is None:
          break
        _, cur_cls, next_name, next_pts, next_key, did_t = best_c
        if next_name:
          cur_name = next_name
        visited.add(next_key)
        if did_t:
          turned = True
        _consume(next_pts)
      return out

    s_lat = float(snap["lat"])
    s_lon = float(snap["lon"])
    s_brg = float(snap["road_bearing_deg"])
    r_i = int(snap["road_idx"])
    seg_i = int(snap["seg_idx"])
    seg_f = bool(snap["seg_forward"])

    fwd_pts = _walk(s_lat, s_lon, s_brg, r_i, seg_i, seg_f, forward_m, turn_dir, turn_at_m, is_reverse_walk=False)
    snap_b = self.snap_to_road(s_lat, s_lon, s_brg, v_kph=v_kph, max_snap_m=15.0, max_hdg_diff_deg=45.0, hdg_blend=1.0)
    if backward_m > 5.0 and snap_b.get("matched"):
      bwd_pts = _walk(
        s_lat, s_lon, (s_brg + 180.0) % 360.0,
        int(snap_b["road_idx"]), int(snap_b["seg_idx"]), not bool(snap_b["seg_forward"]),
        backward_m, is_reverse_walk=True,
      )
      return list(reversed(bwd_pts[1:])) + fwd_pts
    return fwd_pts

  def query_local(
    self,
    lat: float,
    lon: float,
    heading_deg: float,
    *,
    v_kph: float = 0.0,
    road_radius_m: float = 360.0,
    crosswalk_max_x: float = 60.0,
    max_roads: int = 145,
    max_buildings: int = 110,
    snap: bool = True,
  ) -> dict[str, Any]:
    """Return full-spec local OSM roads, water, parks, 2.5D buildings, labels & crosswalks."""
    empty = {
      "loaded": False, "roads": [], "water": [], "parks": [], "buildings": [], "labels": [],
      "crosswalks": [], "snapped": False, "snap_lat": lat, "snap_lon": lon, "snap_hdg": heading_deg,
    }
    if not self._ensure_open():
      return empty
    if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0) or (abs(lat) < 1.0 and abs(lon) < 1.0):
      empty["loaded"] = True
      return empty

    self._refresh_tile_cache(lat, lon)
    max_cls, r_lim = _lod_params_for_speed(v_kph, road_radius_m)

    eff_lat, eff_lon, eff_hdg = lat, lon, heading_deg
    snapped = False
    if snap:
      sm = self.snap_to_road(lat, lon, heading_deg, v_kph=v_kph)
      if sm.get("matched"):
        eff_lat = float(sm["lat"])
        eff_lon = float(sm["lon"])
        eff_hdg = float(sm["heading_deg"])
        snapped = True

    cos_lat = math.cos(math.radians(eff_lat))
    m_per_lon = 111320.0 * cos_lat
    hdg_rad = math.radians(eff_hdg)
    sin_h = math.sin(hdg_rad)
    cos_h = math.cos(hdg_rad)

    # 1) Roads with full attributes (lanes, bridge, tunnel, layer, oneway, name)
    local_roads: list[dict[str, Any]] = []
    road_name_cands: list[tuple[int, float, float, str]] = []
    seen_rnames: set[str] = set()
    ext = r_lim + 160.0
    for rcls, flags, layer, rname, pts in self._cached_roads:
      if rcls > max_cls:
        continue
      out_pts: list[tuple[float, float]] = []
      min_f = min_r = 1e9
      max_f = max_r = -1e9
      for plat, plon in pts:
        de = (plon - eff_lon) * m_per_lon
        dn = (plat - eff_lat) * 110540.0
        fwd = dn * cos_h + de * sin_h
        right = -dn * sin_h + de * cos_h
        if fwd < min_f:
          min_f = fwd
        if fwd > max_f:
          max_f = fwd
        if right < min_r:
          min_r = right
        if right > max_r:
          max_r = right
        out_pts.append((fwd, right))
      # Polyline bbox overlap test (keeps long straight highway/bridge spans crossing viewport!)
      if max_f < -120.0 or min_f > r_lim or max_r < -r_lim or min_r > r_lim:
        continue
      ow, lanes, is_br, is_tun = unpack_road_flags(flags)
      clipped: list[tuple[float, float]] = []
      for i in range(len(out_pts) - 1):
        f0, r0 = out_pts[i]
        f1, r1 = out_pts[i + 1]
        seg_vis = (
          max(f0, f1) >= -160.0
          and min(f0, f1) <= ext
          and max(r0, r1) >= -ext
          and min(r0, r1) <= ext
        )
        if seg_vis:
          if not clipped:
            clipped.append((f0, r0))
          clipped.append((f1, r1))
        elif clipped:
          if len(clipped) >= 2:
            local_roads.append({
              "cls": rcls, "pts": clipped, "lanes": lanes,
              "bridge": is_br, "tunnel": is_tun, "layer": layer, "oneway": ow, "name": rname,
            })
          clipped = []
      if len(clipped) >= 2:
        local_roads.append({
          "cls": rcls, "pts": clipped, "lanes": lanes,
          "bridge": is_br, "tunnel": is_tun, "layer": layer, "oneway": ow, "name": rname,
        })
      if rname and rcls <= 4 and rname not in seen_rnames:
        # Sample midpoint of road (or segment interpolation for 2-pt straight highways)
        if len(out_pts) == 2:
          mid_f = 0.5 * (out_pts[0][0] + out_pts[1][0])
          mid_r = 0.5 * (out_pts[0][1] + out_pts[1][1])
        else:
          mid_f, mid_r = out_pts[len(out_pts) // 2]
        if 35.0 <= mid_f <= 240.0 and -160.0 <= mid_r <= 160.0:
          seen_rnames.add(rname)
          road_name_cands.append((rcls, mid_f, mid_r, rname))

    if len(local_roads) > max_roads:
      local_roads.sort(key=lambda r: (r["cls"], -len(r["pts"])))
      local_roads = local_roads[:max_roads]

    # 2) Water bodies, Parks, Linear Rivers & 2.5D Buildings (speed-adaptive building LOD!)
    local_water: list[dict[str, Any]] = []
    local_parks: list[dict[str, Any]] = []
    bldg_cands: list[tuple[float, dict[str, Any]]] = []
    show_buildings = (v_kph < 75.0)
    bldg_rad = 240.0 if v_kph < 50.0 else 210.0

    for pkind, h_m, pts in self._cached_polys:
      if pkind == POLY_BUILDING and not show_buildings:
        continue
      # Fast centroid reject for buildings (saves 90% work!)
      if pkind == POLY_BUILDING:
        p0 = pts[0]
        de0 = (p0[1] - eff_lon) * m_per_lon
        dn0 = (p0[0] - eff_lat) * 110540.0
        f0 = dn0 * cos_h + de0 * sin_h
        r0 = -dn0 * sin_h + de0 * cos_h
        if f0 < -45.0 or f0 > bldg_rad or abs(r0) > bldg_rad:
          continue
      out_p: list[tuple[float, float]] = []
      sum_f = 0.0
      sum_r = 0.0
      p_min_f = p_min_r = 1e9
      p_max_f = p_max_r = -1e9
      lim_p = bldg_rad if pkind == POLY_BUILDING else (r_lim + 120.0)
      for plat, plon in pts:
        de = (plon - eff_lon) * m_per_lon
        dn = (plat - eff_lat) * 110540.0
        fwd = dn * cos_h + de * sin_h
        right = -dn * sin_h + de * cos_h
        if fwd < p_min_f:
          p_min_f = fwd
        if fwd > p_max_f:
          p_max_f = fwd
        if right < p_min_r:
          p_min_r = right
        if right > p_max_r:
          p_max_r = right
        out_p.append((fwd, right))
        sum_f += fwd
        sum_r += right
      if p_max_f < -120.0 or p_min_f > lim_p or p_max_r < -lim_p or p_min_r > lim_p:
        continue
      if pkind == POLY_WATER or pkind == POLY_RIVER_LINE:
        local_water.append({"kind": pkind, "w_m": h_m, "pts": out_p})
      elif pkind == POLY_PARK:
        local_parks.append({"pts": out_p})
      elif pkind == POLY_BUILDING and len(out_p) >= 3:
        cf = sum_f / len(out_p)
        cr = sum_r / len(out_p)
        dist2 = (cf - 45.0) * (cf - 45.0) + cr * cr
        bldg_cands.append((dist2, {"h_m": max(4, h_m), "cx_f": cf, "cy_r": cr, "pts": out_p}))

    local_buildings: list[dict[str, Any]] = []
    if bldg_cands:
      bldg_cands.sort(key=lambda x: x[0])
      # Painter's order: draw farthest buildings first so nearer towers cleanly occlude behind ones!
      picked = [item[1] for item in bldg_cands[:max_buildings]]
      picked.sort(key=lambda b: b["cx_f"], reverse=True)
      local_buildings = picked

    # 3) Upright Korean Labels (IC/JC > Stations > Places > Named Major Roads)
    local_labels: list[dict[str, Any]] = []
    seen_lnames: set[str] = set()
    for lkind, llat, llon, lname in self._cached_labels:
      if not lname or lname in seen_lnames:
        continue
      de = (llon - eff_lon) * m_per_lon
      dn = (llat - eff_lat) * 110540.0
      fwd = dn * cos_h + de * sin_h
      right = -dn * sin_h + de * cos_h
      if 15.0 <= fwd <= 320.0 and -210.0 <= right <= 210.0:
        seen_lnames.add(lname)
        local_labels.append({"kind": lkind, "fwd": fwd, "right": right, "name": lname})
    local_labels.sort(key=lambda x: (x["kind"], abs(x["right"]) + abs(x["fwd"] - 110.0)))
    # Add up to 3 major road names if space permits
    road_name_cands.sort(key=lambda x: (x[0], abs(x[2]) + abs(x[1] - 115.0)))
    for _rc, mf, mr, rnm in road_name_cands[:4]:
      if rnm not in seen_lnames:
        seen_lnames.add(rnm)
        local_labels.append({"kind": 4, "fwd": mf, "right": mr, "name": rnm})
    local_labels = local_labels[:12]

    # 4) Crosswalks on ego corridor
    local_cws: list[dict[str, Any]] = []
    for clat, clon, _brg in self._cached_cws:
      de = (clon - eff_lon) * m_per_lon
      dn = (clat - eff_lat) * 110540.0
      fwd = dn * cos_h + de * sin_h
      right = -dn * sin_h + de * cos_h
      if 4.0 <= fwd <= crosswalk_max_x and abs(right) <= 5.8:
        if any(abs(c["x"] - fwd) < 5.0 for c in local_cws):
          continue
        local_cws.append({
          "x": fwd,
          "len_m": 4.2,
          "y_min": max(-6.2, right - 5.2),
          "y_max": min(6.2, right + 5.2),
          "source": "osm",
        })
    local_cws.sort(key=lambda c: c["x"])

    return {
      "loaded": True,
      "roads": local_roads,
      "water": local_water[:48],
      "parks": local_parks[:48],
      "buildings": local_buildings,
      "labels": local_labels,
      "crosswalks": local_cws[:4],
      "snapped": snapped,
      "snap_lat": eff_lat,
      "snap_lon": eff_lon,
      "snap_hdg": eff_hdg,
    }


def _point_to_polyline_dist_m(
  lat: float,
  lon: float,
  coords: list[tuple[float, float]],
) -> float:
  """Shortest Euclidean distance in meters from (lat, lon) to a (lat, lon) polyline."""
  if not coords:
    return 1e9
  m_per_lon = 111320.0 * max(0.1, math.cos(math.radians(lat)))
  if len(coords) == 1:
    return math.hypot((coords[0][1] - lon) * m_per_lon, (coords[0][0] - lat) * 110540.0)
  best = 1e9
  for i in range(len(coords) - 1):
    lat0, lon0 = coords[i]
    lat1, lon1 = coords[i + 1]
    e0 = (lon0 - lon) * m_per_lon
    n0 = (lat0 - lat) * 110540.0
    e1 = (lon1 - lon) * m_per_lon
    n1 = (lat1 - lat) * 110540.0
    dx = e1 - e0
    dy = n1 - n0
    l2 = dx * dx + dy * dy
    if l2 < 1e-4:
      d = math.hypot(e0, n0)
    else:
      u = max(0.0, min(1.0, -(e0 * dx + n0 * dy) / l2))
      d = math.hypot(e0 + u * dx, n0 + u * dy)
    if d < best:
      best = d
  return best


class RealCarMapMatcher:
  """5-Stage Real-Car GPS Road Matching & Dead-Reckoning Engine (0% GPU, <0.5 ms CPU).

  Stage 1: Multi-source GNSS fusion (EV4 CAN 0x206 primary + comma 4 gpsLocationExternal/gpsLocation
           fallback) with horizontalAccuracy gating, tunnel-freeze detection, and multipath spike rejection.
  Stage 2: Low-speed / standstill heading freeze (<7 km/h) eliminating compass spin at traffic lights.
  Stage 3: 15 Hz kinematic + road-locked dead-reckoning (EV4 wheel speed + live curvature) for
           silky inter-fix motion and curved tunnel / underpass survival (up to 5 km / 180 s).
  Stage 4: HMM-style multi-factor road scoring combining perpendicular distance, OSM oneway direction,
           Sticky Road Lock with topological continuity & switch hysteresis, CarrotNavi/TMAP active
           route prior, and EV4 ADASIS road-class / tunnel / layer weighting.
  Stage 5: Smooth tunnel-exit re-acquisition blending & live diagnostics for HUD/Studio.
  """

  _CONTROLLED_ACCESS_LABELS = ("고속도로", "자동차전용", "IC·JC 램프")

  def __init__(self, reader: FfsdOsmMapReader | None) -> None:
    self._reader = reader
    self.reset()

  def reset(self) -> None:
    self._initialized: bool = False
    self._pos_lat: float = 0.0
    self._pos_lon: float = 0.0
    self._hdg_deg: float | None = None
    self._last_mono: float = 0.0
    self._last_fix_mono: float = 0.0
    self._last_raw_pt: tuple[float, float] | None = None
    self._last_raw_move_mono: float = 0.0
    self._dr_dist_m: float = 0.0
    self._in_dr: bool = False
    # Sticky lock state
    self._locked_sig: bytes | None = None
    self._locked_cls: int = 0
    self._locked_name: str = ""
    self._locked_endpoints: tuple[tuple[float, float], tuple[float, float]] | None = None
    self._locked_seg_fwd: bool = True
    self._switch_cand_sig: bytes | None = None
    self._switch_streak: int = 0
    # Multipath spike / relocation guard
    self._spike_cand: tuple[float, float] | None = None
    self._spike_streak: int = 0
    # Last diagnostics
    self.last_diag: dict[str, Any] = {
      "matched": False, "mode": "idle", "source": "none",
      "road_name": "", "road_cls": 0, "dist_m": 0.0, "dr_m": 0.0,
      "lat": 0.0, "lon": 0.0, "hdg_deg": 0.0, "in_tunnel": False,
    }

  def _is_valid_coord(self, lat: float, lon: float) -> bool:
    return (
      math.isfinite(lat)
      and math.isfinite(lon)
      and -85.0 <= lat <= 85.0
      and -180.0 <= lon <= 180.0
      and (abs(lat) > 1.0 or abs(lon) > 1.0)
    )

  def _dist_m(self, lat0: float, lon0: float, lat1: float, lon1: float) -> float:
    m_lon = 111320.0 * max(0.1, math.cos(math.radians(0.5 * (lat0 + lat1))))
    return math.hypot((lon1 - lon0) * m_lon, (lat1 - lat0) * 110540.0)

  def _advance_kinematic(
    self,
    lat: float,
    lon: float,
    hdg_deg: float,
    v_ms: float,
    curvature: float,
    dt: float,
  ) -> tuple[float, float, float]:
    step_m = max(0.0, v_ms) * dt
    # openpilot curvature > 0 = left turn -> compass heading (CW from North) decreases!
    d_hdg = -math.degrees(max(0.0, v_ms) * curvature * dt)
    mid_hdg = (hdg_deg + 0.5 * d_hdg) % 360.0
    rad = math.radians(mid_hdg)
    dn = step_m * math.cos(rad)
    de = step_m * math.sin(rad)
    m_lon = 111320.0 * max(0.1, math.cos(math.radians(lat)))
    n_lat = lat + dn / 110540.0
    n_lon = lon + de / m_lon
    n_hdg = (hdg_deg + d_hdg) % 360.0
    return n_lat, n_lon, n_hdg

  def _are_connected(
    self,
    pts_a_ends: tuple[tuple[float, float], tuple[float, float]] | None,
    pts_b: list[tuple[float, float]],
    tol_m: float = 14.0,
  ) -> bool:
    if pts_a_ends is None or len(pts_b) < 2:
      return False
    b_ends = (pts_b[0], pts_b[-1])
    for ea in pts_a_ends:
      for eb in b_ends:
        if self._dist_m(ea[0], ea[1], eb[0], eb[1]) <= tol_m:
          return True
    return False

  def _score_and_lock(
    self,
    pred_lat: float,
    pred_lon: float,
    pred_hdg: float,
    *,
    v_kph: float,
    search_r: float,
    route_coords: list[tuple[float, float]] | None,
    adasis_road_type: str,
    adasis_tunnel_active: bool,
    is_fresh_fix: bool,
    dr_mode: bool = False,
  ) -> dict[str, Any] | None:
    if self._reader is None or not self._reader._ensure_open():
      return None
    self._reader._refresh_tile_cache(pred_lat, pred_lon)
    cached_roads = self._reader._cached_roads
    if not cached_roads:
      return None

    max_cls, _ = _lod_params_for_speed(v_kph)
    # In tunnels or low speed, allow full road hierarchy so underground passages aren't skipped
    if adasis_tunnel_active or dr_mode:
      max_cls = max(max_cls, 6)

    cos_lat = math.cos(math.radians(pred_lat))
    m_per_lon = 111320.0 * max(0.1, cos_lat)
    is_controlled = adasis_road_type in self._CONTROLLED_ACCESS_LABELS
    cls_w = 1.15 if v_kph >= 55.0 else 0.45
    has_route = bool(route_coords and len(route_coords) >= 2)
    max_hdg_diff = 58.0 if not dr_mode else 48.0

    best_cand: dict[str, Any] | None = None
    locked_cand: dict[str, Any] | None = None

    for r_idx, (rcls, flags, layer, rname, pts) in enumerate(cached_roads):
      if rcls > max_cls or len(pts) < 2:
        continue
      oneway, _lanes, is_br, is_tun = unpack_road_flags(flags)
      # Fast road bbox reject before scanning segments
      min_lat = min(p[0] for p in pts)
      max_lat = max(p[0] for p in pts)
      min_lon = min(p[1] for p in pts)
      max_lon = max(p[1] for p in pts)
      pad_lat = (search_r + 12.0) / 110540.0
      pad_lon = (search_r + 12.0) / m_per_lon
      if pred_lat < min_lat - pad_lat or pred_lat > max_lat + pad_lat or pred_lon < min_lon - pad_lon or pred_lon > max_lon + pad_lon:
        continue

      # Find closest heading- & oneway-compatible segment on this road
      seg_best: tuple[float, float, float, float, float, int, bool] | None = None
      for i in range(len(pts) - 1):
        lat0, lon0 = pts[i]
        lat1, lon1 = pts[i + 1]
        e0 = (lon0 - pred_lon) * m_per_lon
        n0 = (lat0 - pred_lat) * 110540.0
        e1 = (lon1 - pred_lon) * m_per_lon
        n1 = (lat1 - pred_lat) * 110540.0
        if (
          min(e0, e1) > search_r + 4.0
          or max(e0, e1) < -search_r - 4.0
          or min(n0, n1) > search_r + 4.0
          or max(n0, n1) < -search_r - 4.0
        ):
          continue
        dx = e1 - e0
        dy = n1 - n0
        l2 = dx * dx + dy * dy
        if l2 < 0.25:
          continue
        u = max(0.0, min(1.0, -(e0 * dx + n0 * dy) / l2))
        pe = e0 + u * dx
        pn = n0 + u * dy
        dist = math.hypot(pe, pn)
        if dist > search_r:
          continue
        brg_fwd = (math.degrees(math.atan2(dx, dy)) + 360.0) % 360.0
        brg_rev = (brg_fwd + 180.0) % 360.0
        d_fwd = abs(_angle_diff_deg(brg_fwd, pred_hdg))
        d_rev = abs(_angle_diff_deg(brg_rev, pred_hdg))
        if oneway == 1:
          brg_b, d_hdg, seg_fwd = brg_fwd, d_fwd, True
        elif oneway == 2:
          brg_b, d_hdg, seg_fwd = brg_rev, d_rev, False
        elif d_fwd <= d_rev:
          brg_b, d_hdg, seg_fwd = brg_fwd, d_fwd, True
        else:
          brg_b, d_hdg, seg_fwd = brg_rev, d_rev, False
        if d_hdg > max_hdg_diff:
          continue
        local_cost = dist + 0.16 * d_hdg
        if seg_best is None or local_cost < seg_best[0]:
          s_lat = pred_lat + pn / 110540.0
          s_lon = pred_lon + pe / m_per_lon
          seg_best = (local_cost, dist, d_hdg, s_lat, s_lon, brg_b, seg_fwd)

      if seg_best is None:
        continue

      local_cost, dist, d_hdg, s_lat, s_lon, brg_b, seg_fwd = seg_best
      sig = pack_polyline(pts)

      # Factor A: Sticky Road Lock + Topological Continuity
      is_same_road = (self._locked_sig is not None and sig == self._locked_sig)
      is_connected = False
      if is_same_road:
        sticky_cost = -6.5
      elif self._locked_sig is not None:
        same_nm = bool(self._locked_name and rname and rname == self._locked_name and abs(rcls - self._locked_cls) <= 1)
        topo_conn = self._are_connected(self._locked_endpoints, pts, tol_m=14.0) and d_hdg <= 48.0
        if same_nm or topo_conn:
          is_connected = True
          sticky_cost = -4.8
        else:
          sticky_cost = 4.5
      else:
        sticky_cost = 0.0

      # Factor B: Active CarrotNavi / TMAP Route Prior
      route_cost = 0.0
      if has_route and route_coords is not None:
        d_rt = _point_to_polyline_dist_m(s_lat, s_lon, route_coords)
        if d_rt <= 10.0:
          route_cost = -5.5
        elif d_rt <= 22.0:
          route_cost = -2.0

      # Factor C: EV4 Stock CAN ADASIS Road-Class & Tunnel/Bridge Layer Weighting
      adasis_cost = 0.0
      if is_controlled:
        if rcls in (1, 2):
          adasis_cost -= 5.0
        elif rcls >= 5:
          adasis_cost += 11.0
      if adasis_tunnel_active:
        if is_tun or layer < 0:
          adasis_cost -= 7.0
        elif is_br or layer > 0:
          adasis_cost += 9.0
      else:
        if is_tun or layer < 0:
          adasis_cost += 6.0

      # Factor D: Road hierarchy tie-breaker
      class_cost = cls_w * (rcls - 1)
      total_cost = local_cost + sticky_cost + route_cost + adasis_cost + class_cost

      cand = {
        "cost": total_cost,
        "dist_m": dist,
        "d_hdg": d_hdg,
        "lat": s_lat,
        "lon": s_lon,
        "bearing": brg_b,
        "sig": sig,
        "cls": rcls,
        "name": rname,
        "endpoints": (pts[0], pts[-1]),
        "seg_fwd": seg_fwd,
        "is_same": is_same_road,
        "is_connected": is_connected,
        "is_tunnel": bool(is_tun or layer < 0),
        "r_idx": r_idx,
      }
      if is_same_road:
        locked_cand = cand
      if best_cand is None or total_cost < best_cand["cost"]:
        best_cand = cand

    if best_cand is None:
      return None

    # Switch hysteresis: prevent 1-tick GPS bounce onto an unconnected parallel frontage road!
    chosen = best_cand
    if (
      self._locked_sig is not None
      and locked_cand is not None
      and not best_cand["is_same"]
      and not best_cand["is_connected"]
      and locked_cand["dist_m"] <= 16.0
    ):
      if dr_mode:
        # In pure dead-reckoning, never jump sideways to an unconnected road!
        chosen = locked_cand
      elif is_fresh_fix:
        if self._switch_cand_sig == best_cand["sig"]:
          self._switch_streak += 1
        else:
          self._switch_cand_sig = best_cand["sig"]
          self._switch_streak = 1
        if self._switch_streak < 2:
          chosen = locked_cand
        else:
          self._switch_streak = 0
          self._switch_cand_sig = None
      else:
        chosen = locked_cand
    else:
      self._switch_streak = 0
      self._switch_cand_sig = None

    self._locked_sig = chosen["sig"]
    self._locked_cls = int(chosen["cls"])
    self._locked_name = str(chosen["name"] or "")
    self._locked_endpoints = chosen["endpoints"]
    self._locked_seg_fwd = bool(chosen["seg_fwd"])
    return chosen

  def update(
    self,
    *,
    now_mono: float,
    v_kph: float,
    curvature: float = 0.0,
    ev4_gps_valid: bool = False,
    ev4_gps_frozen: bool = False,
    ev4_lat: float = 0.0,
    ev4_lon: float = 0.0,
    ev4_hdg_deg: float | None = None,
    ext_gps_valid: bool = False,
    ext_lat: float = 0.0,
    ext_lon: float = 0.0,
    ext_hdg_deg: float | None = None,
    ext_accuracy_m: float = 99.0,
    ext_source: str = "ublox_ext",
    route_coords: list[tuple[float, float]] | None = None,
    adasis_road_type: str = "",
    adasis_tunnel_active: bool = False,
  ) -> dict[str, Any]:
    """Run all 5 real-car map-matching stages and return stabilized road-locked pose + diagnostics."""
    dt = (now_mono - self._last_mono) if self._last_mono > 0.0 else 0.067
    if dt <= 0.0 or dt > 2.0:
      dt = 0.067
    self._last_mono = now_mono
    v_ms = max(0.0, float(v_kph)) / 3.6

    # ------------------------------------------------------------------
    # STAGE 1: Multi-Source GNSS Selection (EV4 CAN 0x206 -> comma 4 u-blox)
    # ------------------------------------------------------------------
    ev4_ok = bool(ev4_gps_valid and not ev4_gps_frozen and self._is_valid_coord(ev4_lat, ev4_lon))
    ext_ok = bool(ext_gps_valid and self._is_valid_coord(ext_lat, ext_lon) and ext_accuracy_m <= 45.0)

    raw_source = "none"
    raw_lat = 0.0
    raw_lon = 0.0
    raw_hdg: float | None = None
    raw_acc_m = 8.0

    if ev4_ok:
      raw_source = "ev4_can"
      raw_lat, raw_lon = float(ev4_lat), float(ev4_lon)
      raw_hdg = float(ev4_hdg_deg) % 360.0 if (ev4_hdg_deg is not None and math.isfinite(ev4_hdg_deg)) else None
      raw_acc_m = 6.0
    elif ext_ok:
      raw_source = str(ext_source or "ublox_ext")
      raw_lat, raw_lon = float(ext_lat), float(ext_lon)
      raw_hdg = float(ext_hdg_deg) % 360.0 if (ext_hdg_deg is not None and math.isfinite(ext_hdg_deg)) else None
      raw_acc_m = max(3.0, float(ext_accuracy_m))

    has_raw = (raw_source != "none")
    is_fresh_fix = False
    if has_raw:
      if self._last_raw_pt is None or self._dist_m(self._last_raw_pt[0], self._last_raw_pt[1], raw_lat, raw_lon) >= 0.35:
        self._last_raw_pt = (raw_lat, raw_lon)
        self._last_raw_move_mono = now_mono
        is_fresh_fix = True
      elif v_kph < 3.0:
        # Legitimately stopped at a red light -> GPS is valid, just stationary
        self._last_raw_move_mono = now_mono
        is_fresh_fix = True
      elif adasis_tunnel_active and (now_mono - self._last_raw_move_mono) >= 1.2:
        # Fast tunnel-freeze detection: car is moving >=3 km/h in tunnel while GNSS coords stopped updating!
        has_raw = False
        raw_source = "dr"

    # Multipath spike rejection (while allowing genuine relocation after 3 consistent fixes)
    if has_raw and self._initialized and (now_mono - self._last_fix_mono) <= 6.0:
      jump_m = self._dist_m(self._pos_lat, self._pos_lon, raw_lat, raw_lon)
      max_plausible = max(38.0, v_ms * max(dt, 0.25) * 3.0 + 18.0)
      if jump_m > max_plausible:
        if self._spike_cand is not None and self._dist_m(self._spike_cand[0], self._spike_cand[1], raw_lat, raw_lon) <= 25.0:
          self._spike_streak += 1
        else:
          self._spike_cand = (raw_lat, raw_lon)
          self._spike_streak = 1
        if self._spike_streak >= 3:
          # Genuine hard relocation (e.g. tunnel exit with large drift or preset change) -> clean reset
          self._locked_sig = None
          self._locked_endpoints = None
          self._pos_lat, self._pos_lon = raw_lat, raw_lon
          self._spike_cand = None
          self._spike_streak = 0
          self._dr_dist_m = 0.0
        else:
          # Reject single-tick multipath spike -> ride Stage 3 dead-reckoning cleanly
          has_raw = False
          is_fresh_fix = False
      else:
        self._spike_cand = None
        self._spike_streak = 0

    # Cold initialization on first valid GPS fix
    if not self._initialized:
      if not has_raw:
        return dict(self.last_diag)
      self._pos_lat = raw_lat
      self._pos_lon = raw_lon
      self._hdg_deg = raw_hdg if raw_hdg is not None else 0.0
      self._initialized = True
      self._last_fix_mono = now_mono
      self._dr_dist_m = 0.0
      self._in_dr = False

    # ------------------------------------------------------------------
    # STAGE 2: Low-Speed / Standstill Heading Freeze (< 7 km/h)
    # ------------------------------------------------------------------
    cur_hdg = self._hdg_deg if self._hdg_deg is not None else (raw_hdg if raw_hdg is not None else 0.0)
    if v_kph < 0.8:
      # Complete standstill heading lock -> zero minimap spinning at traffic lights!
      pred_hdg = cur_hdg
    elif v_kph < 7.0:
      # Creeping: ignore noisy raw GNSS bearing, integrate clean kinematic curvature only
      pred_hdg = (cur_hdg - math.degrees(v_ms * curvature * dt)) % 360.0
    elif has_raw and is_fresh_fix and raw_hdg is not None:
      h_alpha = 0.42 if raw_acc_m <= 10.0 else 0.24
      pred_hdg = (cur_hdg + _angle_diff_deg(raw_hdg, cur_hdg) * h_alpha) % 360.0
    else:
      pred_hdg = (cur_hdg - math.degrees(v_ms * curvature * dt)) % 360.0

    # ------------------------------------------------------------------
    # STAGE 3: 15 Hz Kinematic + Road-Locked Dead-Reckoning
    # ------------------------------------------------------------------
    dr_time_s = now_mono - self._last_fix_mono
    was_in_dr = self._in_dr

    if has_raw and is_fresh_fix:
      # Fresh GNSS fix arrived!
      self._last_fix_mono = now_mono
      self._dr_dist_m = 0.0
      self._in_dr = False
      # Blend prediction with fresh raw GPS (gentler in urban canyons or right after exiting a tunnel!)
      kin_lat, kin_lon, _ = self._advance_kinematic(self._pos_lat, self._pos_lon, cur_hdg, v_ms, curvature, dt)
      if was_in_dr:
        pos_alpha = 0.42
      elif raw_acc_m <= 8.0:
        pos_alpha = 0.78
      elif raw_acc_m <= 18.0:
        pos_alpha = 0.52
      else:
        pos_alpha = 0.34
      pred_lat = kin_lat + (raw_lat - kin_lat) * pos_alpha
      pred_lon = kin_lon + (raw_lon - kin_lon) * pos_alpha
      mode_tag = "gps_lock"
    elif self._dr_dist_m <= 5000.0 and dr_time_s <= 180.0:
      # Inter-sample 15 Hz motion OR full tunnel/underpass GPS blackout -> Kinematic Dead-Reckoning!
      pred_lat, pred_lon, pred_hdg = self._advance_kinematic(self._pos_lat, self._pos_lon, cur_hdg, v_ms, curvature, dt)
      step_m = v_ms * dt
      if not has_raw:
        self._dr_dist_m += step_m
        self._in_dr = True
        mode_tag = "dr_tunnel" if adasis_tunnel_active else "dr_dead_reckon"
        raw_source = "dr"
      else:
        # Valid GNSS between 1 Hz/10 Hz updates -> silky 15 Hz interpolation
        mode_tag = "dr_interp"
    else:
      # Exceeded max DR horizon (5 km / 180 s) without fix
      self.last_diag = {
        "matched": False, "mode": "lost", "source": "none",
        "road_name": self._locked_name, "road_cls": self._locked_cls,
        "dist_m": 0.0, "dr_m": round(self._dr_dist_m, 1),
        "lat": self._pos_lat, "lon": self._pos_lon, "hdg_deg": cur_hdg,
        "in_tunnel": bool(adasis_tunnel_active),
      }
      return dict(self.last_diag)

    # ------------------------------------------------------------------
    # STAGE 4: HMM Multi-Factor Scoring & Sticky Road Lock
    # ------------------------------------------------------------------
    search_r = 28.0 if (raw_acc_m <= 12.0 and not self._in_dr) else 42.0
    match = self._score_and_lock(
      pred_lat, pred_lon, pred_hdg,
      v_kph=v_kph,
      search_r=search_r,
      route_coords=route_coords,
      adasis_road_type=adasis_road_type,
      adasis_tunnel_active=adasis_tunnel_active,
      is_fresh_fix=is_fresh_fix,
      dr_mode=self._in_dr,
    )

    # ------------------------------------------------------------------
    # STAGE 5: Smooth Road-Locked Output Pose & Diagnostics
    # ------------------------------------------------------------------
    if match is not None:
      snap_alpha = 0.85 if (not was_in_dr) else 0.55
      out_lat = pred_lat + (match["lat"] - pred_lat) * snap_alpha
      out_lon = pred_lon + (match["lon"] - pred_lon) * snap_alpha
      if v_kph < 0.8 and self._locked_sig is not None:
        # Completely lock heading at standstill -> zero compass wobble at red lights
        hdg_blend = 0.0
      elif v_kph >= 5.0:
        hdg_blend = 0.85
      else:
        hdg_blend = 0.35
      out_hdg = (pred_hdg + _angle_diff_deg(match["bearing"], pred_hdg) * hdg_blend) % 360.0
      self._pos_lat = out_lat
      self._pos_lon = out_lon
      self._hdg_deg = out_hdg
      self.last_diag = {
        "matched": True,
        "mode": mode_tag,
        "source": raw_source,
        "road_name": str(match["name"] or ""),
        "road_cls": int(match["cls"]),
        "dist_m": round(float(match["dist_m"]), 2),
        "dr_m": round(self._dr_dist_m, 1),
        "lat": out_lat,
        "lon": out_lon,
        "hdg_deg": out_hdg,
        "in_tunnel": bool(adasis_tunnel_active or match["is_tunnel"]),
      }
    else:
      self._pos_lat = pred_lat
      self._pos_lon = pred_lon
      self._hdg_deg = pred_hdg
      self.last_diag = {
        "matched": False,
        "mode": "raw" if not self._in_dr else mode_tag,
        "source": raw_source,
        "road_name": "",
        "road_cls": 0,
        "dist_m": 0.0,
        "dr_m": round(self._dr_dist_m, 1),
        "lat": pred_lat,
        "lon": pred_lon,
        "hdg_deg": pred_hdg,
        "in_tunnel": bool(adasis_tunnel_active),
      }
    return dict(self.last_diag)
