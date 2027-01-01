#!/usr/bin/env python3
"""Offline Korea Major-Road & Crosswalk SQLite Vector DB Builder (`ffsd_korea_roads.sqlite`).

Extracts all South Korea major roads (motorway, trunk, primary, secondary, tertiary + all IC/ramp links)
and pedestrian crosswalks (`highway=crossing`) into a compact (~15-35 MB) zero-dependency SQLite spatial DB
consumed directly by `ffsd_osm_map.py` on comma 4.

Supported build modes (zero mandatory third-party packages!):
  1) From Geofabrik South Korea PBF (recommended for full nationwide DB):
       python build_korea_osm_db.py --download --out ffsd_korea_roads.sqlite
       python build_korea_osm_db.py --pbf south-korea-latest.osm.pbf --out ffsd_korea_roads.sqlite
     (Uses `pyosmium` if installed for ~15s C++ parsing, otherwise automatically uses the built-in
      pure-Python OSM PBF protobuf+zlib streaming parser!)

  2) From live Overpass API for a specific bounding box (fast regional test, e.g. Yeongjongdo / Pangyo):
       python build_korea_osm_db.py --overpass-bbox 37.45,126.45,37.56,126.62 --out ffsd_korea_roads.sqlite

Deploy to comma 4:
  scp ffsd_korea_roads.sqlite comma@<COMMA_IP>:/data/media/0/ffsd_korea_roads.sqlite
"""
from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import struct
import sys
import time
from typing import Any
from urllib.parse import urlencode
from urllib.request import Request, urlopen
import zlib

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
  sys.path.insert(0, str(REPO_ROOT))

from openpilot.selfdrive.controls.neokii.ffsd_osm_map import (
  LABEL_IC,
  LABEL_PLACE,
  LABEL_STATION,
  OSM_HIGHWAY_CLASS,
  POLY_BUILDING,
  POLY_PARK,
  POLY_RIVER_LINE,
  POLY_WATER,
  pack_road_flags,
  write_osm_db,
)

GEOFABRIK_KOREA_PBF_URL = "https://download.geofabrik.de/asia/south-korea-latest.osm.pbf"
OVERPASS_URL = "https://overpass-api.de/api/interpreter"


def _simplify_dp(pts: list[tuple[float, float]], eps_m: float = 3.5) -> list[tuple[float, float]]:
  """Iterative Douglas-Peucker polyline simplification in local meters (preserves IC ramp curves)."""
  if len(pts) <= 2 or eps_m <= 0.1:
    return pts
  lat0 = pts[0][0]
  cos_lat = math.cos(math.radians(lat0))
  xy = [(p[1] * 111320.0 * cos_lat, p[0] * 110540.0) for p in pts]
  eps2 = eps_m * eps_m
  keep = [False] * len(pts)
  keep[0] = True
  keep[-1] = True
  stack = [(0, len(pts) - 1)]
  while stack:
    i0, i1 = stack.pop()
    if i1 <= i0 + 1:
      continue
    x0, y0 = xy[i0]
    x1, y1 = xy[i1]
    dx, dy = x1 - x0, y1 - y0
    len2 = dx * dx + dy * dy
    max_d2 = -1.0
    max_idx = -1
    for i in range(i0 + 1, i1):
      px, py = xy[i]
      if len2 < 1e-6:
        d2 = (px - x0) ** 2 + (py - y0) ** 2
      else:
        t = max(0.0, min(1.0, ((px - x0) * dx + (py - y0) * dy) / len2))
        qx, qy = x0 + t * dx, y0 + t * dy
        d2 = (px - qx) ** 2 + (py - qy) ** 2
      if d2 > max_d2:
        max_d2 = d2
        max_idx = i
    if max_d2 > eps2 and max_idx > i0:
      keep[max_idx] = True
      stack.append((i0, max_idx))
      stack.append((max_idx, i1))
  return [p for p, k in zip(pts, keep) if k]


# ------------------------------------------------------------------
# Built-in pure-Python OSM PBF streaming parser (zero external deps!)
# ------------------------------------------------------------------
def _read_varint(buf: bytes, pos: int) -> tuple[int, int]:
  val = 0
  shift = 0
  while True:
    b = buf[pos]
    pos += 1
    val |= (b & 0x7F) << shift
    if not (b & 0x80):
      return val, pos
    shift += 7


def _zigzag(n: int) -> int:
  return (n >> 1) ^ -(n & 1)


def _iter_pb_fields(buf: bytes, start: int = 0, end: int | None = None):
  pos = start
  limit = len(buf) if end is None else end
  while pos < limit:
    tag, pos = _read_varint(buf, pos)
    field_no = tag >> 3
    wire_type = tag & 7
    if wire_type == 0:
      val, pos = _read_varint(buf, pos)
      yield field_no, 0, val
    elif wire_type == 2:
      ln, pos = _read_varint(buf, pos)
      yield field_no, 2, (pos, pos + ln)
      pos += ln
    elif wire_type == 1:
      yield field_no, 1, buf[pos : pos + 8]
      pos += 8
    elif wire_type == 5:
      yield field_no, 5, buf[pos : pos + 4]
      pos += 4
    else:
      break


def _read_packed_varints(buf: bytes, s: int, e: int, *, signed: bool = False) -> list[int]:
  out: list[int] = []
  pos = s
  while pos < e:
    v, pos = _read_varint(buf, pos)
    out.append(_zigzag(v) if signed else v)
  return out


def _iter_pbf_blocks(pbf_path: str):
  with open(pbf_path, "rb") as f:
    while True:
      hdr_len_b = f.read(4)
      if len(hdr_len_b) < 4:
        break
      hdr_len = struct.unpack(">I", hdr_len_b)[0]
      hdr_bytes = f.read(hdr_len)
      btype = ""
      datasize = 0
      for fn, wt, val in _iter_pb_fields(hdr_bytes):
        if fn == 1 and wt == 2:
          btype = hdr_bytes[val[0] : val[1]].decode("utf-8", errors="ignore")
        elif fn == 3 and wt == 0:
          datasize = int(val)
      blob_bytes = f.read(datasize)
      if btype != "OSMData":
        continue
      raw_payload = b""
      zlib_payload = b""
      for fn, wt, val in _iter_pb_fields(blob_bytes):
        if fn == 1 and wt == 2:
          raw_payload = blob_bytes[val[0] : val[1]]
        elif fn == 3 and wt == 2:
          zlib_payload = blob_bytes[val[0] : val[1]]
      yield zlib.decompress(zlib_payload) if zlib_payload else raw_payload


def _parse_stringtable(buf: bytes, s: int, e: int) -> list[str]:
  st: list[str] = []
  for fn, wt, val in _iter_pb_fields(buf, s, e):
    if fn == 1 and wt == 2:
      st.append(buf[val[0] : val[1]].decode("utf-8", errors="ignore"))
  return st


def _parse_int_first(raw: str, default: int = 0) -> int:
  s = (raw or "").strip()
  if not s:
    return default
  num = []
  for ch in s:
    if ch.isdigit() or (ch == "-" and not num) or (ch == "." and "." not in num):
      num.append(ch)
    elif num:
      break
  if not num or num == ["-"]:
    return default
  try:
    return int(round(float("".join(num))))
  except Exception:
    return default


def _bbox_area_m2(pts: list[tuple[float, float]]) -> float:
  if len(pts) < 3:
    return 0.0
  min_la = min(p[0] for p in pts)
  max_la = max(p[0] for p in pts)
  min_lo = min(p[1] for p in pts)
  max_lo = max(p[1] for p in pts)
  h = (max_la - min_la) * 110540.0
  w = (max_lo - min_lo) * 111320.0 * math.cos(math.radians(0.5 * (min_la + max_la)))
  return w * h


def _parse_pbf_pure_python(
  pbf_path: str,
  *,
  simplify_m: float = 2.0,
  max_class: int = 7,
  include_rich: bool = True,
) -> tuple[
  list[tuple[int, int, int, str, list[tuple[float, float]]]],
  list[tuple[float, float, int]],
  list[tuple[int, int, list[tuple[float, float]]]],
  list[tuple[int, float, float, str]],
]:
  """Two-pass pure-Python PBF extractor: roads (+flags/layer/name), 2.5D buildings, water, parks, labels & crosswalks."""
  allowed_hw = {k: v for k, v in OSM_HIGHWAY_CLASS.items() if v <= max_class}
  t0 = time.time()
  print(f"[Pass 1/2] Scanning ways, buildings, water, parks & labels in {pbf_path} (rich={include_rich})...", flush=True)

  raw_roads: list[tuple[int, int, int, str, list[int]]] = []
  raw_polys: list[tuple[int, int, list[int]]] = []
  needed_nodes: set[int] = set()
  crosswalks: list[tuple[float, float, int]] = []
  labels: list[tuple[int, float, float, str]] = []
  blk_cnt = 0

  water_nat_vals = {"water", "bay"}
  water_land_vals = {"reservoir", "basin"}
  park_leis_vals = {"park", "garden", "golf_course", "recreation_ground"}
  park_land_vals = {"forest", "grass", "recreation_ground", "meadow"}
  place_vals = {"suburb", "neighbourhood", "quarter", "town"}
  tall_bldg_vals = {"apartments", "commercial", "office", "hotel", "hospital", "university"}

  for pblock in _iter_pbf_blocks(pbf_path):
    blk_cnt += 1
    strings: list[str] = []
    gran = 100
    lat_off = 0
    lon_off = 0
    pg_slices: list[tuple[int, int]] = []
    for fn, wt, val in _iter_pb_fields(pblock):
      if fn == 1 and wt == 2:
        strings = _parse_stringtable(pblock, val[0], val[1])
      elif fn == 2 and wt == 2:
        pg_slices.append(val)
      elif fn == 17 and wt == 0:
        gran = int(val)
      elif fn == 19 and wt == 0:
        lat_off = int(val)
      elif fn == 20 and wt == 0:
        lon_off = int(val)

    str_to_idx = {s: idx for idx, s in enumerate(strings)}
    hw_idx = str_to_idx.get("highway", -1)
    crossing_idx = str_to_idx.get("crossing", -1)
    ic_idx = str_to_idx.get("motorway_junction", -1)
    rail_idx = str_to_idx.get("railway", -1)
    station_idx = str_to_idx.get("station", -1)
    place_idx = str_to_idx.get("place", -1)
    name_idx = str_to_idx.get("name", -1)
    name_ko_idx = str_to_idx.get("name:ko", -1)
    oneway_idx = str_to_idx.get("oneway", -1)
    lanes_idx = str_to_idx.get("lanes", -1)
    bridge_idx = str_to_idx.get("bridge", -1)
    tunnel_idx = str_to_idx.get("tunnel", -1)
    layer_idx = str_to_idx.get("layer", -1)
    bldg_idx = str_to_idx.get("building", -1)
    levels_idx = str_to_idx.get("building:levels", -1)
    height_idx = str_to_idx.get("height", -1)
    nat_idx = str_to_idx.get("natural", -1)
    ww_idx = str_to_idx.get("waterway", -1)
    leis_idx = str_to_idx.get("leisure", -1)
    land_idx = str_to_idx.get("landuse", -1)
    width_idx = str_to_idx.get("width", -1)

    allowed_val_idx = {str_to_idx[k]: cls for k, cls in allowed_hw.items() if k in str_to_idx}
    has_node_interest = (crossing_idx >= 0) or (include_rich and (ic_idx >= 0 or station_idx >= 0 or place_idx >= 0))
    has_way_interest = bool(allowed_val_idx) or (
      include_rich and (bldg_idx >= 0 or nat_idx >= 0 or ww_idx >= 0 or leis_idx >= 0 or land_idx >= 0)
    )
    if not has_node_interest and not has_way_interest:
      continue

    for pgs, pge in pg_slices:
      for fn, wt, val in _iter_pb_fields(pblock, pgs, pge):
        if fn == 2 and wt == 2 and has_node_interest:
          lats: list[int] = []
          lons: list[int] = []
          kvs: list[int] = []
          for dfn, dwt, dval in _iter_pb_fields(pblock, val[0], val[1]):
            if dfn == 8 and dwt == 2:
              lats = _read_packed_varints(pblock, dval[0], dval[1], signed=True)
            elif dfn == 9 and dwt == 2:
              lons = _read_packed_varints(pblock, dval[0], dval[1], signed=True)
            elif dfn == 10 and dwt == 2:
              kvs = _read_packed_varints(pblock, dval[0], dval[1], signed=False)
          if kvs and len(lats) == len(lons):
            n_idx = 0
            cur_lat = 0
            cur_lon = 0
            kpos = 0
            n_tot = len(lats)
            k_tot = len(kvs)
            while n_idx < n_tot:
              cur_lat += lats[n_idx]
              cur_lon += lons[n_idx]
              is_cw = False
              l_kind = 0
              nm = ""
              nm_ko = ""
              while kpos < k_tot:
                k_id = kvs[kpos]
                kpos += 1
                if k_id == 0:
                  break
                v_id = kvs[kpos] if kpos < k_tot else 0
                kpos += 1
                if k_id == hw_idx:
                  if v_id == crossing_idx:
                    is_cw = True
                  elif include_rich and v_id == ic_idx:
                    l_kind = LABEL_IC
                elif include_rich and k_id == rail_idx and v_id == station_idx:
                  l_kind = LABEL_STATION
                elif include_rich and k_id == place_idx and v_id < len(strings) and strings[v_id] in place_vals:
                  if l_kind == 0:
                    l_kind = LABEL_PLACE
                elif include_rich and k_id == name_ko_idx and v_id < len(strings):
                  nm_ko = strings[v_id]
                elif include_rich and k_id == name_idx and v_id < len(strings):
                  nm = strings[v_id]
              if is_cw or (l_kind > 0 and (nm_ko or nm)):
                lat_d = 1e-9 * (lat_off + gran * cur_lat)
                lon_d = 1e-9 * (lon_off + gran * cur_lon)
                if is_cw:
                  crosswalks.append((lat_d, lon_d, 0))
                if l_kind > 0:
                  best_nm = (nm_ko or nm).strip()
                  if best_nm and "출구" not in best_nm:
                    labels.append((l_kind, lat_d, lon_d, best_nm[:20]))
              n_idx += 1
        elif fn == 3 and wt == 2 and has_way_interest:
          keys: list[int] = []
          vals: list[int] = []
          refs_delta: list[int] = []
          for wfn, wwt, wval in _iter_pb_fields(pblock, val[0], val[1]):
            if wfn == 2 and wwt == 2:
              keys = _read_packed_varints(pblock, wval[0], wval[1], signed=False)
            elif wfn == 3 and wwt == 2:
              vals = _read_packed_varints(pblock, wval[0], wval[1], signed=False)
            elif wfn == 8 and wwt == 2:
              refs_delta = _read_packed_varints(pblock, wval[0], wval[1], signed=True)
          if len(refs_delta) < 2 or not keys:
            continue

          rcls = 0
          p_kind = 0
          p_h = 0
          ow_val = -1
          lanes_v = 0
          is_br = False
          is_tun = False
          layer_v: int | None = None
          nm = ""
          nm_ko = ""
          bldg_v = ""
          lvls_v = 0
          h_tag_v = 0
          ww_v = ""
          width_v = 0

          for k_i, v_i in zip(keys, vals):
            if k_i == hw_idx and v_i in allowed_val_idx:
              rcls = allowed_val_idx[v_i]
            elif include_rich:
              if k_i == oneway_idx and v_i < len(strings):
                os_s = strings[v_i]
                if os_s in ("yes", "1", "true"):
                  ow_val = 1
                elif os_s == "-1":
                  ow_val = 2
                elif os_s in ("no", "0", "false"):
                  ow_val = 0
              elif k_i == lanes_idx and v_i < len(strings):
                lanes_v = max(0, min(15, _parse_int_first(strings[v_i], 0)))
              elif k_i == bridge_idx and v_i < len(strings):
                if strings[v_i] not in ("", "no", "false"):
                  is_br = True
              elif k_i == tunnel_idx and v_i < len(strings):
                if strings[v_i] not in ("", "no", "false"):
                  is_tun = True
              elif k_i == layer_idx and v_i < len(strings):
                layer_v = max(-2, min(3, _parse_int_first(strings[v_i], 0)))
              elif k_i == name_ko_idx and v_i < len(strings):
                nm_ko = strings[v_i]
              elif k_i == name_idx and v_i < len(strings):
                nm = strings[v_i]
              elif k_i == bldg_idx and v_i < len(strings):
                bldg_v = strings[v_i]
              elif k_i == levels_idx and v_i < len(strings):
                lvls_v = _parse_int_first(strings[v_i], 0)
              elif k_i == height_idx and v_i < len(strings):
                h_tag_v = _parse_int_first(strings[v_i], 0)
              elif k_i == nat_idx and v_i < len(strings):
                ns = strings[v_i]
                if ns in water_nat_vals:
                  p_kind = POLY_WATER
                elif ns == "wood" and p_kind == 0:
                  p_kind = POLY_PARK
              elif k_i == ww_idx and v_i < len(strings):
                ww_v = strings[v_i]
                if ww_v == "riverbank":
                  p_kind = POLY_WATER
                elif ww_v in ("river", "canal") and p_kind == 0:
                  p_kind = POLY_RIVER_LINE
              elif k_i == leis_idx and v_i < len(strings) and p_kind == 0:
                if strings[v_i] in park_leis_vals:
                  p_kind = POLY_PARK
              elif k_i == land_idx and v_i < len(strings) and p_kind == 0:
                ls = strings[v_i]
                if ls in water_land_vals:
                  p_kind = POLY_WATER
                elif ls in park_land_vals:
                  p_kind = POLY_PARK
              elif k_i == width_idx and v_i < len(strings):
                width_v = _parse_int_first(strings[v_i], 0)

          if rcls > 0:
            nids: list[int] = []
            acc = 0
            for d_id in refs_delta:
              acc += d_id
              nids.append(acc)
              needed_nodes.add(acc)
            eff_ow = (1 if rcls == 1 else 0) if ow_val < 0 else ow_val
            eff_layer = layer_v if layer_v is not None else (1 if is_br else (-1 if is_tun else 0))
            flags = pack_road_flags(oneway=eff_ow, lanes=lanes_v, bridge=is_br, tunnel=is_tun)
            best_rnm = (nm_ko or nm).strip()[:18]
            raw_roads.append((rcls, flags, eff_layer, best_rnm, nids))
          elif include_rich:
            if bldg_v and bldg_v != "no" and len(refs_delta) >= 4:
              # Skip underground subway stations / subterranean malls spanning beneath roads
              if (layer_v is not None and layer_v < 0) or bldg_v in ("roof", "bridge"):
                continue
              p_kind = POLY_BUILDING
              if h_tag_v > 0:
                p_h = max(4, min(120, h_tag_v))
              elif lvls_v > 0:
                p_h = max(4, min(120, int(round(lvls_v * 3.3))))
              else:
                p_h = 18 if bldg_v in tall_bldg_vals else 9
            elif p_kind == POLY_RIVER_LINE:
              rnm_check = nm_ko or nm
              if width_v > 0:
                p_h = max(6, min(120, width_v))
              elif any(big in rnm_check for big in ("한강", "낙동강", "금강", "영산강", "수영강")):
                p_h = 40
              else:
                p_h = 16 if ww_v == "river" else 10
            if p_kind > 0:
              nids_p: list[int] = []
              acc = 0
              for d_id in refs_delta:
                acc += d_id
                nids_p.append(acc)
              is_closed = (len(nids_p) >= 4 and nids_p[0] == nids_p[-1])
              if p_kind == POLY_RIVER_LINE or is_closed:
                for nid_p in nids_p:
                  needed_nodes.add(nid_p)
                raw_polys.append((p_kind, p_h, nids_p))

    if blk_cnt % 600 == 0:
      print(
        f"  ... scanned {blk_cnt} blocks: roads={len(raw_roads)}, polys={len(raw_polys)}, labels={len(labels)}, cws={len(crosswalks)}",
        flush=True,
      )

  print(
    f"[Pass 1 done in {time.time() - t0:.1f}s] roads={len(raw_roads)}, polys={len(raw_polys)}, "
    f"labels={len(labels)}, cws={len(crosswalks)}, unique_nodes={len(needed_nodes)}",
    flush=True,
  )
  print("[Pass 2/2] Resolving coordinates (packed int64 low-RAM table)...", flush=True)
  t1 = time.time()
  node_packed: dict[int, int] = {}

  for pblock in _iter_pbf_blocks(pbf_path):
    gran = 100
    lat_off = 0
    lon_off = 0
    pg_slices = []
    for fn, wt, val in _iter_pb_fields(pblock):
      if fn == 2 and wt == 2:
        pg_slices.append(val)
      elif fn == 17 and wt == 0:
        gran = int(val)
      elif fn == 19 and wt == 0:
        lat_off = int(val)
      elif fn == 20 and wt == 0:
        lon_off = int(val)
    for pgs, pge in pg_slices:
      for fn, wt, val in _iter_pb_fields(pblock, pgs, pge):
        if fn == 2 and wt == 2:
          ids = []
          lats = []
          lons = []
          for dfn, dwt, dval in _iter_pb_fields(pblock, val[0], val[1]):
            if dfn == 1 and dwt == 2:
              ids = _read_packed_varints(pblock, dval[0], dval[1], signed=True)
            elif dfn == 8 and dwt == 2:
              lats = _read_packed_varints(pblock, dval[0], dval[1], signed=True)
            elif dfn == 9 and dwt == 2:
              lons = _read_packed_varints(pblock, dval[0], dval[1], signed=True)
          nid = 0
          clat = 0
          clon = 0
          for di, dla, dlo in zip(ids, lats, lons):
            nid += di
            clat += dla
            clon += dlo
            if nid in needed_nodes:
              lat_e6 = int(round(1e-3 * (lat_off + gran * clat)))
              lon_e6 = int(round(1e-3 * (lon_off + gran * clon)))
              node_packed[nid] = ((lat_e6 + 90_000_000) << 30) | (lon_e6 + 180_000_000)

  needed_nodes.clear()
  print(f"[Pass 2 done in {time.time() - t1:.1f}s] resolved {len(node_packed)} nodes", flush=True)

  def _unpack_nids(nids_l: list[int]) -> list[tuple[float, float]]:
    out_p: list[tuple[float, float]] = []
    for nid_x in nids_l:
      pk = node_packed.get(nid_x)
      if pk is not None:
        la = ((pk >> 30) - 90_000_000) * 1e-6
        lo = ((pk & 0x3FFFFFFF) - 180_000_000) * 1e-6
        out_p.append((la, lo))
    return out_p

  roads: list[tuple[int, int, int, str, list[tuple[float, float]]]] = []
  for rcls, flags, layer, rname, nids in raw_roads:
    pts = _unpack_nids(nids)
    if len(pts) >= 2:
      roads.append((rcls, flags, layer, rname, _simplify_dp(pts, simplify_m)))
  raw_roads.clear()

  polygons: list[tuple[int, int, list[tuple[float, float]]]] = []
  for pkind, p_h, nids in raw_polys:
    pts = _unpack_nids(nids)
    if pkind == POLY_RIVER_LINE:
      if len(pts) >= 2:
        polygons.append((pkind, p_h, _simplify_dp(pts, 5.0)))
    elif len(pts) >= 4:
      area = _bbox_area_m2(pts)
      if pkind == POLY_BUILDING:
        if area < 42.0 or area > 450_000.0:
          continue
        s_pts = _simplify_dp(pts[:-1], 1.4)
        if len(s_pts) >= 3:
          polygons.append((pkind, p_h, s_pts))
      else:
        if area < 140.0:
          continue
        s_pts = _simplify_dp(pts[:-1], 5.0)
        if len(s_pts) >= 3:
          polygons.append((pkind, p_h, s_pts))
  raw_polys.clear()
  node_packed.clear()
  return roads, crosswalks, polygons, labels


def _parse_pbf_pyosmium(
  pbf_path: str,
  *,
  simplify_m: float = 2.0,
  max_class: int = 7,
) -> tuple[list[tuple[int, list[tuple[float, float]]]], list[tuple[float, float, int]]]:
  import osmium  # type: ignore[import-not-found]

  allowed_hw = {k: v for k, v in OSM_HIGHWAY_CLASS.items() if v <= max_class}
  roads: list[tuple[int, list[tuple[float, float]]]] = []
  crosswalks: list[tuple[float, float, int]] = []

  class _Handler(osmium.SimpleHandler):
    def node(self, n: Any) -> None:
      if n.tags.get("highway") == "crossing" and n.location.valid():
        crosswalks.append((float(n.location.lat), float(n.location.lon), 0))

    def way(self, w: Any) -> None:
      hw = w.tags.get("highway")
      if hw not in allowed_hw:
        return
      pts = [(float(nd.lat), float(nd.lon)) for nd in w.nodes if nd.location.valid()]
      if len(pts) >= 2:
        roads.append((allowed_hw[hw], _simplify_dp(pts, simplify_m)))

  h = _Handler()
  h.apply_file(pbf_path, locations=True)
  return roads, crosswalks


def _fetch_overpass_bbox(bbox: tuple[float, float, float, float], *, simplify_m: float = 3.0) -> tuple[list[tuple[int, list[tuple[float, float]]]], list[tuple[float, float, int]]]:
  s, w, n, e = bbox
  hw_regex = "^(motorway|motorway_link|trunk|trunk_link|primary|primary_link|secondary|secondary_link|tertiary|tertiary_link)$"
  ql = (
    f"[out:json][timeout:60];("
    f'way["highway"~"{hw_regex}"]({s},{w},{n},{e});'
    f'node["highway"="crossing"]({s},{w},{n},{e});'
    f");out body;>;out skel qt;"
  )
  req = Request(
    OVERPASS_URL,
    data=urlencode({"data": ql}).encode("utf-8"),
    headers={"User-Agent": "nPilot-FFSD-OSM-Builder/1.0"},
  )
  with urlopen(req, timeout=90) as resp:
    payload = json.loads(resp.read().decode("utf-8"))

  nodes: dict[int, tuple[float, float]] = {}
  crosswalks: list[tuple[float, float, int]] = []
  raw_ways: list[tuple[int, list[int]]] = []
  for el in payload.get("elements", []):
    et = el.get("type")
    if et == "node":
      lat, lon = float(el["lat"]), float(el["lon"])
      nodes[int(el["id"])] = (lat, lon)
      tags = el.get("tags") or {}
      if tags.get("highway") == "crossing":
        crosswalks.append((lat, lon, 0))
    elif et == "way":
      hw = (el.get("tags") or {}).get("highway", "")
      if hw in OSM_HIGHWAY_CLASS:
        raw_ways.append((OSM_HIGHWAY_CLASS[hw], [int(x) for x in el.get("nodes", [])]))

  roads: list[tuple[int, list[tuple[float, float]]]] = []
  for rcls, nids in raw_ways:
    pts = [nodes[nid] for nid in nids if nid in nodes]
    if len(pts) >= 2:
      roads.append((rcls, _simplify_dp(pts, simplify_m)))
  return roads, crosswalks


def _download_pbf(url: str, dst: str) -> str:
  print(f"Downloading {url} -> {dst} ...")
  req = Request(url, headers={"User-Agent": "nPilot-FFSD-OSM-Builder/1.0"})
  with urlopen(req, timeout=180) as resp, open(dst, "wb") as out:
    total = int(resp.headers.get("Content-Length") or 0)
    got = 0
    while True:
      chunk = resp.read(262144)
      if not chunk:
        break
      out.write(chunk)
      got += len(chunk)
      if total > 0 and (got % (8 * 1024 * 1024) < len(chunk) or got == total):
        print(f"  {got / 1e6:.1f} / {total / 1e6:.1f} MB ({100.0 * got / total:.1f}%)")
  return dst


def main() -> None:
  ap = argparse.ArgumentParser(description="Build offline Korea major-road & crosswalk SQLite DB for FFSD HUD.")
  ap.add_argument("--pbf", default="", help="Path to local Geofabrik south-korea-latest.osm.pbf")
  ap.add_argument("--download", action="store_true", help="Download south-korea-latest.osm.pbf from Geofabrik")
  ap.add_argument("--overpass-bbox", default="", help="Quick regional build via Overpass API: south,west,north,east")
  ap.add_argument("--out", default="ffsd_korea_roads_full.sqlite", help="Output SQLite DB path")
  ap.add_argument("--detail", choices=("major", "detailed", "full", "rich"), default="rich",
                  help="major=cls 1..5, detailed=cls 1..6, full=cls 1..7, rich=full roads(+oneway/lanes/bridge/name)+buildings+water+parks+labels")
  ap.add_argument("--simplify-m", type=float, default=0.0, help="Douglas-Peucker simplification tolerance in meters (0=auto by detail)")
  args = ap.parse_args()

  max_class = {"major": 5, "detailed": 6, "full": 7, "rich": 7}[args.detail]
  include_rich = (args.detail == "rich")
  simplify_m = args.simplify_m if args.simplify_m > 0.0 else (3.5 if args.detail == "major" else 2.0)
  cell_deg = 0.01 if args.detail == "major" else 0.005

  polygons: list[tuple[int, int, list[tuple[float, float]]]] = []
  labels: list[tuple[int, float, float, str]] = []
  if args.overpass_bbox:
    parts = [float(x.strip()) for x in args.overpass_bbox.split(",")]
    if len(parts) != 4:
      raise SystemExit("--overpass-bbox must be south,west,north,east")
    roads, crosswalks = _fetch_overpass_bbox((parts[0], parts[1], parts[2], parts[3]), simplify_m=simplify_m)
    src_meta = f"overpass:{args.overpass_bbox}"
  else:
    pbf_path = args.pbf
    if args.download or not pbf_path:
      pbf_path = pbf_path or str(Path(args.out).resolve().parent / "south-korea-latest.osm.pbf")
      if not os.path.exists(pbf_path) or args.download:
        _download_pbf(GEOFABRIK_KOREA_PBF_URL, pbf_path)
    if not include_rich:
      try:
        import osmium  # noqa: F401
        print("Using pyosmium C++ parser...")
        roads, crosswalks = _parse_pbf_pyosmium(pbf_path, simplify_m=simplify_m, max_class=max_class)
      except ImportError:
        roads, crosswalks, polygons, labels = _parse_pbf_pure_python(
          pbf_path, simplify_m=simplify_m, max_class=max_class, include_rich=False,
        )
    else:
      roads, crosswalks, polygons, labels = _parse_pbf_pure_python(
        pbf_path, simplify_m=simplify_m, max_class=max_class, include_rich=True,
      )
    src_meta = f"geofabrik:{os.path.basename(pbf_path)}"

  stats = write_osm_db(
    args.out,
    roads,
    crosswalks,
    meta={
      "region": f"South Korea ({args.detail})",
      "detail": args.detail,
      "max_class": str(max_class),
      "source": src_meta,
      "simplify_m": str(simplify_m),
    },
    cell_deg=cell_deg,
    polygons=polygons,
    labels=labels,
  )
  size_mb = os.path.getsize(args.out) / (1024 * 1024)
  print(
    f"Built {args.out} ({size_mb:.2f} MB) -> roads={stats['roads']}, polys={stats['polygons']}, "
    f"labels={stats['labels']}, crosswalks={stats['crosswalks']}",
    flush=True,
  )
  print(f"Deploy to comma 4:\n  scp {args.out} comma@<COMMA_IP>:/data/media/0/ffsd_korea_roads_full.sqlite")


if __name__ == "__main__":
  main()
