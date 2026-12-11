#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
离线三维地形 (DEM) 与高耸障碍物 (山体/高塔/铁塔/高压线走廊) 管理引擎。

地面站 (gs_gui) 与飞艇机载端 (usv_control) 共用本模块，确保：
1. 地面站提前下载的离线三维地图与高塔数据库可在断网环境毫秒级查询；
2. 地面站航点规划自动判高与机载飞行过程卫星定位动态高度避障算法 100% 同源一致。
"""

from __future__ import annotations

from dataclasses import dataclass, field
import hashlib
import io
import json
import math
import os
from pathlib import Path
import sqlite3
import struct
from typing import Callable, Dict, List, Optional, Sequence, Tuple
import urllib.parse
import urllib.request

import numpy as np

from .geo_utils import GeoUtils


# 默认保守障碍物高度（当 OSM 未标注明确高度时，按航空安全包络赋值）
DEFAULT_OBSTACLE_HEIGHT_M: Dict[str, float] = {
    'power_tower': 65.0,          # 高压输电铁塔
    'power_line': 55.0,           # 高压输电线走廊
    'comm_tower': 60.0,           # 通信铁塔/微波塔
    'wind_turbine': 140.0,        # 风力发电机塔
    'chimney': 80.0,              # 工业烟囱
    'tower': 55.0,                # 通用高塔/桅杆
    'building': 45.0,             # 高层建筑
    'custom': 50.0,               # 用户自定义高耸障碍
}

DEFAULT_OBSTACLE_RADIUS_M: Dict[str, float] = {
    'power_tower': 25.0,
    'comm_tower': 25.0,
    'wind_turbine': 65.0,
    'chimney': 25.0,
    'tower': 25.0,
    'building': 30.0,
    'custom': 30.0,
}


@dataclass
class PointObstacle:
    """高耸点状障碍物（铁塔、通信塔、风电塔、烟囱等）。"""

    id: Optional[int]
    name: str
    category: str
    lat: float
    lon: float
    base_alt_amsl: float
    height_m: float
    top_alt_amsl: float
    radius_m: float = 25.0
    source: str = 'manual'
    notes: str = ''


@dataclass
class CorridorObstacle:
    """线性走廊障碍物（高压输电线走廊、跨谷索道等，严防飞艇从两塔之间穿线）。"""

    id: Optional[int]
    name: str
    category: str
    points: List[Tuple[float, float]]   # [(lat, lon), ...]
    max_height_agl_m: float
    top_alt_amsl: float                 # 若 > -1e5 则表示绝对海拔顶高，否则按沿线地表 + max_height_agl_m 计算
    half_width_m: float = 35.0
    source: str = 'osm'


@dataclass
class ProfileSample:
    """三维航线剖面采样点。"""

    dist_m: float
    lat: float
    lon: float
    ground_amsl: float
    obstacle_top_amsl: float
    obstacle_label: str = ''

    @property
    def max_surface_amsl(self) -> float:
        return max(self.ground_amsl, self.obstacle_top_amsl)


@dataclass
class WaypointAltitudeCheck:
    """单个目标点自动判高结果。"""

    requested_alt_amsl: float
    safe_alt_amsl: float
    lifted_by_m: float
    ground_amsl: float
    obstacle_top_amsl: float
    obstacle_label: str
    terrain_available: bool


@dataclass
class _DemTile:
    tile_id: str
    lat_min: float
    lat_max: float
    lon_min: float
    lon_max: float
    elev_m: np.ndarray  # shape (rows, cols), row 0 = lat_max (北), row -1 = lat_min (南)

    def query(self, lat: float, lon: float) -> Optional[float]:
        if not (self.lat_min <= lat <= self.lat_max and self.lon_min <= lon <= self.lon_max):
            return None
        rows, cols = self.elev_m.shape
        if rows < 2 or cols < 2:
            return float(self.elev_m[0, 0]) if self.elev_m.size > 0 else None

        # 双线性插值
        u = (lon - self.lon_min) / max(1e-12, self.lon_max - self.lon_min) * (cols - 1)
        v = (self.lat_max - lat) / max(1e-12, self.lat_max - self.lat_min) * (rows - 1)
        c0 = max(0, min(cols - 2, int(math.floor(u))))
        r0 = max(0, min(rows - 2, int(math.floor(v))))
        dc = max(0.0, min(1.0, u - c0))
        dr = max(0.0, min(1.0, v - r0))

        z00 = float(self.elev_m[r0, c0])
        z01 = float(self.elev_m[r0, c0 + 1])
        z10 = float(self.elev_m[r0 + 1, c0])
        z11 = float(self.elev_m[r0 + 1, c0 + 1])
        if not all(math.isfinite(val) for val in (z00, z01, z10, z11)):
            valid = [val for val in (z00, z01, z10, z11) if math.isfinite(val)]
            return max(valid) if valid else None
        top = z00 * (1.0 - dc) + z01 * dc
        bot = z10 * (1.0 - dc) + z11 * dc
        return top * (1.0 - dr) + bot * dr


def _point_to_segment_distance_m(
    lat: float, lon: float, lat1: float, lon1: float, lat2: float, lon2: float
) -> float:
    """计算经纬度点到经纬度线段的近似平面距离（米）。"""
    p = GeoUtils.gps_to_xyz(lat, lon, 0.0, lat1, lon1, 0.0)
    b = GeoUtils.gps_to_xyz(lat2, lon2, 0.0, lat1, lon1, 0.0)
    px, py = p['x'], p['y']
    bx, by = b['x'], b['y']
    seg_len_sq = bx * bx + by * by
    if seg_len_sq < 1e-6:
        return math.hypot(px, py)
    t = max(0.0, min(1.0, (px * bx + py * by) / seg_len_sq))
    cx, cy = t * bx, t * by
    return math.hypot(px - cx, py - cy)


def _web_mercator_tile_xy(lat: float, lon: float, zoom: int) -> Tuple[int, int]:
    lat_c = max(-85.0511, min(85.0511, float(lat)))
    n = 2 ** int(zoom)
    x = int((float(lon) + 180.0) / 360.0 * n)
    lat_rad = math.radians(lat_c)
    y = int((1.0 - math.asinh(math.tan(lat_rad)) / math.pi) / 2.0 * n)
    return max(0, min(n - 1, x)), max(0, min(n - 1, y))


def _web_mercator_tile_bounds(x: int, y: int, zoom: int) -> Tuple[float, float, float, float]:
    """返回瓦片 (lat_min, lat_max, lon_min, lon_max)。"""
    n = 2.0 ** int(zoom)
    lon_min = x / n * 360.0 - 180.0
    lon_max = (x + 1) / n * 360.0 - 180.0
    lat_max = math.degrees(math.atan(math.sinh(math.pi * (1.0 - 2.0 * y / n))))
    lat_min = math.degrees(math.atan(math.sinh(math.pi * (1.0 - 2.0 * (y + 1) / n))))
    return lat_min, lat_max, lon_min, lon_max


class OfflineTerrainManager:
    """
    离线三维地形 DEM + 高耸障碍物（山体/高塔/铁塔/高压线走廊）管理器。
    默认存储于 `~/.usv_maps/`。
    """

    def __init__(self, map_dir: Optional[str] = None):
        env_dir = os.environ.get('USV_TERRAIN_MAP_DIR', '').strip()
        base = map_dir or env_dir or os.path.expanduser('~/.usv_maps')
        self.map_dir = Path(base)
        self.dem_dir = self.map_dir / 'dem_tiles'
        self.db_path = self.map_dir / 'obstacles.db'
        self.manifest_path = self.map_dir / 'manifest.json'

        self.dem_dir.mkdir(parents=True, exist_ok=True)
        self._tiles: List[_DemTile] = []
        self._point_obstacles: List[PointObstacle] = []
        self._corridor_obstacles: List[CorridorObstacle] = []

        self._init_db()
        self.reload()

    # =========================================================================
    # 初始化与数据重载
    # =========================================================================

    def _init_db(self) -> None:
        conn = sqlite3.connect(str(self.db_path), timeout=5)
        try:
            cur = conn.cursor()
            cur.execute(
                """
                CREATE TABLE IF NOT EXISTS point_obstacles (
                    id INTEGER PRIMARY KEY AUTOINCREMENT,
                    name TEXT NOT NULL,
                    category TEXT NOT NULL,
                    lat REAL NOT NULL,
                    lon REAL NOT NULL,
                    base_alt_amsl REAL NOT NULL,
                    height_m REAL NOT NULL,
                    top_alt_amsl REAL NOT NULL,
                    radius_m REAL NOT NULL DEFAULT 25.0,
                    source TEXT NOT NULL DEFAULT 'manual',
                    notes TEXT NOT NULL DEFAULT ''
                )
                """
            )
            cur.execute(
                """
                CREATE TABLE IF NOT EXISTS corridor_obstacles (
                    id INTEGER PRIMARY KEY AUTOINCREMENT,
                    name TEXT NOT NULL,
                    category TEXT NOT NULL,
                    points_json TEXT NOT NULL,
                    max_height_agl_m REAL NOT NULL DEFAULT 55.0,
                    top_alt_amsl REAL NOT NULL DEFAULT -1000000.0,
                    half_width_m REAL NOT NULL DEFAULT 35.0,
                    source TEXT NOT NULL DEFAULT 'osm'
                )
                """
            )
            conn.commit()
        finally:
            conn.close()

    def reload(self) -> None:
        """从本地离线目录重载全部 DEM 瓦片与障碍物数据库。"""
        self._tiles = []
        for npz_file in sorted(self.dem_dir.glob('*.npz')):
            try:
                data = np.load(str(npz_file))
                self._tiles.append(
                    _DemTile(
                        tile_id=npz_file.stem,
                        lat_min=float(data['lat_min']),
                        lat_max=float(data['lat_max']),
                        lon_min=float(data['lon_min']),
                        lon_max=float(data['lon_max']),
                        elev_m=np.asarray(data['elev_m'], dtype=np.float32),
                    )
                )
            except Exception:
                continue

        self._point_obstacles = self.list_point_obstacles()
        self._corridor_obstacles = self.list_corridor_obstacles()

    def get_summary(self) -> Dict[str, object]:
        """返回本地离线三维地图缓存概览。"""
        lat_min = min((t.lat_min for t in self._tiles), default=None)
        lat_max = max((t.lat_max for t in self._tiles), default=None)
        lon_min = min((t.lon_min for t in self._tiles), default=None)
        lon_max = max((t.lon_max for t in self._tiles), default=None)
        return {
            'map_dir': str(self.map_dir),
            'dem_tile_count': len(self._tiles),
            'point_obstacle_count': len(self._point_obstacles),
            'corridor_obstacle_count': len(self._corridor_obstacles),
            'bounds': (lat_min, lat_max, lon_min, lon_max) if lat_min is not None else None,
        }

    # =========================================================================
    # DEM 瓦片写入、导入与在线预下载（离线持久化）
    # =========================================================================

    def save_dem_tile(
        self,
        tile_id: str,
        lat_min: float,
        lat_max: float,
        lon_min: float,
        lon_max: float,
        elev_m: np.ndarray,
    ) -> Path:
        """将高程网格保存为离线 .npz 瓦片并立即加载到内存。"""
        arr = np.asarray(elev_m, dtype=np.float32)
        safe_id = ''.join(c if (c.isalnum() or c in ('_', '-', '.')) else '_' for c in tile_id)
        out_path = self.dem_dir / f'{safe_id}.npz'
        np.savez_compressed(
            str(out_path),
            lat_min=np.float64(lat_min),
            lat_max=np.float64(lat_max),
            lon_min=np.float64(lon_min),
            lon_max=np.float64(lon_max),
            elev_m=arr,
        )
        self._update_manifest(out_path, lat_min, lat_max, lon_min, lon_max)
        self.reload()
        return out_path

    def import_srtm_hgt(self, hgt_path: str) -> Path:
        """导入本地 NASA SRTM .hgt (1°×1° SRTM1/SRTM3) 高程文件至离线库。"""
        p = Path(hgt_path)
        name = p.stem.upper()
        if len(name) < 7 or name[0] not in ('N', 'S') or name[3] not in ('E', 'W'):
            raise ValueError(f'无法从文件名解析 SRTM 经纬度边界: {p.name}')
        lat_min = float(int(name[1:3])) * (1.0 if name[0] == 'N' else -1.0)
        lon_min = float(int(name[4:7])) * (1.0 if name[3] == 'E' else -1.0)

        raw = p.read_bytes()
        n_samples = len(raw) // 2
        dim = int(round(math.sqrt(n_samples)))
        if dim * dim != n_samples:
            raise ValueError(f'SRTM .hgt 文件大小无效: {len(raw)} bytes')
        vals = np.frombuffer(raw, dtype='>i2').reshape((dim, dim)).astype(np.float32)
        vals[vals <= -32768] = np.nan
        return self.save_dem_tile(f'srtm_{name}', lat_min, lat_min + 1.0, lon_min, lon_min + 1.0, vals)

    def _update_manifest(self, tile_path: Path, lat_min: float, lat_max: float, lon_min: float, lon_max: float) -> None:
        manifest = {}
        if self.manifest_path.is_file():
            try:
                manifest = json.loads(self.manifest_path.read_text(encoding='utf-8'))
            except Exception:
                manifest = {}
        sha = hashlib.sha256(tile_path.read_bytes()).hexdigest()
        manifest[tile_path.name] = {
            'lat_min': lat_min,
            'lat_max': lat_max,
            'lon_min': lon_min,
            'lon_max': lon_max,
            'sha256': sha,
        }
        self.manifest_path.write_text(json.dumps(manifest, indent=2, ensure_ascii=False), encoding='utf-8')

    def download_region_offline(
        self,
        lat_min: float,
        lat_max: float,
        lon_min: float,
        lon_max: float,
        zoom: int = 12,
        include_osm_towers: bool = True,
        progress_cb: Optional[Callable[[int, int, str], None]] = None,
        timeout_s: float = 15.0,
    ) -> Dict[str, int]:
        """
        地面站提前下载指定经纬度区域的离线三维地形 (AWS Terrarium 30m DEM) 与高塔/铁塔/高压线数据库。
        下载后永久保存在 `~/.usv_maps/`，后续规划与飞行完全离线运行。
        """
        from PIL import Image

        la0, la1 = min(lat_min, lat_max), max(lat_min, lat_max)
        lo0, lo1 = min(lon_min, lon_max), max(lon_min, lon_max)
        x0, y1 = _web_mercator_tile_xy(la0, lo0, zoom)
        x1, y0 = _web_mercator_tile_xy(la1, lo1, zoom)
        x_min, x_max = min(x0, x1), max(x0, x1)
        y_min, y_max = min(y0, y1), max(y0, y1)

        tile_coords = [(x, y) for x in range(x_min, x_max + 1) for y in range(y_min, y_max + 1)]
        total_steps = len(tile_coords) + (1 if include_osm_towers else 0)
        done = 0
        dem_saved = 0

        for tx, ty in tile_coords:
            done += 1
            tile_id = f'terrarium_z{zoom}_{tx}_{ty}'
            target_file = self.dem_dir / f'{tile_id}.npz'
            if progress_cb:
                progress_cb(done, total_steps, f'下载 DEM 高程瓦片 z{zoom}/{tx}/{ty}...')
            if not target_file.is_file():
                url = f'https://s3.amazonaws.com/elevation-tiles-prod/terrarium/{zoom}/{tx}/{ty}.png'
                req = urllib.request.Request(url, headers={'User-Agent': 'USV-Airship-GCS/1.0'})
                with urllib.request.urlopen(req, timeout=timeout_s) as resp:
                    img = Image.open(io.BytesIO(resp.read())).convert('RGB')
                    rgb = np.asarray(img, dtype=np.float32)
                    elev = (rgb[:, :, 0] * 256.0 + rgb[:, :, 1] + rgb[:, :, 2] / 256.0) - 32768.0
                    b_lat_min, b_lat_max, b_lon_min, b_lon_max = _web_mercator_tile_bounds(tx, ty, zoom)
                    self.save_dem_tile(tile_id, b_lat_min, b_lat_max, b_lon_min, b_lon_max, elev)
                    dem_saved += 1
            else:
                dem_saved += 1

        towers_added = 0
        corridors_added = 0
        if include_osm_towers:
            done += 1
            if progress_cb:
                progress_cb(done, total_steps, '同步区域高塔 / 高压铁塔 / 输电线走廊...')
            try:
                towers_added, corridors_added = self._download_osm_obstacles(la0, la1, lo0, lo1, timeout_s=timeout_s)
            except Exception:
                # OSM 超时或断网不阻断已成功下载的 DEM
                pass

        self.reload()
        return {
            'dem_tiles': dem_saved,
            'towers_added': towers_added,
            'corridors_added': corridors_added,
        }

    def _download_osm_obstacles(
        self, lat_min: float, lat_max: float, lon_min: float, lon_max: float, timeout_s: float = 20.0
    ) -> Tuple[int, int]:
        """从 OpenStreetMap Overpass 抓取区域内高压铁塔、输电线、通信塔、烟囱、风电塔并持久化到 SQLite。"""
        bbox = f'{lat_min:.6f},{lon_min:.6f},{lat_max:.6f},{lon_max:.6f}'
        query = f"""
        [out:json][timeout:20];
        (
          node["power"="tower"]({bbox});
          node["man_made"~"tower|mast|communications_tower|chimney"]({bbox});
          node["generator:source"="wind"]({bbox});
          way["power"="line"]({bbox});
        );
        out body;
        >;
        out skel qt;
        """
        data = urllib.parse.urlencode({'data': query}).encode('utf-8')
        req = urllib.request.Request(
            'https://overpass-api.de/api/interpreter',
            data=data,
            headers={'User-Agent': 'USV-Airship-GCS/1.0'},
        )
        with urllib.request.urlopen(req, timeout=timeout_s) as resp:
            payload = json.loads(resp.read().decode('utf-8'))

        elements = payload.get('elements', [])
        node_map = {
            e['id']: (float(e['lat']), float(e['lon']))
            for e in elements
            if e.get('type') == 'node' and 'lat' in e and 'lon' in e
        }

        towers_added = 0
        corridors_added = 0
        for el in elements:
            etype = el.get('type')
            tags = el.get('tags') or {}
            if etype == 'node' and tags:
                lat = float(el['lat'])
                lon = float(el['lon'])
                cat = self._classify_osm_tags(tags)
                if not cat:
                    continue
                h_m = self._parse_osm_height(tags, DEFAULT_OBSTACLE_HEIGHT_M.get(cat, 55.0))
                name = str(tags.get('name') or tags.get('ref') or f'{cat}_{el["id"]}')
                self.add_point_obstacle(
                    name=name,
                    category=cat,
                    lat=lat,
                    lon=lon,
                    height_m=h_m,
                    radius_m=DEFAULT_OBSTACLE_RADIUS_M.get(cat, 25.0),
                    source='osm',
                )
                towers_added += 1
            elif etype == 'way' and tags.get('power') == 'line':
                nds = [node_map[nid] for nid in el.get('nodes', []) if nid in node_map]
                if len(nds) >= 2:
                    h_m = self._parse_osm_height(tags, DEFAULT_OBSTACLE_HEIGHT_M['power_line'])
                    name = str(tags.get('name') or tags.get('ref') or f'power_line_{el["id"]}')
                    self.add_corridor_obstacle(
                        name=name,
                        category='power_line',
                        points=nds,
                        max_height_agl_m=h_m,
                        half_width_m=35.0,
                        source='osm',
                    )
                    corridors_added += 1
        return towers_added, corridors_added

    @staticmethod
    def _classify_osm_tags(tags: Dict[str, str]) -> Optional[str]:
        if tags.get('power') == 'tower':
            return 'power_tower'
        if tags.get('generator:source') == 'wind':
            return 'wind_turbine'
        mm = tags.get('man_made', '')
        if mm == 'communications_tower':
            return 'comm_tower'
        if mm == 'chimney':
            return 'chimney'
        if mm in ('tower', 'mast'):
            return 'tower'
        return None

    @staticmethod
    def _parse_osm_height(tags: Dict[str, str], default_m: float) -> float:
        raw = str(tags.get('height') or tags.get('est_height') or '').strip().lower()
        if not raw:
            return default_m
        raw = raw.replace('m', '').strip()
        try:
            v = float(raw)
            return v if 3.0 <= v <= 1000.0 else default_m
        except ValueError:
            return default_m

    # =========================================================================
    # 高耸障碍物 (高塔 / 铁塔 / 高压线走廊) CRUD
    # =========================================================================

    def add_point_obstacle(
        self,
        name: str,
        category: str,
        lat: float,
        lon: float,
        height_m: float,
        base_alt_amsl: Optional[float] = None,
        radius_m: float = 25.0,
        source: str = 'manual',
        notes: str = '',
    ) -> int:
        """添加一座高塔/铁塔/烟囱等三维点状障碍物。"""
        base = base_alt_amsl
        if base is None:
            dem_h = self.get_ground_elevation_amsl(lat, lon)
            base = float(dem_h) if dem_h is not None else 0.0
        top = float(base) + max(0.0, float(height_m))

        conn = sqlite3.connect(str(self.db_path), timeout=5)
        try:
            cur = conn.cursor()
            cur.execute(
                """
                INSERT INTO point_obstacles
                (name, category, lat, lon, base_alt_amsl, height_m, top_alt_amsl, radius_m, source, notes)
                VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
                """,
                (str(name), str(category), float(lat), float(lon), float(base), float(height_m), top, float(radius_m), str(source), str(notes)),
            )
            conn.commit()
            oid = int(cur.lastrowid)
        finally:
            conn.close()
        self._point_obstacles = self.list_point_obstacles()
        return oid

    def delete_point_obstacle(self, obstacle_id: int) -> None:
        conn = sqlite3.connect(str(self.db_path), timeout=5)
        try:
            conn.execute('DELETE FROM point_obstacles WHERE id = ?', (int(obstacle_id),))
            conn.commit()
        finally:
            conn.close()
        self._point_obstacles = self.list_point_obstacles()

    def list_point_obstacles(self) -> List[PointObstacle]:
        conn = sqlite3.connect(str(self.db_path), timeout=5)
        try:
            cur = conn.cursor()
            cur.execute(
                'SELECT id, name, category, lat, lon, base_alt_amsl, height_m, top_alt_amsl, radius_m, source, notes '
                'FROM point_obstacles ORDER BY id ASC'
            )
            return [
                PointObstacle(
                    id=int(r[0]), name=r[1], category=r[2], lat=float(r[3]), lon=float(r[4]),
                    base_alt_amsl=float(r[5]), height_m=float(r[6]), top_alt_amsl=float(r[7]),
                    radius_m=float(r[8]), source=r[9], notes=r[10],
                )
                for r in cur.fetchall()
            ]
        finally:
            conn.close()

    def add_corridor_obstacle(
        self,
        name: str,
        category: str,
        points: Sequence[Tuple[float, float]],
        max_height_agl_m: float = 55.0,
        top_alt_amsl: float = -1e6,
        half_width_m: float = 35.0,
        source: str = 'osm',
    ) -> int:
        pts = [[float(la), float(lo)] for la, lo in points]
        conn = sqlite3.connect(str(self.db_path), timeout=5)
        try:
            cur = conn.cursor()
            cur.execute(
                """
                INSERT INTO corridor_obstacles
                (name, category, points_json, max_height_agl_m, top_alt_amsl, half_width_m, source)
                VALUES (?, ?, ?, ?, ?, ?, ?)
                """,
                (str(name), str(category), json.dumps(pts), float(max_height_agl_m), float(top_alt_amsl), float(half_width_m), str(source)),
            )
            conn.commit()
            cid = int(cur.lastrowid)
        finally:
            conn.close()
        self._corridor_obstacles = self.list_corridor_obstacles()
        return cid

    def list_corridor_obstacles(self) -> List[CorridorObstacle]:
        conn = sqlite3.connect(str(self.db_path), timeout=5)
        try:
            cur = conn.cursor()
            cur.execute(
                'SELECT id, name, category, points_json, max_height_agl_m, top_alt_amsl, half_width_m, source '
                'FROM corridor_obstacles ORDER BY id ASC'
            )
            res: List[CorridorObstacle] = []
            for r in cur.fetchall():
                pts = [(float(p[0]), float(p[1])) for p in json.loads(r[3])]
                res.append(
                    CorridorObstacle(
                        id=int(r[0]), name=r[1], category=r[2], points=pts,
                        max_height_agl_m=float(r[4]), top_alt_amsl=float(r[5]),
                        half_width_m=float(r[6]), source=r[7],
                    )
                )
            return res
        finally:
            conn.close()

    # =========================================================================
    # 三维高程与障碍物联合查询
    # =========================================================================

    def get_ground_elevation_amsl(self, lat: float, lon: float) -> Optional[float]:
        """查询某经纬度处的离线 DEM 地表海拔 (AMSL, 米)。无离线瓦片覆盖时返回 None。"""
        best = None
        for tile in self._tiles:
            val = tile.query(lat, lon)
            if val is not None:
                best = val if best is None else max(best, val)
        return best

    def sample_dem_grid(
        self,
        lat_min: float,
        lat_max: float,
        lon_min: float,
        lon_max: float,
        rows: int = 96,
        cols: int = 96,
    ) -> Optional[np.ndarray]:
        """
        向量化快速采样指定经纬度视野的离线 DEM 高程网格 (rows, cols)，
        其中 row 0 对应 lat_max（北），row -1 对应 lat_min（南），用于交互地图高程彩图与等高线渲染。
        若视野内无任何瓦片覆盖则返回 None。
        """
        if not self._tiles:
            return None
        la0, la1 = min(float(lat_min), float(lat_max)), max(float(lat_min), float(lat_max))
        lo0, lo1 = min(float(lon_min), float(lon_max)), max(float(lon_min), float(lon_max))
        if (la1 - la0) < 1e-9 or (lo1 - lo0) < 1e-9:
            return None

        r_n = max(4, int(rows))
        c_n = max(4, int(cols))
        lats = np.linspace(la1, la0, r_n, dtype=np.float64)
        lons = np.linspace(lo0, lo1, c_n, dtype=np.float64)
        out = np.full((r_n, c_n), np.nan, dtype=np.float32)
        hit_any = False

        for tile in self._tiles:
            if tile.lat_max < la0 or tile.lat_min > la1 or tile.lon_max < lo0 or tile.lon_min > lo1:
                continue
            tr, tc = tile.elev_m.shape
            if tr < 2 or tc < 2:
                continue
            r_mask = (lats >= tile.lat_min) & (lats <= tile.lat_max)
            c_mask = (lons >= tile.lon_min) & (lons <= tile.lon_max)
            if not np.any(r_mask) or not np.any(c_mask):
                continue
            r_idx = np.nonzero(r_mask)[0]
            c_idx = np.nonzero(c_mask)[0]
            sub_lats = lats[r_idx]
            sub_lons = lons[c_idx]

            v = (tile.lat_max - sub_lats) / max(1e-12, tile.lat_max - tile.lat_min) * (tr - 1)
            u = (sub_lons - tile.lon_min) / max(1e-12, tile.lon_max - tile.lon_min) * (tc - 1)
            ri = np.clip(np.rint(v).astype(np.int32), 0, tr - 1)
            ci = np.clip(np.rint(u).astype(np.int32), 0, tc - 1)
            patch = tile.elev_m[np.ix_(ri, ci)]
            valid = np.isfinite(patch)
            if np.any(valid):
                hit_any = True
                target = out[np.ix_(r_idx, c_idx)]
                out[np.ix_(r_idx, c_idx)] = np.where(valid, patch, target)

        return out if hit_any else None

    def get_obstacle_top_amsl_at(
        self, lat: float, lon: float, extra_radius_m: float = 17.5
    ) -> Tuple[Optional[float], str]:
        """
        查询某经纬度（含飞艇安全包络半径 extra_radius_m）命中的所有高塔/铁塔与高压线走廊的最高海拔顶高。
        """
        max_top = None
        max_label = ''

        # 1) 点状高塔 / 铁塔 / 烟囱 / 风电塔
        for ob in self._point_obstacles:
            # 快速经纬度粗筛（~1°≈111km）
            if abs(lat - ob.lat) > 0.02 or abs(lon - ob.lon) > 0.02:
                continue
            d = GeoUtils.gps_to_xyz(lat, lon, 0.0, ob.lat, ob.lon, 0.0)
            dist_m = math.hypot(d['x'], d['y'])
            if dist_m <= (ob.radius_m + extra_radius_m):
                if max_top is None or ob.top_alt_amsl > max_top:
                    max_top = ob.top_alt_amsl
                    max_label = f'{ob.name}({ob.category},顶{ob.top_alt_amsl:.0f}m)'

        # 2) 高压输电线走廊
        for cor in self._corridor_obstacles:
            if len(cor.points) < 2:
                continue
            thresh = cor.half_width_m + extra_radius_m
            hit = False
            for i in range(len(cor.points) - 1):
                la1, lo1 = cor.points[i]
                la2, lo2 = cor.points[i + 1]
                if _point_to_segment_distance_m(lat, lon, la1, lo1, la2, lo2) <= thresh:
                    hit = True
                    break
            if hit:
                if cor.top_alt_amsl > -1e5:
                    c_top = cor.top_alt_amsl
                else:
                    g = self.get_ground_elevation_amsl(lat, lon)
                    c_top = (g if g is not None else 0.0) + cor.max_height_agl_m
                if max_top is None or c_top > max_top:
                    max_top = c_top
                    max_label = f'{cor.name}({cor.category},顶{c_top:.0f}m)'

        return max_top, max_label

    def get_max_surface_in_radius(
        self,
        lat: float,
        lon: float,
        radius_m: float = 75.0,
        body_radius_xy_m: float = 17.5,
        sample_step_m: float = 25.0,
    ) -> Tuple[Optional[float], Optional[float], str]:
        """
        扫描目标点周围半径 radius_m 圆域内的最高地表海拔与最高障碍物顶高。
        返回: (max_ground_amsl, max_obstacle_amsl, obstacle_label)
        """
        max_ground = self.get_ground_elevation_amsl(lat, lon)
        max_obs, obs_label = self.get_obstacle_top_amsl_at(lat, lon, extra_radius_m=radius_m + body_radius_xy_m)

        if self._tiles and radius_m > 1.0:
            rings = max(1, int(math.ceil(radius_m / max(10.0, sample_step_m))))
            for r_idx in range(1, rings + 1):
                r = radius_m * (r_idx / rings)
                n_ang = max(8, int(round(2.0 * math.pi * r / max(15.0, sample_step_m))))
                for k in range(n_ang):
                    ang = 2.0 * math.pi * k / n_ang
                    pt = GeoUtils.xyz_to_gps(r * math.cos(ang), r * math.sin(ang), 0.0, lat, lon, 0.0)
                    g = self.get_ground_elevation_amsl(pt['lat'], pt['lon'])
                    if g is not None:
                        max_ground = g if max_ground is None else max(max_ground, g)

        return max_ground, max_obs, obs_label

    def compute_safe_waypoint_altitude(
        self,
        lat: float,
        lon: float,
        requested_alt_amsl: float,
        clearance_m: float = 25.0,
        body_half_height_m: float = 4.4,
        scan_radius_m: float = 75.0,
        body_radius_xy_m: float = 17.5,
    ) -> WaypointAltitudeCheck:
        """
        飞艇设定目标点后，自动综合三维地形与高塔/铁塔计算最小安全海拔高度。
        """
        max_ground, max_obs, obs_label = self.get_max_surface_in_radius(
            lat, lon, radius_m=scan_radius_m, body_radius_xy_m=body_radius_xy_m
        )
        terrain_available = (max_ground is not None) or (max_obs is not None)
        g_val = float(max_ground) if max_ground is not None else -1e6
        o_val = float(max_obs) if max_obs is not None else -1e6
        highest = max(g_val, o_val)

        if not terrain_available:
            return WaypointAltitudeCheck(
                requested_alt_amsl=float(requested_alt_amsl),
                safe_alt_amsl=float(requested_alt_amsl),
                lifted_by_m=0.0,
                ground_amsl=0.0,
                obstacle_top_amsl=0.0,
                obstacle_label='',
                terrain_available=False,
            )

        min_safe = highest + float(body_half_height_m) + float(clearance_m)
        safe_alt = max(float(requested_alt_amsl), min_safe)
        lifted = max(0.0, safe_alt - float(requested_alt_amsl))
        return WaypointAltitudeCheck(
            requested_alt_amsl=float(requested_alt_amsl),
            safe_alt_amsl=round(safe_alt, 2),
            lifted_by_m=round(lifted, 2),
            ground_amsl=round(max_ground, 2) if max_ground is not None else 0.0,
            obstacle_top_amsl=round(max_obs, 2) if max_obs is not None else 0.0,
            obstacle_label=obs_label,
            terrain_available=True,
        )

    def sample_corridor_profile(
        self,
        lat1: float,
        lon1: float,
        lat2: float,
        lon2: float,
        half_width_m: float = 60.0,
        step_m: float = 25.0,
        body_radius_xy_m: float = 17.5,
    ) -> List[ProfileSample]:
        """沿两经纬度点连线进行三维走廊扫描（中心线 + 左右边界），返回剖面数组。"""
        delta = GeoUtils.gps_to_xyz(lat2, lon2, 0.0, lat1, lon1, 0.0)
        dx, dy = delta['x'], delta['y']
        dist_total = math.hypot(dx, dy)
        if dist_total < 1.0:
            g = self.get_ground_elevation_amsl(lat1, lon1) or 0.0
            o, lbl = self.get_obstacle_top_amsl_at(lat1, lon1, extra_radius_m=half_width_m + body_radius_xy_m)
            return [ProfileSample(0.0, lat1, lon1, g, o if o is not None else g, lbl)]

        ux, uy = dx / dist_total, dy / dist_total
        nx, ny = -uy, ux  # 左侧法向量
        n_steps = max(2, int(math.ceil(dist_total / max(5.0, step_m))) + 1)
        lateral_offsets = (0.0, -half_width_m, half_width_m) if half_width_m > 1.0 else (0.0,)

        samples: List[ProfileSample] = []
        for i in range(n_steps):
            s = dist_total * (i / (n_steps - 1))
            cx, cy = ux * s, uy * s
            c_gps = GeoUtils.xyz_to_gps(cx, cy, 0.0, lat1, lon1, 0.0)

            max_g = None
            for lat_off in lateral_offsets:
                pt = GeoUtils.xyz_to_gps(cx + nx * lat_off, cy + ny * lat_off, 0.0, lat1, lon1, 0.0)
                g = self.get_ground_elevation_amsl(pt['lat'], pt['lon'])
                if g is not None:
                    max_g = g if max_g is None else max(max_g, g)
            g_val = float(max_g) if max_g is not None else 0.0

            o_top, o_lbl = self.get_obstacle_top_amsl_at(
                c_gps['lat'], c_gps['lon'], extra_radius_m=half_width_m + body_radius_xy_m
            )
            o_val = float(o_top) if o_top is not None else g_val
            samples.append(
                ProfileSample(
                    dist_m=round(s, 2),
                    lat=c_gps['lat'],
                    lon=c_gps['lon'],
                    ground_amsl=round(g_val, 2),
                    obstacle_top_amsl=round(o_val, 2),
                    obstacle_label=o_lbl,
                )
            )
        return samples

    def plan_terrain_safe_waypoints(
        self,
        waypoints: Sequence[Dict[str, object]],
        clearance_m: float = 100.0,
        body_half_height_m: float = 4.4,
        scan_radius_m: float = 75.0,
        corridor_half_width_m: float = 60.0,
        max_climb_grade: float = 0.08,
        uniform_cruise_altitude: bool = True,
    ) -> Tuple[List[Dict[str, object]], List[str]]:
        """
        对整条经纬高连续航线进行自动安全高度检查与统一巡航高度规划：
        - 当 uniform_cruise_altitude=True（默认）：扫描整条规划路径（全部目标点圆域 + 全部相邻航段走廊）
          中的全局最高山体/高塔/铁塔海拔 H_max，将整条航线所有航点统一抬升至不低于
          H_max + body_half_height_m + clearance_m（默认至少高于路径最高点 100m），
          飞艇直接爬升至该高度后整个航段平飞保持，避免沿途反复起伏；
        - 当 uniform_cruise_altitude=False：保留逐点判高与航段中途越障插点模式。
        """
        if not waypoints:
            return [], []

        out: List[Dict[str, object]] = []
        notes: List[str] = []

        # 1) 逐点扫描并记录每点地表高程与全局最高障碍
        adjusted: List[Dict[str, object]] = []
        global_max_surface = -1e6
        global_max_source = ''
        any_terrain = False

        for idx, wp in enumerate(waypoints):
            item = dict(wp)
            lat = float(item['lat'])
            lon = float(item['lon'])
            alt_req = float(item['alt_amsl'])
            chk = self.compute_safe_waypoint_altitude(
                lat, lon, alt_req,
                clearance_m=clearance_m,
                body_half_height_m=body_half_height_m,
                scan_radius_m=scan_radius_m,
            )
            item['terrain_ground_amsl'] = chk.ground_amsl
            if chk.terrain_available:
                any_terrain = True
                pt_max = max(chk.ground_amsl, chk.obstacle_top_amsl)
                if pt_max > global_max_surface:
                    global_max_surface = pt_max
                    global_max_source = chk.obstacle_label or f'航点#{idx + 1}地形{chk.ground_amsl:.0f}m'
            if not uniform_cruise_altitude:
                item['alt_amsl'] = chk.safe_alt_amsl
                item['auto_lifted_m'] = chk.lifted_by_m
                if chk.lifted_by_m > 0.05:
                    src = chk.obstacle_label or f'地形{chk.ground_amsl:.0f}m'
                    notes.append(f'航点 #{idx + 1} 因 {src} 自动抬高 +{chk.lifted_by_m:.1f}m -> {chk.safe_alt_amsl:.1f}m AMSL')
            adjusted.append(item)

        if uniform_cruise_altitude:
            # 扫描所有相邻航段走廊，找出整条规划路径上的全局最高山体/高塔/铁塔
            for i in range(len(adjusted) - 1):
                w1 = adjusted[i]
                w2 = adjusted[i + 1]
                profile = self.sample_corridor_profile(
                    float(w1['lat']), float(w1['lon']),
                    float(w2['lat']), float(w2['lon']),
                    half_width_m=corridor_half_width_m,
                    step_m=25.0,
                )
                for s in profile:
                    surf = s.max_surface_amsl
                    if surf > global_max_surface:
                        any_terrain = True
                        global_max_surface = surf
                        global_max_source = s.obstacle_label or f'航段{i + 1}->{i + 2}山体{s.ground_amsl:.0f}m'

            max_req_alt = max(float(w['alt_amsl']) for w in adjusted)
            if any_terrain and global_max_surface > -1e5:
                uniform_alt = max(max_req_alt, round(global_max_surface + body_half_height_m + clearance_m, 2))
            else:
                uniform_alt = round(max_req_alt, 2)

            lifted_any = False
            for idx, item in enumerate(adjusted):
                orig_alt = float(item['alt_amsl'])
                item['alt_amsl'] = uniform_alt
                lifted = max(0.0, round(uniform_alt - orig_alt, 2))
                item['auto_lifted_m'] = lifted
                if lifted > 0.05:
                    lifted_any = True
                out.append(item)

            if lifted_any and any_terrain and global_max_surface > -1e5:
                notes.append(
                    f'全航线最高点 {global_max_source} ({global_max_surface:.1f}m)，'
                    f'全航段统一安全巡航高度设为 {uniform_alt:.1f}m AMSL (高出最高点 ≥{clearance_m:.0f}m)'
                )
            return out, notes

        # 2) 非统一高度模式：逐航段扫描山脊与铁塔走廊，必要时插入越障爬升过渡点
        out.append(adjusted[0])
        for i in range(len(adjusted) - 1):
            w1 = adjusted[i]
            w2 = adjusted[i + 1]
            profile = self.sample_corridor_profile(
                float(w1['lat']), float(w1['lon']),
                float(w2['lat']), float(w2['lon']),
                half_width_m=corridor_half_width_m,
                step_m=25.0,
            )
            if len(profile) >= 3:
                total_d = max(1.0, profile[-1].dist_m)
                a1 = float(w1['alt_amsl'])
                a2 = float(w2['alt_amsl'])
                worst_deficit = 0.0
                worst_sample: Optional[ProfileSample] = None
                worst_req_alt = 0.0
                for s in profile[1:-1]:
                    frac = s.dist_m / total_d
                    line_alt = a1 + (a2 - a1) * frac
                    req_alt = s.max_surface_amsl + body_half_height_m + clearance_m
                    deficit = req_alt - line_alt
                    if deficit > worst_deficit:
                        worst_deficit = deficit
                        worst_sample = s
                        worst_req_alt = req_alt

                if worst_sample is not None and worst_deficit > 0.5:
                    # 在障碍物前按气囊安全爬升坡度前置一段距离插入越障顶点
                    lead_d = min(worst_sample.dist_m * 0.5, worst_deficit / max(0.02, max_climb_grade))
                    insert_d = max(15.0, worst_sample.dist_m - lead_d)
                    delta = GeoUtils.gps_to_xyz(
                        float(w2['lat']), float(w2['lon']), 0.0,
                        float(w1['lat']), float(w1['lon']), 0.0,
                    )
                    frac_ins = insert_d / total_d
                    ins_gps = GeoUtils.xyz_to_gps(
                        delta['x'] * frac_ins, delta['y'] * frac_ins, 0.0,
                        float(w1['lat']), float(w1['lon']), 0.0,
                    )
                    out.append({
                        'name': f'越障爬升({i + 1}->{i + 2})',
                        'lat': round(ins_gps['lat'], 7),
                        'lon': round(ins_gps['lon'], 7),
                        'alt_amsl': round(worst_req_alt, 2),
                        'alt_mode': 'AMSL',
                        'hold_sec': 0.0,
                        'auto_inserted': True,
                        'terrain_ground_amsl': worst_sample.ground_amsl,
                        'auto_lifted_m': round(worst_deficit, 2),
                    })
                    src = worst_sample.obstacle_label or f'山体{worst_sample.ground_amsl:.0f}m'
                    notes.append(
                        f'航段 {i + 1}->{i + 2} 中途检测到 {src}，已自动插入越障安全高度点 ({worst_req_alt:.1f}m AMSL)'
                    )
            out.append(w2)

        return out, notes
