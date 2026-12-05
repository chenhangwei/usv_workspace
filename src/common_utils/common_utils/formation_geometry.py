#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
3D 异构集群编队几何、动态算子与最优无交叉指派共享库

由地面站 (gs_gui) 与机载编队跟随节点 (usv_control) 共同引用，
确保预览、最优指派与 10Hz 机载实时计算的数学模型严格一致。

领队局部坐标系约定：
- along: 沿领队航向方向 (负值 = 后方)
- cross: 垂直于航向方向 (正值 = 右侧, 负值 = 左侧)
- vertical: 相对领队的垂直高度偏移 (正值 = 更高, 负值 = 更低; 2D 水面船自动忽略)
"""

from dataclasses import dataclass
from enum import IntEnum
import itertools
import math
from typing import Dict, List, Optional, Sequence, Tuple


class FormationType(IntEnum):
    """编队类型枚举（与 common_interfaces/msg/FormationConfig.msg 严格对齐）。"""
    V_SHAPE = 0            # 人字形
    LINE = 1               # 横排一字形
    DIAMOND = 2            # 菱形
    TRIANGLE = 3           # 三角形
    COLUMN = 4             # 纵列一字形
    S_SHAPE = 5            # S形 (动态蛇行)
    ESCORT = 6             # 平面护卫环绕
    MOTHERSHIP_ESCORT = 7  # 母舰立体护航 (3D 双层环绕)
    SKY_WATER_MIRROR = 8   # 天地镜像 (海空上下对称)
    HELIX_3D = 9           # 3D 螺旋阶梯
    CROWN_3D = 10          # 立体皇冠 / 莲花


class FormationYawMode(IntEnum):
    """跟随者航向演绎模式。"""
    FOLLOW_LEADER = 0  # 同向领队
    INWARD = 1         # 面向领队/中心
    OUTWARD = 2        # 背向领队/中心
    TANGENT = 3        # 沿公转切线


@dataclass
class FormationOffset:
    """单个跟随者在领队 3D 局部坐标系中的偏移量。"""
    along: float = 0.0
    cross: float = 0.0
    vertical: float = 0.0


@dataclass
class DynamicFormationParams:
    """可组合的动态编队演清算子参数。"""
    orbit_angular_vel: float = 0.0   # rad/s
    breathing_amp: float = 0.0       # 半径缩放比例 (如 0.25 = ±25%)
    breathing_period: float = 8.0    # s
    wave_3d_amp: float = 0.0         # m (3D 垂直起伏振幅)
    wave_3d_period: float = 8.0      # s
    s_shape_period: float = 10.0     # s
    phase_step: float = math.pi / 2  # 相邻跟随者相位差 (rad)


class FormationCalculator:
    """3D 异构编队偏移量计算器。"""

    @staticmethod
    def compute_offsets(
        formation_type: int,
        num_followers: int,
        spacing_along: float,
        spacing_cross: float,
        spacing_vertical: float = 0.0,
    ) -> List[FormationOffset]:
        if num_followers <= 0:
            return []
        try:
            ftype = FormationType(int(formation_type))
        except ValueError:
            ftype = FormationType.V_SHAPE

        dx = max(0.3, float(spacing_along))
        dy = max(0.3, float(spacing_cross))
        dz = float(spacing_vertical)

        if ftype == FormationType.V_SHAPE:
            return FormationCalculator._v_shape(num_followers, dx, dy, dz)
        if ftype == FormationType.LINE:
            return FormationCalculator._line(num_followers, dy, dz)
        if ftype == FormationType.DIAMOND:
            return FormationCalculator._diamond(num_followers, dx, dy, dz)
        if ftype == FormationType.TRIANGLE:
            return FormationCalculator._triangle(num_followers, dx, dy, dz)
        if ftype == FormationType.COLUMN:
            return FormationCalculator._column(num_followers, dx, dz)
        if ftype == FormationType.S_SHAPE:
            return FormationCalculator._column(num_followers, dx, dz)
        if ftype == FormationType.ESCORT:
            return FormationCalculator._escort(num_followers, dx, dz)
        if ftype == FormationType.MOTHERSHIP_ESCORT:
            return FormationCalculator._mothership_escort(num_followers, dx, dz)
        if ftype == FormationType.SKY_WATER_MIRROR:
            return FormationCalculator._sky_water_mirror(num_followers, dx, dy, dz)
        if ftype == FormationType.HELIX_3D:
            return FormationCalculator._helix_3d(num_followers, dx, dz)
        if ftype == FormationType.CROWN_3D:
            return FormationCalculator._crown_3d(num_followers, dx, dz)
        return FormationCalculator._v_shape(num_followers, dx, dy, dz)

    @staticmethod
    def _v_shape(n: int, dx: float, dy: float, dz: float) -> List[FormationOffset]:
        offsets = []
        for i in range(n):
            row = (i // 2) + 1
            cross = -row * dy if i % 2 == 0 else row * dy
            offsets.append(FormationOffset(along=-row * dx, cross=cross, vertical=-row * dz))
        return offsets

    @staticmethod
    def _line(n: int, dy: float, dz: float) -> List[FormationOffset]:
        offsets = []
        for i in range(n):
            rank = (i // 2) + 1
            cross = -rank * dy if i % 2 == 0 else rank * dy
            offsets.append(FormationOffset(along=0.0, cross=cross, vertical=0.0 if abs(dz) < 1e-6 else -rank * dz * 0.5))
        return offsets

    @staticmethod
    def _column(n: int, dx: float, dz: float) -> List[FormationOffset]:
        return [FormationOffset(along=-(i + 1) * dx, cross=0.0, vertical=-(i + 1) * dz) for i in range(n)]

    @staticmethod
    def _escort(n: int, radius: float, dz: float) -> List[FormationOffset]:
        offsets = []
        for i in range(n):
            angle = math.pi + 2.0 * math.pi * i / max(n, 1)
            offsets.append(FormationOffset(
                along=radius * math.cos(angle),
                cross=radius * math.sin(angle),
                vertical=dz,
            ))
        return offsets

    @staticmethod
    def _diamond(n: int, dx: float, dy: float, dz: float) -> List[FormationOffset]:
        offsets = []
        row = 1
        placed = 0
        while placed < n:
            if row % 2 == 1:
                if placed < n:
                    offsets.append(FormationOffset(along=-row * dx, cross=-dy, vertical=-row * dz * 0.5))
                    placed += 1
                if placed < n:
                    offsets.append(FormationOffset(along=-row * dx, cross=dy, vertical=-row * dz * 0.5))
                    placed += 1
            else:
                if placed < n:
                    offsets.append(FormationOffset(along=-row * dx, cross=0.0, vertical=-row * dz * 0.5))
                    placed += 1
            row += 1
        return offsets

    @staticmethod
    def _triangle(n: int, dx: float, dy: float, dz: float) -> List[FormationOffset]:
        offsets = []
        placed = 0
        row = 1
        while placed < n:
            count_in_row = row + 1
            total_width = (count_in_row - 1) * dy
            start_cross = -total_width / 2.0
            for j in range(count_in_row):
                if placed >= n:
                    break
                offsets.append(FormationOffset(
                    along=-row * dx,
                    cross=start_cross + j * dy,
                    vertical=-row * dz * 0.5,
                ))
                placed += 1
            row += 1
        return offsets

    @staticmethod
    def _mothership_escort(n: int, radius: float, dz: float) -> List[FormationOffset]:
        """
        母舰立体护航：领队（如高空飞艇）居上方中心，
        偶数序号居中层伴飞圈 (r, -dz)，奇数序号居下层外扩护卫圈 (1.35r, -2dz)。
        """
        layer_dz = abs(dz) if abs(dz) > 0.1 else 2.5
        offsets = []
        for i in range(n):
            angle = math.pi + 2.0 * math.pi * i / max(n, 1)
            is_outer = (i % 2 == 1)
            r = radius * (1.35 if is_outer else 1.0)
            v = -layer_dz * (2.0 if is_outer else 1.0)
            offsets.append(FormationOffset(along=r * math.cos(angle), cross=r * math.sin(angle), vertical=v))
        return offsets

    @staticmethod
    def _sky_water_mirror(n: int, radius: float, dy: float, dz: float) -> List[FormationOffset]:
        """
        天地镜像：成对在水平投影上对称排列，每对一上一下形成海空呼应。
        """
        layer_dz = abs(dz) if abs(dz) > 0.1 else 2.0
        offsets = []
        pairs = (n + 1) // 2
        for i in range(n):
            pair_idx = i // 2
            angle = -math.pi / 2 + 2.0 * math.pi * pair_idx / max(pairs, 1)
            r = max(radius, dy)
            v = layer_dz if (i % 2 == 0) else -layer_dz
            offsets.append(FormationOffset(along=r * math.cos(angle), cross=r * math.sin(angle), vertical=v))
        return offsets

    @staticmethod
    def _helix_3d(n: int, radius: float, dz: float) -> List[FormationOffset]:
        """3D 螺旋阶梯：绕中心旋转且高度等步长递升/递降。"""
        step_dz = dz if abs(dz) > 0.1 else 1.2
        offsets = []
        for i in range(n):
            angle = 2.0 * math.pi * i / max(n, 1)
            v = (i - (n - 1) / 2.0) * step_dz
            offsets.append(FormationOffset(along=radius * math.cos(angle), cross=radius * math.sin(angle), vertical=v))
        return offsets

    @staticmethod
    def _crown_3d(n: int, radius: float, dz: float) -> List[FormationOffset]:
        """立体皇冠/莲花：圆环上高低顶点交替起伏。"""
        crown_dz = abs(dz) if abs(dz) > 0.1 else 1.5
        offsets = []
        for i in range(n):
            angle = 2.0 * math.pi * i / max(n, 1)
            v = crown_dz if (i % 2 == 0) else -crown_dz * 0.5
            r = radius * (1.0 if i % 2 == 0 else 0.85)
            offsets.append(FormationOffset(along=r * math.cos(angle), cross=r * math.sin(angle), vertical=v))
        return offsets


def apply_dynamic_modifiers(
    base: FormationOffset,
    formation_type: int,
    follower_index: int,
    spacing_cross: float,
    elapsed: float,
    dyn: DynamicFormationParams,
) -> FormationOffset:
    """在静态 3D 偏移上叠加可组合动态演清算子（S形/呼吸/公转/3D波浪）。"""
    along = base.along
    cross = base.cross
    vertical = base.vertical

    # 1. 兼容经典 S 形横向正弦摆动
    if int(formation_type) == int(FormationType.S_SHAPE) and dyn.s_shape_period > 0.1:
        omega_s = 2.0 * math.pi / dyn.s_shape_period
        phase = follower_index * dyn.phase_step
        cross += spacing_cross * math.sin(omega_s * elapsed - phase)

    # 2. 呼吸伸缩算子（水平半径周期缩放）
    if abs(dyn.breathing_amp) > 1e-4 and dyn.breathing_period > 0.2:
        scale = 1.0 + dyn.breathing_amp * math.sin(2.0 * math.pi * elapsed / dyn.breathing_period)
        scale = max(0.3, scale)
        along *= scale
        cross *= scale

    # 3. 公转算子（绕领队垂直轴旋转）
    if abs(dyn.orbit_angular_vel) > 1e-4:
        theta = dyn.orbit_angular_vel * elapsed
        cos_t = math.cos(theta)
        sin_t = math.sin(theta)
        new_along = along * cos_t - cross * sin_t
        new_cross = along * sin_t + cross * cos_t
        along, cross = new_along, new_cross

    # 4. 3D 波浪算子（垂直方向相位波）
    if abs(dyn.wave_3d_amp) > 1e-4 and dyn.wave_3d_period > 0.2:
        omega_w = 2.0 * math.pi / dyn.wave_3d_period
        phase = follower_index * dyn.phase_step
        vertical += dyn.wave_3d_amp * math.sin(omega_w * elapsed - phase)

    return FormationOffset(along=along, cross=cross, vertical=vertical)


def smoothstep_offset(
    old_offset: FormationOffset,
    new_offset: FormationOffset,
    progress: float,
    stagger_dz: float = 0.0,
) -> FormationOffset:
    """
    Smoothstep 平滑队形变换插值；可选在过渡中段注入临时错层高度 stagger_dz * sin(π*s) 防止交叉碰撞。
    """
    p = max(0.0, min(1.0, float(progress)))
    s = p * p * (3.0 - 2.0 * p)
    bump = stagger_dz * math.sin(math.pi * s) if abs(stagger_dz) > 1e-4 else 0.0
    return FormationOffset(
        along=old_offset.along + (new_offset.along - old_offset.along) * s,
        cross=old_offset.cross + (new_offset.cross - old_offset.cross) * s,
        vertical=old_offset.vertical + (new_offset.vertical - old_offset.vertical) * s + bump,
    )


def local_offset_to_enu(
    leader_x: float,
    leader_y: float,
    leader_z: float,
    leader_yaw: float,
    offset: FormationOffset,
) -> Tuple[float, float, float]:
    """领队局部 3D 偏移 (along, cross, vertical) -> ENU 全局坐标 (x, y, z)。"""
    tx = leader_x + offset.along * math.cos(leader_yaw) + offset.cross * math.sin(leader_yaw)
    ty = leader_y + offset.along * math.sin(leader_yaw) - offset.cross * math.cos(leader_yaw)
    tz = leader_z + offset.vertical
    return (tx, ty, tz)


def compute_desired_yaw(
    yaw_mode: int,
    leader_yaw: float,
    leader_xy: Tuple[float, float],
    target_xy: Tuple[float, float],
    orbit_angular_vel: float = 0.0,
) -> Tuple[float, bool]:
    """
    根据航向演绎模式计算目标偏航角及是否显式启用偏航控制。

    Returns:
        (desired_yaw, enable_yaw)
    """
    try:
        mode = FormationYawMode(int(yaw_mode))
    except ValueError:
        mode = FormationYawMode.FOLLOW_LEADER

    if mode == FormationYawMode.FOLLOW_LEADER:
        return leader_yaw, False

    dx = leader_xy[0] - target_xy[0]
    dy = leader_xy[1] - target_xy[1]
    if math.hypot(dx, dy) < 1e-4:
        return leader_yaw, False

    inward_yaw = math.atan2(dy, dx)
    if mode == FormationYawMode.INWARD:
        return inward_yaw, True
    if mode == FormationYawMode.OUTWARD:
        outward = inward_yaw + math.pi
        return math.atan2(math.sin(outward), math.cos(outward)), True
    if mode == FormationYawMode.TANGENT:
        sign = 1.0 if orbit_angular_vel >= 0.0 else -1.0
        tang = inward_yaw + sign * (math.pi / 2.0)
        return math.atan2(math.sin(tang), math.cos(tang)), True
    return leader_yaw, False


def assign_followers_to_slots(
    follower_ids: Sequence[str],
    current_positions: Dict[str, Tuple[float, float, float]],
    slot_world_positions: Sequence[Tuple[float, float, float]],
    platform_modes: Optional[Dict[str, str]] = None,
) -> List[str]:
    """
    最优无交叉槽位指派：重新排序 follower_ids，使 follower[k] 匹配 slot[k] 的总位移代价最小。
    同时对 2D 水面载具施加高 Z 槽位惩罚，确保水面船优先留在低/水面槽位。

    - N <= 8 时求全局精确最优解；
    - N > 8 时使用贪心 + 2-opt 局部最优交换。
    """
    fids = list(follower_ids)
    n = len(fids)
    if n <= 1 or len(slot_world_positions) < n:
        return fids

    pmodes = platform_modes or {}

    def pair_cost(fid: str, slot_idx: int) -> float:
        pos = current_positions.get(fid)
        sx, sy, sz = slot_world_positions[slot_idx]
        if pos is None:
            base = 0.0
        else:
            dx = pos[0] - sx
            dy = pos[1] - sy
            dz = (pos[2] - sz) if pmodes.get(fid, '3d') != '2d' else 0.0
            base = math.sqrt(dx * dx + dy * dy + dz * dz)
        # 2D 载具尽量不占用高空槽位
        if pmodes.get(fid, '3d') == '2d' and sz > 0.5:
            base += 50.0 * sz
        return base

    cost_matrix = [[pair_cost(fid, j) for j in range(n)] for fid in fids]

    if n <= 8:
        best_perm = None
        best_cost = float('inf')
        for perm in itertools.permutations(range(n)):
            # perm[slot_idx] = follower_idx
            total = sum(cost_matrix[perm[slot]][slot] for slot in range(n))
            if total < best_cost:
                best_cost = total
                best_perm = perm
        if best_perm is not None:
            return [fids[idx] for idx in best_perm]
        return fids

    # N > 8: 贪心初始化 + 2-opt 改进
    used = set()
    assignment = [-1] * n
    for slot in range(n):
        best_f = min((i for i in range(n) if i not in used), key=lambda i: cost_matrix[i][slot])
        assignment[slot] = best_f
        used.add(best_f)

    improved = True
    while improved:
        improved = False
        for a in range(n):
            for b in range(a + 1, n):
                fa, fb = assignment[a], assignment[b]
                if cost_matrix[fa][b] + cost_matrix[fb][a] + 1e-6 < cost_matrix[fa][a] + cost_matrix[fb][b]:
                    assignment[a], assignment[b] = fb, fa
                    improved = True

    return [fids[idx] for idx in assignment]


def validate_heterogeneous_spacing(
    offsets: Sequence[FormationOffset],
    follower_radii: Sequence[float],
    leader_radius: float = 0.5,
    safety_factor: float = 1.2,
) -> Tuple[bool, float]:
    """
    校验异构编队各槽位之间及与领队之间是否满足安全包络距离。

    Returns:
        (is_safe, recommended_scale)
        - is_safe: True 表示所有两两间距均 >= safety_factor * (r_i + r_j)
        - recommended_scale: 若不安全，建议放大间距的最小倍数 (>= 1.0)
    """
    if not offsets:
        return True, 1.0

    # 索引 0 为领队 (0, 0, 0)，后续为跟随者
    pts = [(0.0, 0.0, 0.0)] + [(o.along, o.cross, o.vertical) for o in offsets]
    radii = [max(0.2, float(leader_radius))] + [
        max(0.2, float(follower_radii[i]) if i < len(follower_radii) else 0.5)
        for i in range(len(offsets))
    ]

    min_ratio = float('inf')
    for i in range(len(pts)):
        for j in range(i + 1, len(pts)):
            dist = math.sqrt(
                (pts[i][0] - pts[j][0]) ** 2
                + (pts[i][1] - pts[j][1]) ** 2
                + (pts[i][2] - pts[j][2]) ** 2
            )
            req = safety_factor * (radii[i] + radii[j])
            if req > 1e-6:
                ratio = dist / req
                if ratio < min_ratio:
                    min_ratio = ratio

    if min_ratio >= 1.0:
        return True, 1.0
    if min_ratio <= 1e-3:
        return False, 2.0
    return False, round(1.0 / min_ratio, 2)
