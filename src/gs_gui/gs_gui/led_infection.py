"""
LED 3D 互动与传染处理器模块
支持：
1. 3D 欧氏距离判定（包含 Z 轴高度差，避免水面船与高空飞艇水平投影重合时误传染）
2. 异构安全包络自适应触发半径：max(基础传染距离, safety_radius_a + safety_radius_b + margin)
3. 混色/传染颜色平滑传递，离开范围后下发 clear_infect 无损恢复原演出光场
"""


class LedInfectionHandler:
    def __init__(self, node, blend_ratio: float = 0.0, radius_margin: float = 1.5):
        self.node = node
        # blend_ratio=0.0 表示完全跟随传染源颜色；(0, 1) 表示与目标原色混合融合
        self.blend_ratio = max(0.0, min(1.0, float(blend_ratio)))
        self.radius_margin = max(0.0, float(radius_margin))

    def check_usv_infect(self):
        """
        检查 USV 之间的 3D LED 传染逻辑。
        传染模式下，被传染的载具会实时跟随（或融合）传染源的 LED 颜色变化。
        """
        usv_list = list(self.node.usv_states.values())
        n = len(usv_list)
        if n < 2:
            return

        infect_pairs = set()
        for i in range(n):
            for j in range(i + 1, n):
                usv_a = usv_list[i]
                usv_b = usv_list[j]
                id_a = usv_a['namespace']
                id_b = usv_b['namespace']

                distance_squared = self._calculate_distance_squared(usv_a, usv_b)
                threshold_sq = self._effective_threshold_squared(usv_a, usv_b)
                if distance_squared <= threshold_sq:
                    src_id, dst_id, src_color, _src_mode = self._determine_infection_source(
                        id_a, id_b)
                    infect_pairs.add((src_id, dst_id))
                    self.node._usv_infection_sources[dst_id] = src_id
                    self.node._usv_infecting.add(dst_id)

                    self._record_original_led_mode(dst_id)
                    target_color = self._compute_infected_color(dst_id, src_color)
                    self._send_infection_command(dst_id, target_color)

        if infect_pairs:
            for src_id in {pair[0] for pair in infect_pairs}:
                self.propagate_color_update(src_id)

        self._restore_led_modes(infect_pairs)

    def _effective_threshold_squared(self, usv_a, usv_b) -> float:
        """结合基础传染距离与异构载具 safety_radius，计算 3D 有效传染半径平方。"""
        base_sq = float(getattr(self.node, 'INFECTION_DISTANCE_SQUARED', 4.0))
        ra = float(usv_a.get('safety_radius', 0.0) or 0.0)
        rb = float(usv_b.get('safety_radius', 0.0) or 0.0)
        if ra > 0.0 or rb > 0.0:
            envelope = ra + rb + self.radius_margin
            return max(base_sq, envelope * envelope)
        return base_sq

    def _calculate_distance_squared(self, usv_a, usv_b):
        """
        计算两个载具之间的 3D 距离平方 (含 Z 轴高度差)。
        """
        pos_a = usv_a.get('position', {})
        pos_b = usv_b.get('position', {})
        try:
            xa, ya, za = float(pos_a.get('x', 0.0)), float(pos_a.get('y', 0.0)), float(pos_a.get('z', 0.0))
            xb, yb, zb = float(pos_b.get('x', 0.0)), float(pos_b.get('y', 0.0)), float(pos_b.get('z', 0.0))
            return (xa - xb) ** 2 + (ya - yb) ** 2 + (za - zb) ** 2
        except Exception:
            return float('inf')

    def _compute_infected_color(self, dst_id, src_color):
        """根据 blend_ratio 计算纯传染色或混色结果。"""
        if self.blend_ratio <= 0.0:
            return src_color
        orig = self.node._usv_led_modes.get(dst_id)
        if not orig or len(orig[1]) < 3:
            return src_color
        dst_color = orig[1]
        r = self.blend_ratio
        return [
            int(round(src_color[i] * (1.0 - r) + dst_color[i] * r))
            for i in range(3)
        ]

    def _determine_infection_source(self, id_a, id_b):
        """
        确定两个USV之间的LED传染源和目标。
        传染源基于 USV ID 的字符串排序决定（ID靠前为源）。
        """
        # 从本地状态字典中获取 LED 状态
        state_a = self.node._usv_current_led_state.get(
            id_a, {'mode': 'color_switching', 'color': [255, 0, 0]})
        state_b = self.node._usv_current_led_state.get(
            id_b, {'mode': 'color_switching', 'color': [255, 0, 0]})

        # 以编号字符串排序，靠前为主
        if id_a < id_b:
            src_id, dst_id = id_a, id_b
            src_color = list(state_a.get('color', [255, 0, 0]))
            src_mode = state_a.get('mode', 'color_switching')
        else:
            src_id, dst_id = id_b, id_a
            src_color = list(state_b.get('color', [255, 0, 0]))
            src_mode = state_b.get('mode', 'color_switching')

        # 返回传染源信息
        return src_id, dst_id, src_color, src_mode

    def _record_original_led_mode(self, dst_id):
        """
        在开始传染前，记录目标 USV 的原始 LED 模式和颜色。
        """
        # 从本地状态字典中获取原始 LED 状态 ---
        if dst_id not in self.node._usv_led_modes:
            # 始终使用本地维护的状态作为原始状态
            original_state = self.node._usv_current_led_state.get(
                dst_id, {'mode': 'color_switching', 'color': [255, 0, 0]})
            dst_led_mode = original_state.get('mode', 'color_switching')
            dst_led_color = list(original_state.get('color', [255, 0, 0]))

            self.node._usv_led_modes[dst_id] = (dst_led_mode, dst_led_color)

    def _send_infection_command(self, dst_id, src_color):
        """
        发送LED传染命令
        """
        if not isinstance(src_color, (list, tuple)) or len(src_color) < 3:
            return

        sanitized = [max(0, min(255, int(c))) for c in src_color[:3]]

        # 构造传染命令
        infect_cmd = f"color_infect|{sanitized[0]},{sanitized[1]},{sanitized[2]}"
        # 检查目标USV是否存在对应的LED发布者
        if dst_id in self.node.usv_manager.led_pubs:
            # 创建消息
            from std_msgs.msg import String
            msg = String()
            msg.data = infect_cmd
            # 将消息添加到发布队列
            self.node.publish_queue.put((self.node.usv_manager.led_pubs[dst_id], msg))

    def _restore_led_modes(self, infect_pairs):
        """
        恢复离开传染范围的 USV 的 LED 模式：
        向机载端发送 clear_infect，直接退出传染优先级层以无损恢复下层光效。
        """
        for dst_id in list(self.node._usv_led_modes.keys()):
            if not any(dst_id == pair[1] for pair in infect_pairs):
                if dst_id in self.node.usv_manager.led_pubs:
                    from std_msgs.msg import String
                    msg = String()
                    msg.data = 'clear_infect'
                    self.node.publish_queue.put((self.node.usv_manager.led_pubs[dst_id], msg))
                del self.node._usv_led_modes[dst_id]
                self.node._usv_infection_sources.pop(dst_id, None)
                self.node._usv_infecting.discard(dst_id)

    def propagate_color_update(self, src_id):
        """当传染源颜色变化时，同步更新所有被传染的USV。"""
        state = self.node._usv_current_led_state.get(src_id)
        if not state:
            return

        color = state.get('color')
        if not isinstance(color, (list, tuple)) or len(color) < 3:
            return

        sanitized = [max(0, min(255, int(c))) for c in color[:3]]

        for dst_id, mapped_src in list(self.node._usv_infection_sources.items()):
            if mapped_src != src_id:
                continue
            self._record_original_led_mode(dst_id)
            self._send_infection_command(dst_id, sanitized)