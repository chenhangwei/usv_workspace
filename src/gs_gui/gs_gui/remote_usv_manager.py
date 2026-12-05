"""
远程 USV 生命周期管理器（专业低资源版）

设计目标：
1. 零常驻 SSH 连接：远端通过 setsid/nohup 独立进程组运行，启动校验后 SSH 立即断开，
   地面站重启、关闭启动器或 Wi-Fi 瞬断均不会误杀远端任务中的 USV 节点。
2. 幂等启动与优雅停止：远端维护 ~/.usv_launcher/<usv_id>.pid 与轮转日志，
   重复启动前自动清理残留进程组防止串口占用；停止时按进程组 SIGTERM -> SIGKILL 优雅回收。
3. 低资源探测与连接复用：使用纯 Python TCP:22 探测替代高频 fork ping 子进程，
   并启用 OpenSSH ControlMaster 复用短连接，显著降低 CPU 与弱网握手开销。
"""

from dataclasses import dataclass
import os
import re
import shlex
import socket
import subprocess
from typing import Dict, List, Optional, Tuple


_SAFE_ID_RE = re.compile(r'^[A-Za-z0-9_.-]+$')


def _validate_usv_id(usv_id: str) -> str:
    if not usv_id or not _SAFE_ID_RE.match(usv_id):
        raise ValueError(f"非法的 USV ID: {usv_id!r}")
    return usv_id


@dataclass
class RemoteActionResult:
    """远程操作执行结果"""
    ok: bool
    message: str
    pid: Optional[int] = None
    output: str = ""


def parse_serial_fcu_url(fcu_url: str) -> Tuple[Optional[str], Optional[str], Optional[str]]:
    """
    解析 fcu_url 中的串口参数。
    仅识别 serial:///dev/xxx:baudrate 形式，其他协议（如 udp://）返回 (None, None, None)。
    """
    if not fcu_url or not fcu_url.startswith('serial://'):
        return None, None, None
    try:
        raw = fcu_url[len('serial://'):]
        if raw.startswith('/'):
            raw = raw[1:]
        if ':' not in raw:
            return None, None, None
        port, baud = raw.rsplit(':', 1)
        if not port.startswith('/'):
            port = '/' + port
        if port and baud:
            return 'false', port, baud
    except Exception:
        pass
    return None, None, None


def build_ros2_launch_args(usv_id: str, config: Dict) -> List[str]:
    """根据 usv_fleet.yaml 单机配置构建完整且安全的 usv_launch.py 参数列表"""
    namespace = str(config.get('namespace') or usv_id).strip()
    vehicle_type = str(config.get('vehicle_type', 'flying_sphere')).strip().lower() or 'flying_sphere'
    default_platform = '2d' if vehicle_type in ('usv_diff', 'usv') else '3d'
    platform_mode = str(config.get('platform_mode', default_platform)).strip().lower() or default_platform
    default_nav = 'rl' if vehicle_type in ('usv_diff', 'usv') else 'position'
    nav_mode = str(config.get('nav_mode', default_nav)).strip().lower() or default_nav
    rl_model = str(config.get('rl_policy_model', '') or '').strip()

    args = [
        f"namespace:={namespace}",
        f"platform_mode:={platform_mode}",
        f"vehicle_type:={vehicle_type}",
        f"nav_mode:={nav_mode}",
        f"rl_policy_enabled:={'true' if nav_mode == 'rl' else 'false'}",
    ]

    if 'reach_xy_threshold' in config and config['reach_xy_threshold'] is not None:
        args.append(f"reach_xy_threshold:={config['reach_xy_threshold']}")
    if 'reach_z_threshold' in config and config['reach_z_threshold'] is not None:
        args.append(f"reach_z_threshold:={config['reach_z_threshold']}")
    if 'default_altitude' in config and config['default_altitude'] is not None:
        args.append(f"takeoff_altitude:={config['default_altitude']}")
    if 'landing_altitude' in config and config['landing_altitude'] is not None:
        args.append(f"landing_altitude:={config['landing_altitude']}")
    if rl_model:
        args.append(f"rl_policy_model:={rl_model}")

    use_eth, serial_port, baudrate = parse_serial_fcu_url(str(config.get('fcu_url', '') or ''))
    if use_eth is not None:
        args.append(f"use_ethernet:={use_eth}")
    if serial_port is not None:
        args.append(f"serial_port:={serial_port}")
    if baudrate is not None:
        args.append(f"baudrate:={baudrate}")

    return args


class RemoteUsvManager:
    """基于短连接 SSH + 远端进程组管理的 USV 远程运维控制器"""

    def __init__(
        self,
        ssh_timeout: float = 8.0,
        ros_domain_id: int = 0,
        control_persist_sec: int = 60,
    ):
        self.ssh_timeout = max(2.0, float(ssh_timeout))
        self.ros_domain_id = int(ros_domain_id)
        self.control_persist_sec = int(control_persist_sec)
        self._control_dir = os.path.join('/tmp', f'usv_ssh_mux_{os.getuid()}')
        os.makedirs(self._control_dir, mode=0o700, exist_ok=True)

    def _build_ssh_base(self, username: str, hostname: str) -> List[str]:
        control_path = os.path.join(self._control_dir, 'cm_%C')
        return [
            'ssh',
            '-o', 'StrictHostKeyChecking=no',
            '-o', 'BatchMode=yes',
            '-o', f'ConnectTimeout={int(self.ssh_timeout)}',
            '-o', 'ServerAliveInterval=5',
            '-o', 'ServerAliveCountMax=2',
            '-o', 'ControlMaster=auto',
            '-o', f'ControlPath={control_path}',
            '-o', f'ControlPersist={self.control_persist_sec}s',
            f'{username}@{hostname}',
        ]

    def _run_ssh(
        self,
        username: str,
        hostname: str,
        remote_script: str,
        timeout: Optional[float] = None,
    ) -> subprocess.CompletedProcess:
        cmd = self._build_ssh_base(username, hostname) + ['bash', '-lc', remote_script]
        return subprocess.run(
            cmd,
            stdin=subprocess.DEVNULL,
            capture_output=True,
            text=True,
            timeout=timeout or (self.ssh_timeout + 12.0),
        )

    @staticmethod
    def check_ssh_reachable(hostname: str, port: int = 22, timeout: float = 1.0) -> bool:
        """纯 Python Socket 探测目标主机 SSH 端口（零子进程开销，不受禁 ping 影响）"""
        if not hostname:
            return False
        try:
            with socket.create_connection((hostname, port), timeout=timeout):
                return True
        except OSError:
            return False

    def start_usv(self, usv_id: str, config: Dict) -> RemoteActionResult:
        """
        在远端以独立进程组(setsid)启动 USV 节点，校验存活后立即返回。
        若远端存在同 usv_id 残留进程组，先优雅清理，确保幂等与串口无冲突。
        """
        hostname = config.get('hostname', '')
        username = config.get('username', '')
        workspace = config.get('workspace', '')
        if not hostname or not username or not workspace:
            return RemoteActionResult(False, f"{usv_id} 配置缺少 hostname/username/workspace")

        try:
            _validate_usv_id(usv_id)
        except ValueError as e:
            return RemoteActionResult(False, str(e))

        launch_args = build_ros2_launch_args(usv_id, config)
        launch_args_str = ' '.join(shlex.quote(arg) for arg in launch_args)
        ws_q = shlex.quote(workspace)
        domain_id = int(config.get('ros_domain_id', self.ros_domain_id))

        # 远端脚本：校验工作空间 -> 清理同 ID 残留进程组 -> 轮转日志 -> setsid 后台启动 -> 1.5s 存活检查
        remote_script = f"""
set -e
STATE_DIR="$HOME/.usv_launcher"
mkdir -p "$STATE_DIR"
PID_FILE="$STATE_DIR/{usv_id}.pid"
LOG_FILE="$STATE_DIR/{usv_id}.log"

if [ ! -f {ws_q}/install/setup.bash ]; then
    echo "WORKSPACE_MISSING:{workspace}/install/setup.bash" >&2
    exit 2
fi

# 幂等清理旧进程组（避免串口冲突与重复节点）
if [ -f "$PID_FILE" ]; then
    OLD_PID=$(cat "$PID_FILE" 2>/dev/null || true)
    if [ -n "$OLD_PID" ] && kill -0 "$OLD_PID" 2>/dev/null; then
        kill -TERM -- "-$OLD_PID" 2>/dev/null || kill -TERM "$OLD_PID" 2>/dev/null || true
        for _ in 1 2 3 4 5 6; do
            kill -0 "$OLD_PID" 2>/dev/null || break
            sleep 0.5
        done
        if kill -0 "$OLD_PID" 2>/dev/null; then
            kill -KILL -- "-$OLD_PID" 2>/dev/null || kill -KILL "$OLD_PID" 2>/dev/null || true
        fi
    fi
    rm -f "$PID_FILE"
fi

# 轮转上一份日志，防止单文件无限增长
if [ -f "$LOG_FILE" ]; then
    mv -f "$LOG_FILE" "$LOG_FILE.prev" 2>/dev/null || true
fi

export ROS_DOMAIN_ID={domain_id}
source /opt/ros/jazzy/setup.bash 2>/dev/null || source /opt/ros/*/setup.bash
source {ws_q}/install/setup.bash

# setsid 创建独立进程组，重定向 stdin/stdout/stderr 使 SSH 立即释放
setsid nohup ros2 launch usv_bringup usv_launch.py {launch_args_str} > "$LOG_FILE" 2>&1 < /dev/null &
NEW_PID=$!
echo "$NEW_PID" > "$PID_FILE"

# 快速失败校验（1.5s 后确认未秒退）
sleep 1.5
if kill -0 "$NEW_PID" 2>/dev/null; then
    echo "STARTED_PID=$NEW_PID"
    exit 0
else
    rm -f "$PID_FILE"
    echo "LAUNCH_FAILED_TAIL:" >&2
    tail -n 15 "$LOG_FILE" >&2 || true
    exit 3
fi
""".strip()

        try:
            res = self._run_ssh(username, hostname, remote_script, timeout=self.ssh_timeout + 15.0)
        except subprocess.TimeoutExpired:
            return RemoteActionResult(False, f"{usv_id} SSH 连接或启动校验超时 ({hostname})")
        except Exception as e:
            return RemoteActionResult(False, f"{usv_id} SSH 调用异常: {e}")

        if res.returncode == 0:
            pid = None
            for line in res.stdout.splitlines():
                if line.startswith('STARTED_PID='):
                    try:
                        pid = int(line.split('=', 1)[1].strip())
                    except ValueError:
                        pass
            return RemoteActionResult(
                True,
                f"{usv_id} 远端独立启动成功 (PGID={pid or '?'}, 日志: ~/.usv_launcher/{usv_id}.log)",
                pid=pid,
                output=res.stdout.strip(),
            )

        err = (res.stderr or res.stdout or '').strip()
        if 'Permission denied' in err or 'Host key verification failed' in err:
            err = f"SSH 免密认证失败，请执行 ssh-copy-id {username}@{hostname} ({err})"
        elif 'WORKSPACE_MISSING:' in err:
            err = f"远端未找到工作空间或未编译: {workspace}/install/setup.bash"
        return RemoteActionResult(False, f"{usv_id} 启动失败 (code={res.returncode}): {err}", output=err)

    def stop_usv(self, usv_id: str, config: Dict) -> RemoteActionResult:
        """优雅停止远端 USV 节点进程组（SIGTERM -> 等待 -> SIGKILL 兜底）"""
        try:
            _validate_usv_id(usv_id)
        except ValueError as e:
            return RemoteActionResult(False, str(e))

        hostname = config.get('hostname', '')
        username = config.get('username', '')
        if not hostname or not username:
            return RemoteActionResult(False, f"{usv_id} 配置缺少 hostname/username")

        remote_script = f"""
STATE_DIR="$HOME/.usv_launcher"
PID_FILE="$STATE_DIR/{usv_id}.pid"
STOPPED=0

if [ -f "$PID_FILE" ]; then
    PID=$(cat "$PID_FILE" 2>/dev/null || true)
    if [ -n "$PID" ] && kill -0 "$PID" 2>/dev/null; then
        kill -TERM -- "-$PID" 2>/dev/null || kill -TERM "$PID" 2>/dev/null || true
        for _ in 1 2 3 4 5 6 7 8; do
            kill -0 "$PID" 2>/dev/null || break
            sleep 0.5
        done
        if kill -0 "$PID" 2>/dev/null; then
            kill -KILL -- "-$PID" 2>/dev/null || kill -KILL "$PID" 2>/dev/null || true
        fi
        STOPPED=1
    fi
    rm -f "$PID_FILE"
fi

# 兜底：若非由本启动器拉起但存在同命名空间 ros2 launch，尝试温和终止
if [ "$STOPPED" -eq 0 ]; then
    PIDS=$(pgrep -f "usv_launch.py.*namespace:={usv_id}" 2>/dev/null || true)
    if [ -n "$PIDS" ]; then
        kill -TERM $PIDS 2>/dev/null || true
        sleep 1
        STOPPED=1
    fi
fi

if [ "$STOPPED" -eq 1 ]; then
    echo "STOPPED"
else
    echo "NOT_RUNNING"
fi
""".strip()

        try:
            res = self._run_ssh(username, hostname, remote_script, timeout=self.ssh_timeout + 10.0)
        except subprocess.TimeoutExpired:
            return RemoteActionResult(False, f"{usv_id} 停止超时 ({hostname})")
        except Exception as e:
            return RemoteActionResult(False, f"{usv_id} 停止异常: {e}")

        if res.returncode == 0:
            if 'NOT_RUNNING' in res.stdout:
                return RemoteActionResult(True, f"{usv_id} 远端未检测到运行中的节点")
            return RemoteActionResult(True, f"{usv_id} 远端节点已优雅停止")

        err = (res.stderr or res.stdout or '未知错误').strip()
        return RemoteActionResult(False, f"{usv_id} 停止失败 (code={res.returncode}): {err}")

    def fetch_logs(self, usv_id: str, config: Dict, lines: int = 60) -> RemoteActionResult:
        """拉取远端 USV 启动日志尾部内容"""
        try:
            _validate_usv_id(usv_id)
        except ValueError as e:
            return RemoteActionResult(False, str(e))

        hostname = config.get('hostname', '')
        username = config.get('username', '')
        if not hostname or not username:
            return RemoteActionResult(False, f"{usv_id} 配置缺少 hostname/username")

        n = max(10, min(int(lines), 500))
        remote_script = f"""
LOG_FILE="$HOME/.usv_launcher/{usv_id}.log"
if [ -f "$LOG_FILE" ]; then
    tail -n {n} "$LOG_FILE"
else
    echo "暂无远端日志 ($LOG_FILE 不存在)"
fi
""".strip()

        try:
            res = self._run_ssh(username, hostname, remote_script, timeout=self.ssh_timeout + 5.0)
        except subprocess.TimeoutExpired:
            return RemoteActionResult(False, f"拉取 {usv_id} 日志超时")
        except Exception as e:
            return RemoteActionResult(False, f"拉取 {usv_id} 日志异常: {e}")

        if res.returncode == 0:
            return RemoteActionResult(True, f"已获取 {usv_id} 最近 {n} 行日志", output=res.stdout)
        err = (res.stderr or res.stdout or '未知错误').strip()
        return RemoteActionResult(False, f"拉取 {usv_id} 日志失败: {err}")
