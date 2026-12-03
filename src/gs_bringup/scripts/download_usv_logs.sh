#!/usr/bin/env bash
# =============================================================================
# 异构集群 2D/3D 导航与 RL 策略日志下载脚本 (v21 — PX4 进化版)
#
# 自动从 gs_bringup/config/usv_fleet.yaml 读取各载具 IP/用户名，
# 支持同时下载 nav_log_*.csv(.gz) 与 policy_trace_*.jsonl，并可直接调用
# analyze_nav_log.py 生成进化版 3D/2D HTML + Markdown 诊断报告。
#
# 用法:
#   bash ~/usv_workspace/src/gs_bringup/scripts/download_usv_logs.sh
#   bash ~/usv_workspace/src/gs_bringup/scripts/download_usv_logs.sh --usv 2
#   bash ~/usv_workspace/src/gs_bringup/scripts/download_usv_logs.sh --all
#   bash ~/usv_workspace/src/gs_bringup/scripts/download_usv_logs.sh --list
#   bash ~/usv_workspace/src/gs_bringup/scripts/download_usv_logs.sh --report
# =============================================================================
set -e

FLEET_YAML="${HOME}/usv_workspace/src/gs_bringup/config/usv_fleet.yaml"
REMOTE_LOG_DIR="~/usv_logs"
LOCAL_LOG_DIR="${HOME}/usv_logs/remote_downloaded"
mkdir -p "$LOCAL_LOG_DIR"

declare -A USV_IP_MAP=(
  [1]="192.168.68.55"
  [2]="192.168.68.54"
  [3]="192.168.68.52"
  [4]="192.168.68.53"
)
USV_USER="chenhangwei"

if [[ -f "$FLEET_YAML" ]]; then
  while IFS='|' read -r idx host user; do
    if [[ -n "$idx" && -n "$host" ]]; then
      USV_IP_MAP["$idx"]="$host"
      [[ -n "$user" ]] && USV_USER="$user"
    fi
  done < <(python3 - "$FLEET_YAML" <<'PY'
import re, sys, yaml
with open(sys.argv[1], 'r', encoding='utf-8') as f:
    cfg = yaml.safe_load(f) or {}
for uid, item in (cfg.get('usv_fleet') or {}).items():
    if isinstance(item, dict) and item.get('enabled', True):
        m = re.search(r'(\d+)$', str(uid))
        if m:
            print(f"{int(m.group(1))}|{item.get('hostname','')}|{item.get('username','')}")
PY
  )
fi

SELECTED_USV="all"
MODE="latest"
AUTO_REPORT=0

while [[ $# -gt 0 ]]; do
  case "$1" in
    --usv) SELECTED_USV="$2"; shift 2 ;;
    --usv=*) SELECTED_USV="${1#*=}"; shift ;;
    --all) MODE="all"; shift ;;
    --list) MODE="list"; shift ;;
    --report) AUTO_REPORT=1; shift ;;
    *) shift ;;
  esac
done

sync_one_usv() {
  local id="$1"
  local host="${USV_IP_MAP[$id]:-}"
  [[ -z "$host" ]] && return 0
  local ns
  ns=$(printf "usv_%02d" "$id")
  local dst="${LOCAL_LOG_DIR}/${ns}"
  mkdir -p "$dst"

  if [[ "$MODE" == "list" ]]; then
    echo "=== ${ns} (${host}) ==="
    ssh -o ConnectTimeout=4 "${USV_USER}@${host}" \
      "ls -lt ${REMOTE_LOG_DIR}/nav_log_* ${REMOTE_LOG_DIR}/policy_trace_* 2>/dev/null | head -10" || echo "  (无法连接或无日志)"
    return 0
  fi

  echo ">>> 正在同步 ${ns} (${USV_USER}@${host})..."
  if [[ "$MODE" == "all" ]]; then
    scp -o ConnectTimeout=5 "${USV_USER}@${host}:${REMOTE_LOG_DIR}/nav_log_*" "$dst/" 2>/dev/null || true
    scp -o ConnectTimeout=5 "${USV_USER}@${host}:${REMOTE_LOG_DIR}/policy_trace_*" "$dst/" 2>/dev/null || true
  else
    local latest_nav latest_trace
    latest_nav=$(ssh -o ConnectTimeout=4 "${USV_USER}@${host}" "ls -t ${REMOTE_LOG_DIR}/nav_log_* 2>/dev/null | head -1" || true)
    latest_trace=$(ssh -o ConnectTimeout=4 "${USV_USER}@${host}" "ls -t ${REMOTE_LOG_DIR}/policy_trace_* 2>/dev/null | head -1" || true)
    [[ -n "$latest_nav" ]] && scp -o ConnectTimeout=5 "${USV_USER}@${host}:${latest_nav}" "$dst/"
    [[ -n "$latest_trace" ]] && scp -o ConnectTimeout=5 "${USV_USER}@${host}:${latest_trace}" "$dst/"
  fi
  echo "    已保存至: ${dst}"
}

if [[ "$SELECTED_USV" == "all" ]]; then
  for id in $(printf '%s\n' "${!USV_IP_MAP[@]}" | sort -n); do
    sync_one_usv "$id"
  done
else
  sync_one_usv "$SELECTED_USV"
fi

if [[ "$AUTO_REPORT" -eq 1 && "$MODE" != "list" ]]; then
  python3 "${HOME}/usv_workspace/src/tools/analyze_nav_log.py" "$LOCAL_LOG_DIR"
fi
