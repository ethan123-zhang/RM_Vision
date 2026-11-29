#!/usr/bin/env bash
# 双车哨兵入口的启停（计划任务 3.2）：独立 ROS 域 + 独立 Gazebo Transport 分区。
#
#   ./run_sentry_two_car.sh [scenario:=clear] [gui:=true] [camera:=true]   启动
#   ./run_sentry_two_car.sh stop                                           只停本次入口
#   ./run_sentry_two_car.sh status                                         看任务状态
#
# 隔离口径（计划「接口约定」）：
#   * ROS_DOMAIN_ID 默认 46（旧单车入口是 45），不会互相看见；
#   * GZ_PARTITION 默认 sentry_two_car，gz 话题（含高并发的 pose/info）不跨分区。
#   验收脚本必须在同一 shell 环境里跑（同一组 domain/partition）。
#
# 清场口径：
#   1) 先杀**本次入口记录的进程组**（启动时 setsid 出来的那个会话）；
#   2) 再按"本项目 domain"扫一遍残余进程（读 /proc/<pid>/environ 的 ROS_DOMAIN_ID）；
#   别的 domain 的进程一律不动，也不碰 /dev/shm/fastrtps*（并行域隔离要用）。
set -uo pipefail

WS="${HOME}/sentry_ws"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-46}"
export GZ_PARTITION="${GZ_PARTITION:-sentry_two_car}"
LOG="${SENTRY_TWO_CAR_LOG:-/tmp/sentry_nav/two_car.log}"
STATE_DIR="${SENTRY_TWO_CAR_STATE:-/tmp/sentry_two_car}"
PGID_FILE="${STATE_DIR}/launch.pgid"

# 注意：新增节点一定要加进 PATTERN（任务 1 的教训：漏了 omni_cmd_adapter 就会留孤儿）
PATTERN='gz sim|gz-sim-server|ros2 launch sentry|parameter_bridge|ros_gz_sim|odin1_sim_bridge|pointcloud_to_laserscan|robot_state_publisher|safety_scan_relay|omni_cmd_adapter\.py|controller_manager|spawner|map_click\.py|nav2_|map_server|controller_server|planner_server|bt_navigator|behavior_server|smoother_server|waypoint_follower|velocity_smoother|collision_monitor|route_server|docking_server|lifecycle_manager|scenario_car\.py|two_car_mission\.py|spin_permit\.py|observation_gimbal\.py'

domain_pids() {
  local p d
  for p in $(pgrep -f "$PATTERN" 2>/dev/null); do
    [ "$p" = "$$" ] && continue
    d=$(tr '\0' '\n' < "/proc/$p/environ" 2>/dev/null | sed -n 's/^ROS_DOMAIN_ID=//p' | head -1)
    [ -z "$d" ] && continue
    [ "$d" = "$ROS_DOMAIN_ID" ] && echo "$p"
  done
}

# 同一 ROS 域 3 min 内二次起栈的已知坑（任务 0/1 都踩过）：上一个 participant 的
# FastRTPS 共享内存文件还在 /dev/shm，新栈起来后出现"action 已 ready 但 map_server
# change_state 超时 / 代价地图 no map received / TF 缺 odom"这类假故障。
# 只删**没有进程在用**的文件：被 mmap、被 fd 打开、或被 flock 住的都保留（sem.* 一律保留）。
cleanup_stale_shm() {
  local f base p fd used kept=0 removed=0
  for f in /dev/shm/fastrtps_*; do
    [ -e "$f" ] || continue
    base=$(basename "$f")
    case "$base" in sem.*) kept=$((kept+1)); continue;; esac
    used=0
    if command -v flock >/dev/null 2>&1; then
      if ! flock -n "$f" -c true 2>/dev/null; then used=1; fi
    fi
    if [ "$used" = 0 ]; then
      for p in /proc/[0-9]*; do
        [ -r "$p/maps" ] || continue
        if grep -qF -- "$base" "$p/maps" 2>/dev/null; then used=1; break; fi
        for fd in "$p"/fd/*; do
          if [ "$(readlink "$fd" 2>/dev/null)" = "$f" ]; then used=1; break 2; fi
        done
      done
    fi
    if [ "$used" = 0 ]; then
      rm -f "$f" && removed=$((removed+1))
    else
      kept=$((kept+1))
    fi
  done
  echo "[run_sentry_two_car] stale shm 清理: removed=${removed} kept=${kept}"
}

cleanup() {
  local pg pids sig
  if [ -f "$PGID_FILE" ]; then
    pg=$(cat "$PGID_FILE" 2>/dev/null || true)
    if [ -n "${pg:-}" ] && kill -0 "$pg" 2>/dev/null; then
      echo "[run_sentry_two_car] TERM 本次入口进程组 $pg"
      kill -TERM -- "-$pg" 2>/dev/null || true
      sleep 3
      kill -KILL -- "-$pg" 2>/dev/null || true
      sleep 1
    fi
    rm -f "$PGID_FILE"
  fi
  pids=$(domain_pids)
  if [ -n "$pids" ]; then
    echo "[run_sentry_two_car] TERM domain ${ROS_DOMAIN_ID} 残余: $(echo "$pids" | tr '\n' ' ')"
    for sig in TERM KILL; do
      for p in $pids; do kill -"$sig" "$p" 2>/dev/null || true; done
      sleep 3
      pids=$(domain_pids)
      [ -z "$pids" ] && break
    done
  fi
  sleep 1
  echo "[run_sentry_two_car] remaining in domain ${ROS_DOMAIN_ID}: $(domain_pids | tr '\n' ' ')"
  cleanup_stale_shm
}

set +u
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
# shellcheck disable=SC1091
source "${HOME}/lidar_ws/install/setup.bash"
# shellcheck disable=SC1091
source "${WS}/install/setup.bash"
set -u

if [ "${1:-}" = "stop" ]; then
  cleanup
  exit 0
fi

if [ "${1:-}" = "status" ]; then
  echo "[run_sentry_two_car] domain ${ROS_DOMAIN_ID} partition ${GZ_PARTITION}"
  echo "  nodes: $(ros2 node list 2>/dev/null | wc -l)"
  echo "  match_started: $(timeout 5 ros2 topic echo --once /sim/match_started 2>/dev/null | grep -m1 data || echo none)"
  echo "  mission_state: $(timeout 5 ros2 topic echo --once /sentry/mission_state 2>/dev/null | grep -m1 data || echo none)"
  for n in map_server controller_server planner_server bt_navigator collision_monitor; do
    printf '  %-18s %s\n' "$n" "$(ros2 lifecycle get "/$n" 2>&1 | head -1)"
  done
  exit 0
fi

cleanup
mkdir -p "$(dirname "$LOG")" "$STATE_DIR"

# 等上一个栈的 action 从 ROS 图里真的消失（刚 kill 掉时 daemon 缓存还会报它存在，
# 会让下面的"等 /navigate_to_pose"立刻返回，验收脚本反而接到正在死的世界上）
for _ in $(seq 1 15); do
  if ! ros2 action list -t 2>/dev/null | grep -q 'navigate_to_pose'; then
    break
  fi
  sleep 1
done

echo "[run_sentry_two_car] ROS_DOMAIN_ID=${ROS_DOMAIN_ID} GZ_PARTITION=${GZ_PARTITION}" \
     "launching sentry_two_car (args: ${*:-none})"
setsid nohup ros2 launch sentry_bringup sentry_two_car.launch.py "$@" \
  > "$LOG" 2>&1 < /dev/null &
echo $! > "$PGID_FILE"

ok=0
for _ in $(seq 1 90); do
  if ros2 action list -t 2>/dev/null | grep -q 'navigate_to_pose'; then
    ok=1
    break
  fi
  sleep 2
done

if [ "$ok" != 1 ]; then
  echo "[run_sentry_two_car] FAIL: /navigate_to_pose not ready in 180 s; tail of $LOG:"
  tail -40 "$LOG"
  exit 1
fi

echo "[run_sentry_two_car] OK  action=/navigate_to_pose  log=$LOG"
echo "[run_sentry_two_car] 开赛信号与任务状态用 ./run_sentry_two_car.sh status 查；" \
     "退出用 ./run_sentry_two_car.sh stop"
tail -3 "$LOG"
exit 0