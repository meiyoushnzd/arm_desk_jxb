#!/bin/bash
# 把 MKS CANable 2.0 S（SLCAN 固件，USB 串口）收成 SocketCAN 的 can0。
# 拔掉再插入后，udev 会再调用本脚本。
#
#   sudo ./scripts/can0.sh up        立刻建立 can0
#   sudo ./scripts/can0.sh down      关掉 can0
#   ./scripts/can0.sh status         查看串口和 can0
#   sudo ./scripts/can0.sh install   写入开机/插拔自动执行

set -u

VENDOR="16d0"
PRODUCT="117e"
IFACE="can0"
# slcand -s：5 = 250 kbit/s，与机械臂协议一致。
SLCAN_SPEED="5"
LOCK="/run/lock/jxb-can0.lock"
SELF="$(readlink -f "$0")"

log() {
  echo "can0: $*"
  command -v logger >/dev/null 2>&1 && logger -t jxb-can0 "$*" || true
}

need_root() {
  if [ "$(id -u)" -ne 0 ]; then
    log "请用 sudo 运行：$0 $*"
    exit 1
  fi
}

with_lock() {
  mkdir -p /run/lock
  exec 9>"$LOCK"
  flock -w 15 9
}

find_tty() {
  local node dev vendor product i
  for node in /dev/ttyACM*; do
    [ -e "$node" ] || continue
    dev="$(readlink -f "/sys/class/tty/${node#/dev}")"
    for i in 1 2 3 4 5 6 7 8; do
      dev="$(dirname "$dev")"
      [ -f "$dev/idVendor" ] || continue
      vendor="$(tr -d '[:space:]' < "$dev/idVendor")"
      product="$(tr -d '[:space:]' < "$dev/idProduct")"
      if [ "$vendor" = "$VENDOR" ] && [ "$product" = "$PRODUCT" ]; then
        echo "$node"
        return 0
      fi
      break
    done
  done
  return 1
}

slcand_pids() {
  local pid
  for pid in $(pgrep -x slcand 2>/dev/null || true); do
    echo "$pid"
  done
}

iface_exists() {
  ip link show "$IFACE" >/dev/null 2>&1
}

iface_up() {
  ip -o link show "$IFACE" 2>/dev/null | grep -q 'UP'
}

stop_slcand() {
  local pid
  for pid in $(slcand_pids); do
    kill "$pid" 2>/dev/null || true
  done
  local i
  for i in 1 2 3 4 5 6 7 8 9 10; do
    [ -z "$(slcand_pids)" ] && break
    sleep 0.2
  done
  for pid in $(slcand_pids); do
    kill -9 "$pid" 2>/dev/null || true
  done
}

cmd_down() {
  need_root down
  with_lock
  stop_slcand
  if iface_exists; then
    ip link set "$IFACE" down 2>/dev/null || true
  fi
  local i
  for i in 1 2 3 4 5 6 7 8 9 10; do
    iface_exists || break
    sleep 0.2
  done
  if iface_exists; then
    log "$IFACE 仍在，旧的 slcand 没有释放接口"
    exit 1
  fi
  log "已关闭"
}

cmd_up() {
  need_root up
  with_lock
  if ! command -v slcand >/dev/null 2>&1; then
    log "没有 slcand，先执行：sudo apt-get install -y can-utils"
    exit 1
  fi
  modprobe can
  modprobe can_raw
  modprobe slcan

  local tty i
  tty=""
  for i in 1 2 3 4 5 6 7 8 9 10; do
    tty="$(find_tty || true)"
    [ -n "$tty" ] && break
    sleep 0.2
  done
  if [ -z "$tty" ]; then
    log "没有找到 CANable（USB ${VENDOR}:${PRODUCT}）。确认适配器已插入虚拟机。"
    exit 1
  fi

  if iface_up; then
    local pid cmd
    for pid in $(slcand_pids); do
      cmd="$(tr '\0' ' ' < "/proc/$pid/cmdline" 2>/dev/null || true)"
      case "$cmd" in
        *"$tty"*)
          log "$IFACE 已在 $tty 上，波特率 250 kbit/s"
          exit 0
          ;;
      esac
    done
  fi

  stop_slcand
  if iface_exists; then
    ip link set "$IFACE" down 2>/dev/null || true
  fi
  for i in 1 2 3 4 5 6 7 8 9 10; do
    iface_exists || break
    sleep 0.2
  done

  slcand -o -c -s"$SLCAN_SPEED" "$tty" "$IFACE"
  for i in 1 2 3 4 5 6 7 8 9 10; do
    iface_exists && break
    sleep 0.1
  done
  if ! iface_exists; then
    log "slcand 没有创建 $IFACE（串口 $tty）"
    exit 1
  fi
  ip link set "$IFACE" txqueuelen 1000
  ip link set "$IFACE" up
  log "$IFACE 已启动：$tty，250 kbit/s"
}

cmd_status() {
  local tty
  tty="$(find_tty || true)"
  if [ -n "$tty" ]; then
    echo "适配器：$tty"
  else
    echo "适配器：未插入"
  fi
  if iface_exists; then
    ip -br link show "$IFACE"
  else
    echo "$IFACE：不存在"
  fi
  local pid
  for pid in $(slcand_pids); do
    echo "slcand $pid：$(tr '\0' ' ' < "/proc/$pid/cmdline")"
  done
}

cmd_install() {
  need_root install
  local rules="/etc/udev/rules.d/99-jxb-canable.rules"
  local unit="/etc/systemd/system/jxb-can0@.service"
  cat > "$rules" <<EOF
# MKS CANable 2.0 S 插入后建立 can0
ACTION=="add", SUBSYSTEM=="tty", ATTRS{idVendor}=="${VENDOR}", ATTRS{idProduct}=="${PRODUCT}", TAG+="systemd", ENV{SYSTEMD_WANTS}="jxb-can0@%k.service"
EOF
  cat > "$unit" <<EOF
[Unit]
Description=Bring up CANable %I as can0
BindsTo=dev-%i.device
After=dev-%i.device

[Service]
Type=oneshot
RemainAfterExit=yes
ExecStart=${SELF} up
ExecStop=${SELF} down
TimeoutStartSec=20
EOF
  chmod 644 "$rules" "$unit"
  systemctl daemon-reload
  udevadm control --reload
  log "已安装。拔插适配器后会自动执行 ${SELF}"
  cmd_up || true
}

usage() {
  echo "用法: sudo $0 up | down | install"
  echo "      $0 status"
}

case "${1:-}" in
  up) cmd_up ;;
  down) cmd_down ;;
  status) cmd_status ;;
  install) cmd_install ;;
  *) usage; exit 2 ;;
esac
