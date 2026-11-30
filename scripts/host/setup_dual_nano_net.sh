#!/usr/bin/env bash
# ==============================================================================
# setup_dual_nano_net.sh —— 双 Orin Nano 静态 IP 配置 + 赛场内核级禁用无线电脚本
# 运行平台：Orin Nano 8GB 宿主机 (JetPack 6.2.1 Ubuntu 22.04) [队长专属]
# 合规依据：《RM 2027 机器人制作规范》S22/S23 & 《RMUL 2027 比赛规则》R3
#           严禁搭载/开启 Wi-Fi (2.4G/5G) 或蓝牙无线信号！
# 用法：
#   Nano-A (自瞄板)：sudo bash scripts/host/setup_dual_nano_net.sh --role nano-a --iface eno1
#   Nano-B (导航板)：sudo bash scripts/host/setup_dual_nano_net.sh --role nano-b --iface eno1
#   恢复实验室无线（仅场下调试）：sudo bash scripts/host/setup_dual_nano_net.sh --enable-wifi-lab-only
# ==============================================================================
set -euo pipefail

ROLE=""
IFACE="eno1"
LAB_WIFI_RESTORE=0

while [[ $# -gt 0 ]]; do
  case "$1" in
    --role)
      ROLE="$2"
      shift 2
      ;;
    --iface)
      IFACE="$2"
      shift 2
      ;;
    --enable-wifi-lab-only)
      LAB_WIFI_RESTORE=1
      shift 1
      ;;
    *)
      echo "[ERROR] Unknown argument: $1"
      echo "Usage: sudo bash $0 --role <nano-a|nano-b> [--iface eno1]"
      exit 1
      ;;
  esac
done

if [[ $EUID -ne 0 ]]; then
  echo "[ERROR] 请使用 sudo 在宿主机以 root 权限执行本脚本！"
  exit 1
fi

if [[ "$LAB_WIFI_RESTORE" -eq 1 ]]; then
  echo "[WARN] 仅限实验室场下恢复无线网卡！上检录台前必须重新运行 --role 封禁无线！"
  rm -f /etc/modprobe.d/robovigor-disable-wireless.conf
  rfkill unblock all || true
  nmcli radio all on || true
  echo "[OK] 已解除无线封禁（请重启或重新加载驱动生效）。"
  exit 0
fi

case "$ROLE" in
  nano-a)
    STATIC_IP="192.168.10.1/24"
    PROFILE="vision"
    ;;
  nano-b)
    STATIC_IP="192.168.10.2/24"
    PROFILE="nav"
    ;;
  *)
    echo "[ERROR] --role 必须指定为 nano-a 或 nano-b"
    exit 1
    ;;
esac

echo "============================================================"
echo " Configuring Orin Nano Role : ${ROLE} (${STATIC_IP})"
echo " Wired Ethernet Interface   : ${IFACE}"
echo " Docker Compose Profile     : ${PROFILE}"
echo "============================================================"

# 1. 写入角色标识文件供 systemd robovigor-sentry.service 读取
mkdir -p /etc/robovigor
cat > /etc/robovigor/sentry_env.conf <<EOF
SENTRY_ROLE=${ROLE}
COMPOSE_PROFILE=${PROFILE}
ROS_DOMAIN_ID=1
EOF

# 2. 配置有线千兆网口静态 IP (192.168.10.0/24 车内交换机局域网)
CONN_NAME="robovigor-wired-${ROLE}"
if command -v nmcli >/dev/null 2>&1; then
  nmcli connection delete "${CONN_NAME}" >/dev/null 2>&1 || true
  nmcli connection add type ethernet con-name "${CONN_NAME}" ifname "${IFACE}" \
    ipv4.method manual ipv4.addresses "${STATIC_IP}" \
    ipv6.method ignore autoconnect yes
  nmcli connection up "${CONN_NAME}" || echo "[WARN] 网线暂未插入，插入交换机后将自动激活 ${STATIC_IP}"
fi

# 3. 赛场红线防护：软硬件双重彻底封禁 Wi-Fi 与 Bluetooth (S22 / R3)
echo "[INFO] 正在执行赛场无线电封禁 (rfkill + nmcli + modprobe blacklist)..."
if command -v nmcli >/dev/null 2>&1; then
  nmcli radio wifi off || true
  nmcli radio all off || true
fi
if command -v rfkill >/dev/null 2>&1; then
  rfkill block wifi || true
  rfkill block bluetooth || true
  rfkill block all || true
fi
systemctl disable --now bluetooth.service >/dev/null 2>&1 || true
systemctl disable --now wpa_supplicant.service >/dev/null 2>&1 || true

cat > /etc/modprobe.d/robovigor-disable-wireless.conf <<'EOF'
# RMUL 2027 Rule S22/R3: Strictly block onboard Wi-Fi & Bluetooth kernel modules
blacklist iwlwifi
blacklist iwlmvm
blacklist rtw88_core
blacklist rtw88_pci
blacklist rtw88_8822ce
blacklist btusb
blacklist btrtl
blacklist btbcm
blacklist btintel
EOF

# 4. 开启 Orin Nano 高性能锁频模式 (MAXN / 25W) 并扩容网络 UDP 缓冲区（防双雷达丢包）
cat > /etc/sysctl.d/99-robovigor-net.conf <<'EOF'
net.core.rmem_max=26214400
net.core.rmem_default=26214400
net.core.wmem_max=26214400
EOF
sysctl --system >/dev/null 2>&1 || true

if command -v nvpmodel >/dev/null 2>&1; then
  nvpmodel -m 0 || true
fi
if command -v jetson_clocks >/dev/null 2>&1; then
  jetson_clocks || true
fi

echo "[SUCCESS] ${ROLE} (${STATIC_IP}) 网络配置与无线封禁已完成！"
