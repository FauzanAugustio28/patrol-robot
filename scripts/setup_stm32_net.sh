#!/usr/bin/env bash
set -euo pipefail

CON_NAME="${STM32_CON_NAME:-stm32-eth}"
ADDR="${2:-192.168.0.28/24}"

if ! command -v nmcli >/dev/null 2>&1; then
  echo "Error: nmcli (NetworkManager) tidak ditemukan." >&2
  exit 1
fi

IFACE="${1:-}"
if [ -z "$IFACE" ]; then
  echo "Penggunaan: sudo $0 <interface_ethernet> [ip/prefix]"
  echo "Contoh    : sudo $0 eth0 192.168.0.28/24"
  echo
  echo "Interface Ethernet terdeteksi:"
  nmcli -t -f DEVICE,TYPE,STATE device | awk -F: '$2 == "ethernet" {printf "  - %s (%s)\n", $1, $3}'
  exit 1
fi

if [ "$EUID" -ne 0 ]; then
  echo "Error: jalankan dengan sudo (sudo $0 $IFACE $ADDR)." >&2
  exit 1
fi

if ! ip link show "$IFACE" >/dev/null 2>&1; then
  echo "Error: interface '$IFACE' tidak ditemukan." >&2
  exit 1
fi

if nmcli -t -f NAME connection show | grep -Fxq "$CON_NAME"; then
  nmcli connection modify "$CON_NAME" \
    connection.interface-name "$IFACE" \
    ipv4.method manual \
    ipv4.addresses "$ADDR" \
    ipv4.gateway "" \
    ipv4.never-default yes \
    ipv4.ignore-auto-dns yes \
    ipv6.method ignore \
    connection.autoconnect yes
else
  nmcli connection add type ethernet con-name "$CON_NAME" ifname "$IFACE" \
    ipv4.method manual \
    ipv4.addresses "$ADDR" \
    ipv4.never-default yes \
    ipv4.ignore-auto-dns yes \
    ipv6.method ignore \
    connection.autoconnect yes
fi

if nmcli connection up "$CON_NAME" >/dev/null 2>&1; then
  echo "Profil '$CON_NAME' aktif pada $IFACE ($ADDR, never-default=yes)."
else
  echo "Profil '$CON_NAME' tersimpan untuk $IFACE ($ADDR, never-default=yes)."
  echo "Catatan: kabel Ethernet mungkin belum tercolok; profil akan aktif otomatis saat tersambung."
fi

ip -4 -br addr show "$IFACE"
echo "Uji koneksi STM32: ping -c 2 192.168.0.50"
