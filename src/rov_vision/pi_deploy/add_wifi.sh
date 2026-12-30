#!/bin/bash
# Add any Wi-Fi network so the Pi joins it automatically (it falls back to the PipeROV hotspot if none is in range)
# Usage: sudo bash add_wifi.sh "NetworkName" "password"
[ -z "$1" ] && { echo 'usage: sudo bash add_wifi.sh "SSID" "password"'; exit 1; }
nmcli con delete "wifi-$1" 2>/dev/null
nmcli con add type wifi ifname wlan0 con-name "wifi-$1" ssid "$1" \
  wifi-sec.key-mgmt wpa-psk wifi-sec.psk "$2" \
  connection.autoconnect yes connection.autoconnect-priority 50 connection.autoconnect-retries 2 \
  && echo "Saved '$1'. The Pi will join it whenever it is in range."
