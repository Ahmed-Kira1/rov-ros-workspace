#!/bin/bash
# PipeSonar networking v2: works with ANY network, or none (NetworkManager, Debian Trixie)
#   Ethernet : plug ANY laptop directly -> Pi gives it an IP automatically (DHCP)
#              Pi = 10.10.10.1 (also 192.168.50.2 for statically-configured laptops)
#   Wi-Fi    : joins any saved network (add with add_wifi.sh); if none -> own hotspot "PipeROV"
#   Name     : http://pi.local  (mDNS/avahi) on every interface
set -e

# mDNS name -> http://pi.local
apt-get install -y avahi-daemon libnss-mdns >/dev/null 2>&1 || true
systemctl enable --now avahi-daemon

# Ethernet tether: Pi acts as DHCP server, so no laptop configuration is needed
nmcli con delete rov-tether 2>/dev/null || true
nmcli con add type ethernet ifname eth0 con-name rov-tether \
  ipv4.method shared ipv4.addresses "10.10.10.1/24,192.168.50.2/24" ipv6.method link-local \
  connection.autoconnect yes connection.autoconnect-priority 10
# keep a DHCP-client profile for when the Pi is plugged into a router instead (lower priority)
nmcli con modify netplan-eth0 connection.autoconnect-priority 0 2>/dev/null || true

# Hotspot fallback (unchanged from v1, recreated for safety)
nmcli con delete pipe-hotspot 2>/dev/null || true
nmcli con add type wifi ifname wlan0 con-name pipe-hotspot ssid PipeROV \
  802-11-wireless.mode ap 802-11-wireless.band bg 802-11-wireless.channel 6 \
  wifi-sec.key-mgmt wpa-psk wifi-sec.psk "pipe2026rov" \
  ipv4.method shared ipv6.method disabled \
  connection.autoconnect yes connection.autoconnect-priority -10

# Saved Wi-Fi networks get priority over the hotspot but give up fast if absent
for c in $(nmcli -t -f NAME,TYPE con show | awk -F: '$2=="802-11-wireless"{print $1}'); do
  [ "$c" != "pipe-hotspot" ] && nmcli con modify "$c" connection.autoconnect-priority 50 connection.autoconnect-retries 2
done

# Watchdog: if no Wi-Fi is connected 60 s after boot, force the hotspot on
cat > /usr/local/bin/pipesonar-hotspot-check <<'EOF'
#!/bin/bash
sleep 60
state=$(nmcli -t -f DEVICE,STATE dev | awk -F: '$1=="wlan0"{print $2}')
[ "$state" != "connected" ] && nmcli con up pipe-hotspot
EOF
chmod +x /usr/local/bin/pipesonar-hotspot-check
cat > /etc/systemd/system/pipesonar-hotspot.service <<'EOF'
[Unit]
Description=PipeSonar: start PipeROV hotspot if no Wi-Fi found
After=NetworkManager.service
[Service]
Type=oneshot
ExecStart=/usr/local/bin/pipesonar-hotspot-check
[Install]
WantedBy=multi-user.target
EOF
systemctl daemon-reload
systemctl enable pipesonar-hotspot.service

apt-get install -y fake-hwclock >/dev/null 2>&1 || true
nmcli -f NAME,TYPE,AUTOCONNECT,AUTOCONNECT-PRIORITY con show
echo NET_V2_OK
