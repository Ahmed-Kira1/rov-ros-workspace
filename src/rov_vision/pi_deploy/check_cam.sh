#!/bin/bash
echo "== lsusb"; lsusb
echo "== realsense"
~/pipe-env/bin/python - <<'EOF'
import pyrealsense2 as rs
d = rs.context().query_devices()
print("RS devices:", len(d))
for x in d:
    g = lambda k: x.get_info(k) if x.supports(k) else "?"
    print(g(rs.camera_info.name), "SN", g(rs.camera_info.serial_number),
          "USB", g(rs.camera_info.usb_type_descriptor), "FW", g(rs.camera_info.firmware_version))
EOF
echo "== dmesg"; dmesg 2>/dev/null | tail -8 || journalctl -k -n 8 --no-pager
echo "== power"; vcgencmd get_throttled
