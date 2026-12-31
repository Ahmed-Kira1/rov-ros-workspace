"""Deploy ROV Pi <-> Arduino Mega communication + integrated PipeSonar dashboard to the Raspberry Pi."""
import os
import socket
import sys
import time
from pathlib import Path

import paramiko

HOSTS = ["10.10.10.1", "10.42.0.1", "192.168.1.6", "pi.local", "raspberrypi.local"]
PW = os.environ.get("PI_PASS", "aya1012004")
ROOT = Path(__file__).resolve().parent
SRC_COMM = ROOT / "pi"
SRC_DASH = ROOT.parent / "pi"
COMM_FILES = ["rov_link.py", "auto_pipe.py", "joystick_control.py", "sim_mega.py"]
DASH_FILES = ["web_dashboard.py", "dashboard.html", "detect_realsense.py"]


def find_pi():
    for h in HOSTS:
        try:
            s = socket.create_connection((h, 22), timeout=2)
            s.close()
            return h
        except OSError:
            pass
    return None


def main():
    host = sys.argv[1] if len(sys.argv) > 1 else find_pi()
    if not host:
        print("PI_NOT_FOUND")
        sys.exit(2)

    print("PI_HOST:", host)
    c = paramiko.SSHClient()
    c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    c.connect(host, username="pi", password=PW, timeout=15)

    def run(cmd):
        _, o, e = c.exec_command(cmd)
        return o.read().decode(errors="replace").strip(), e.read().decode(errors="replace").strip()

    run("mkdir -p /home/pi/rov_comm /home/pi/pipe")
    sftp = c.open_sftp()
    for fname in COMM_FILES:
        local = SRC_COMM / fname
        if local.exists():
            sftp.put(str(local), f"/home/pi/rov_comm/{fname}")
    # Also copy rov_link.py + rov_control/pid.py + updated dashboard into /home/pi/pipe
    sftp.put(str(SRC_COMM / "rov_link.py"), "/home/pi/pipe/rov_link.py")
    pid_src = ROOT.parents[1] / "rov-ros-workspace" / "src" / "rov_control" / "rov_control" / "pid.py"
    if not pid_src.exists():
        pid_src = ROOT.parent / "rov_control" / "rov_control" / "pid.py"
    if pid_src.exists():
        sftp.put(str(pid_src), "/home/pi/pipe/pid.py")
    for fname in DASH_FILES:
        sftp.put(str(SRC_DASH / fname), f"/home/pi/pipe/{fname}")
    sftp.close()
    print("Uploaded comm + dashboard files to Pi.")

    # Restart pipe-detector service
    i, o, _ = c.exec_command("sudo -S -p '' systemctl restart pipe-detector")
    i.write(PW + "\n")
    i.flush()
    rc = o.channel.recv_exit_status()
    print("systemctl restart pipe-detector exit:", rc)

    # Wait for service + MegaBridge auto-connect (Arduino resets for 2s on serial open)
    time.sleep(9)

    svc, _ = run("systemctl is-active pipe-detector")
    print("SERVICE:", svc)
    status_json, _ = run("curl -s -m 5 http://localhost/api/status")
    print("API_STATUS:", status_json)
    cmd_json, _ = run("curl -s -m 5 'http://localhost/api/rov/cmd?stop=1'")
    print("API_ROV_CMD:", cmd_json)
    logs, _ = run("journalctl -u pipe-detector -n 8 --no-pager")
    print("LOGS:\n", logs)
    c.close()


if __name__ == "__main__":
    main()
