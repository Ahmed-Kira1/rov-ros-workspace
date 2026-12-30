"""Open a live desktop window showing the Raspberry Pi PipeSonar camera feed.

Run:
    ..\.venv311\python.exe view_live_camera.py
Press 'q' or ESC to close.
"""
import sys
import time
import urllib.request
import cv2
import numpy as np

URLS = ["http://10.10.10.1", "http://10.42.0.1"]


def find_pi_url():
    for u in URLS:
        try:
            with urllib.request.urlopen(f"{u}/api/status", timeout=1.5) as r:
                if r.status == 200:
                    return u
        except Exception:
            pass
    return None


def main():
    url = sys.argv[1].rstrip("/") if len(sys.argv) > 1 else find_pi_url()
    if not url:
        print("Pi not found at 10.10.10.1 (Ethernet) or 10.42.0.1 (PipeROV Wi-Fi).")
        input("Press Enter to close...")
        sys.exit(1)

    print(f"Live camera connected: {url}  (press 'q' or ESC in the video window to quit)")
    win = f"PipeSonar Live Camera ({url})"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(win, 960, 720)

    while True:
        try:
            req = urllib.request.Request(f"{url}/frame.jpg", headers={"Cache-Control": "no-cache"})
            with urllib.request.urlopen(req, timeout=2.0) as resp:
                data = resp.read()
            img = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR)
            if img is not None:
                cv2.imshow(win, img)
        except Exception as e:
            blank = np.zeros((480, 640, 3), dtype=np.uint8)
            cv2.putText(blank, f"Reconnecting to {url}...", (30, 240),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 200, 255), 2)
            cv2.imshow(win, blank)
            time.sleep(0.5)

        key = cv2.waitKey(30) & 0xFF
        if key in (ord("q"), 27):
            break

    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
