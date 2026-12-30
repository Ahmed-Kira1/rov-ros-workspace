# PipeSonar Field Test Guide (v1.1)

## 1. Start
Plug the RealSense into a **blue USB 3 port**, then power on the Pi. The detector and dashboard start by themselves (about 30 s). **No Wi-Fi or internet is needed.**

## 2. Open the dashboard: pick the situation
| Situation | Connect with | Open in browser |
|---|---|---|
| **Underwater / ROV tether** | Ethernet cable from the laptop to the ROV tether. **No laptop settings needed.** | **http://10.10.10.1** |
| **No router around** (field, pool side) | Phone/laptop Wi-Fi → **`PipeROV`**, password **`pipe2026rov`** (Pi creates it about 1 min after boot) | **http://10.42.0.1** |
| **Lab Wi-Fi `DLink`** | Same Wi-Fi | **http://192.168.1.6** |
| **Any other Wi-Fi** | First save it on the Pi (see §5) | The Pi's IP (router page), or `http://pi.local` on phones |

The old links with `:8000` still work.

## 3. What you see (PipeSonar dashboard)
- **LIVE:** camera + depth video, a flashing **LEAK / CRACK DETECTED** banner, counters (leaks, cracks, nearest defect in metres), a **sonar radar** showing where each defect is and how far, a timeline, and an event log.
- **MISSIONS:** every recording session. Click one to see all evidence photos (zoom in) and **download the CSV**.
- **SYSTEM:** connection help, the Pi's IP addresses, model/camera info.

## 4. Where results are saved
On the Pi: `/home/pi/pipe/results/<date_time>/`, which holds `detections.csv` and `hits/*.jpg`.
- View/download them from the **MISSIONS** tab, or
- copy everything to the laptop: `cd d:\GRAD\Result_AI\deploy` then `..\.venv311\python.exe get_results.py`

## 5. Add another Wi-Fi network (university, phone hotspot…)
While connected to the Pi (any method), run over SSH:
```bash
sudo bash ~/pipe/add_wifi.sh "NetworkName" "password"
```
From then on the Pi joins it whenever it is in range, and falls back to `PipeROV` if no saved network is found.

## 6. Useful commands (SSH: `ssh pi@<address-from-table>`)
```bash
sudo systemctl status pipe-detector     # running?
sudo systemctl restart pipe-detector    # restart
journalctl -u pipe-detector -f          # live log
sudo systemctl stop pipe-detector && ~/pipe-env/bin/python ~/pipe/detect_realsense.py --save-video --conf 0.4   # manual run
```

## 7. Tips
- Hold the camera **0.3–2 m** from the pipe, with good light, and move slowly (about 6 FPS).
- **Too many false alarms?** Use `--conf 0.6`. **Missing faint leaks?** Use `--conf 0.4`.
- Don't test on phone or laptop screens (wrong depth). Use real pipes or printed photos.
- "(no depth)" means the surface is too close (<0.1 m), too far, shiny, or dark.
- ⚠ Don't plug the Pi's Ethernet into a university/building network: it hands out IP addresses on that port.
- Wi-Fi does **not** work underwater. Use the tether, or review results after the dive.
