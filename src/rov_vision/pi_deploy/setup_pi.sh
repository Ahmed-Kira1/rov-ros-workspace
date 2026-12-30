#!/usr/bin/env bash
# Raspberry Pi 4 (2 GB) setup: Raspberry Pi OS 64-bit (Bookworm) required.
set -e

# 1) Swap: helps compiling librealsense (Bookworm uses dphys-swapfile; Trixie uses zram - skip if absent)
if command -v dphys-swapfile >/dev/null; then
  sudo dphys-swapfile swapoff || true
  sudo sed -i 's/^CONF_SWAPSIZE=.*/CONF_SWAPSIZE=2048/' /etc/dphys-swapfile
  sudo dphys-swapfile setup && sudo dphys-swapfile swapon
fi

# 2) System deps
sudo apt update
sudo apt install -y git cmake build-essential libssl-dev libusb-1.0-0-dev libudev-dev \
  pkg-config libgtk-3-dev python3-dev python3-venv python3-pip python3-numpy python3-opencv

# 3) Python venv + light inference deps (no torch)
python3 -m venv ~/pipe-env --system-site-packages
source ~/pipe-env/bin/activate
pip install --upgrade pip
pip install -r "$(dirname "$0")/requirements.txt"

# 4) librealsense + pyrealsense2 (RSUSB backend, no kernel patches) ~1-2 h on Pi 4
if ! python -c "import pyrealsense2" 2>/dev/null; then
  cd ~ && rm -rf librealsense
  git clone --depth 1 https://github.com/IntelRealSense/librealsense.git  # master: needed for Python 3.13
  cd librealsense
  sudo cp config/99-realsense-libusb.rules /etc/udev/rules.d/
  sudo udevadm control --reload-rules && sudo udevadm trigger
  mkdir build && cd build
  cmake .. -DBUILD_PYTHON_BINDINGS=ON -DPYTHON_EXECUTABLE="$(which python)" \
    -DFORCE_RSUSB_BACKEND=ON -DBUILD_EXAMPLES=OFF -DBUILD_GRAPHICAL_EXAMPLES=OFF \
    -DCMAKE_BUILD_TYPE=Release
  make -j3
  sudo make install
  SITE=$(python -c "import site;print(site.getsitepackages()[0])")
  cp Release/pyrealsense2*.so Release/pyrealsense*.so* "$SITE"/ 2>/dev/null || \
    cp wrappers/python/pyrealsense2*.so "$SITE"/
fi

python -c "import pyrealsense2, ncnn, cv2; print('OK: realsense', pyrealsense2.__version__ if hasattr(pyrealsense2,'__version__') else '', 'cv2', cv2.__version__)"
echo "Done. Plug the RealSense into a USB 3 (blue) port and run:"
echo "  source ~/pipe-env/bin/activate && python3 detect_realsense.py --show"
