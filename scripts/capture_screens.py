"""Periodic screenshots of the Gazebo GUI on the virtual display (inside the
container). Usage: python3 capture_screens.py <out_dir> [interval_s]"""
import os
import sys
import time

from PIL import ImageGrab

out_dir = sys.argv[1]
interval = float(sys.argv[2]) if len(sys.argv) > 2 else 4.0
os.makedirs(out_dir, exist_ok=True)
index = 0
while True:
    try:
        image = ImageGrab.grab(xdisplay=os.environ.get("DISPLAY", ":99"))
        image.save(os.path.join(out_dir, f"screen_{index:03d}.png"))
        index += 1
    except Exception as error:  # display not ready yet
        print(error, file=sys.stderr)
    time.sleep(interval)
