"""Crops the Gazebo screenshots of key flight stages for the note.
Frames are taken every 2-4 s of wall time by scripts/capture_screens.py; the
selection below was made by looking at the frames of each run.

    python analysis/screens.py
"""
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[1]
RUNS = ROOT / "results" / "runs"
OUT = ROOT / "results" / "screens"
CROP = (130, 205, 734, 585)   # inner room of maze.sdf in the 3D view (1280 x 800 screen)
RVIZ = (786, 262, 1256, 592)  # the same room in RViz2 (runs with -Rviz)
SCALE = 1.6

# output name: (run, frame index, label drawn in the corner)
SELECTION = {
    "maze_start.png": ("t2_run1", 15, "T2: дрон на старті (8,4; 1,6)"),
    "t2_flight.png": ("t2_run1", 65, "T2: політ між точками маршруту"),
    "t3_before.png": ("t3_run1", 14, "T3: перешкода створена до зльоту"),
    "t3_takeoff.png": ("t3_run1", 29, "T3: зліт на 2 м"),
    "t3_detour.png": ("t3_run1", 59, "T3: обхід перешкоди на ділянці P1 → P2"),
    "t3_landing.png": ("t3_run1", 101, "T3: посадка після P5"),
    "t4_before.png": ("t4_run1", 22, "T4: статична перешкода вже стоїть"),
    "t4_appeared.png": ("t4_run1", 23, "T4: з’явилася динамічна перешкода"),
    "t4_detour.png": ("t4_run1", 30, "T4: обхід динамічної перешкоди"),
    "t4_static.png": ("t4_run1", 39, "T4: обхід статичної перешкоди"),
}

# 2 x 2 sheets with the key stages
SHEETS = {
    "stages_t3.png": ("t3_before.png", "t3_takeoff.png", "t3_detour.png", "t3_landing.png"),
    "stages_t4.png": ("t4_before.png", "t4_appeared.png", "t4_detour.png", "t4_static.png"),
}


def make_sheet(name: str, parts) -> None:
    images = [Image.open(OUT / part) for part in parts]
    w, h = images[0].size
    gap = 14
    sheet = Image.new("RGB", (2 * w + gap, 2 * h + gap), "white")
    letter_font = font(34)
    for i, image in enumerate(images):
        draw = ImageDraw.Draw(image)
        draw.rectangle((w - 62, h - 58, w - 10, h - 10), fill=(255, 255, 255))
        draw.text((w - 48, h - 56), "абвг"[i], fill=(25, 25, 25), font=letter_font)
        sheet.paste(image, ((i % 2) * (w + gap), (i // 2) * (h + gap)))
    sheet.save(OUT / name)


def font(size: int):
    for name in ("DejaVuSans.ttf", "arial.ttf", "C:/Windows/Fonts/arial.ttf"):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            continue
    return ImageFont.load_default()


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    label_font = font(22)
    for name, (run, index, label) in SELECTION.items():
        source = RUNS / run / "screens" / f"screen_{index:03d}.png"
        if not source.exists():
            print("missing", source)
            continue
        image = Image.open(source).convert("RGB").crop(CROP)
        image = image.resize((int(image.width * SCALE), int(image.height * SCALE)), Image.LANCZOS)
        draw = ImageDraw.Draw(image)
        box = draw.textbbox((14, 10), label, font=label_font)
        draw.rectangle((box[0] - 6, box[1] - 4, box[2] + 6, box[3] + 4), fill=(255, 255, 255))
        draw.text((14, 10), label, fill=(25, 25, 25), font=label_font)
        image.save(OUT / name)
        print("saved", name)
    for name, parts in SHEETS.items():
        make_sheet(name, parts)
    Image.open(RUNS / "t4_run1/screens/screen_040.png").convert("RGB").crop(RVIZ).save(OUT / "rviz_t4.png")


if __name__ == "__main__":
    main()
