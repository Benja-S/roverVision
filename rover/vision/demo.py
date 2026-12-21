"""python -m rover.vision.demo [image ...]  - floor overlay + distances saved to tests/data/vision_out/."""
import sys
from pathlib import Path

import cv2

from ..contracts import defaults
from ..phone import load_camera
from . import process
from .floor import FloorModel


def main():
    data = Path("tests/data")
    files = [Path(a) for a in sys.argv[1:]] or [data / "sample_floor.jpg", *sorted(data.glob("run_*/frames/*.jpg"))]
    out = data / "vision_out"
    out.mkdir(exist_ok=True)
    model, camera = FloorModel(), load_camera()
    model.load()
    for i, path in enumerate(files):
        img = cv2.imread(str(path))
        if img is None:
            print("cannot read", path)
            continue
        rays, mask = process(model(img), camera, defaults())
        img[mask == 1] = img[mask == 1] * 0.6 + (0, 100, 0)
        for u, d in list(zip(rays["ray_cols_px"], rays["ray_dist_cm"]))[::4]:
            cv2.putText(img, f"{d:.0f}", (u, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
        cv2.imwrite(str(out / f"{i:03d}_{path.name}"), img)
    print(f"{len(files)} image(s) -> {out}")


if __name__ == "__main__":
    main()
