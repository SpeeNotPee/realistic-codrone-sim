"""draws the app icon (a quadcopter seen from above) as png sizes for linux and an
.ico for windows. run from anywhere:

    uv run --no-project --with pillow packaging/icons/make_icons.py
"""

from pathlib import Path

from PIL import Image, ImageDraw

HERE = Path(__file__).resolve().parent
BIG = 1024
# okabe-ito colours, like the app's panels
BLUE = (86, 180, 233, 255)
ORANGE = (230, 159, 0, 255)
BG = (28, 36, 46, 255)
ARM = (205, 214, 222, 255)
GUARD = (150, 162, 174, 255)


def draw() -> Image.Image:
    img = Image.new("RGBA", (BIG, BIG), (0, 0, 0, 0))
    d = ImageDraw.Draw(img)
    d.rounded_rectangle((40, 40, BIG - 40, BIG - 40), radius=190, fill=BG)
    c = BIG / 2
    off = 245  # motor distance from the centre along x and y
    rotor = 150
    motors = [(c - off, c - off), (c + off, c - off), (c - off, c + off), (c + off, c + off)]
    for x, y in motors:
        d.line((c, c, x, y), fill=ARM, width=58)
    for x, y in motors:
        d.ellipse((x - rotor, y - rotor, x + rotor, y + rotor), outline=GUARD, width=26)
        d.ellipse((x - rotor + 40, y - rotor + 40, x + rotor - 40, y + rotor - 40), fill=BLUE)
        d.ellipse((x - 34, y - 34, x + 34, y + 34), fill=ARM)
    body = 120
    d.rounded_rectangle((c - body, c - body, c + body, c + body), radius=46, fill=ARM)
    d.ellipse((c - 58, c - 58, c + 58, c + 58), fill=ORANGE)
    return img


def main() -> None:
    big = draw()
    for size in (32, 64, 128, 256, 512):
        big.resize((size, size), Image.Resampling.LANCZOS).save(HERE / f"{size}x{size}.png")
    big.resize((256, 256), Image.Resampling.LANCZOS).save(
        HERE / "icon.ico", sizes=[(16, 16), (24, 24), (32, 32), (48, 48), (64, 64), (128, 128), (256, 256)]
    )


if __name__ == "__main__":
    main()
