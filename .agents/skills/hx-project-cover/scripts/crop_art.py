# /// script
# requires-python = ">=3.10"
# dependencies = ["pillow>=10"]
# ///
"""把生成的插画居中裁成 2:1, 缩到 1200x600, 存成 webp."""
import sys
from pathlib import Path

from PIL import Image

WIDTH, HEIGHT = 1200, 600
MAX_BYTES = 120 * 1024


def crop(src: Path, dst: Path) -> int:
    """居中裁成 2:1 后保存, 超过体积上限就逐步降质量, 返回最终字节数."""
    image = Image.open(src).convert("RGB")
    w, h = image.size
    if w / h > 2:
        cw = h * 2
        box = ((w - cw) // 2, 0, (w - cw) // 2 + cw, h)
    else:
        ch = w // 2
        box = (0, (h - ch) // 2, w, (h - ch) // 2 + ch)
    image = image.crop(box).resize((WIDTH, HEIGHT), Image.LANCZOS)
    dst.parent.mkdir(parents=True, exist_ok=True)
    for quality in (80, 72, 64, 56):
        image.save(dst, "WEBP", quality=quality, method=6)
        if dst.stat().st_size <= MAX_BYTES:
            break
    return dst.stat().st_size


def main() -> int:
    """命令行入口: crop_art.py <输入图> <输出 webp>."""
    if len(sys.argv) != 3:
        print("用法: crop_art.py <输入图> <输出.webp>")
        return 2
    size = crop(Path(sys.argv[1]), Path(sys.argv[2]))
    print(f"{sys.argv[2]} {size // 1024} KB")
    return 0


if __name__ == "__main__":
    sys.exit(main())
