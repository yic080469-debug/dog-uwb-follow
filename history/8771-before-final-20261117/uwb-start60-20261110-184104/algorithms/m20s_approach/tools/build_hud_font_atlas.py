"""烘焙中文 HUD 字形图集，供板端无中文字库、无 PIL 的容器直接绘制。

用法: python tools/build_hud_font_atlas.py
字符集直接取自 py_script/M20/debug_web.py，改完界面文案后重新执行即可。
"""

import json
import string
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont


BASE_DIR = Path(__file__).resolve().parents[1]
SOURCE = BASE_DIR / "py_script" / "M20" / "debug_web.py"
OUT_DIR = BASE_DIR / "py_script" / "M20" / "assets"
SIZE = 20
PAD = 2
GAP = 2
ATLAS_WIDTH = 1024

FONT_CANDIDATES = [
    Path("C:/Windows/Fonts/msyh.ttc"),
    Path("C:/Windows/Fonts/simhei.ttf"),
    Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"),
    Path("/usr/share/fonts/truetype/wqy/wqy-microhei.ttc"),
]


def pick_font() -> Path:
    for path in FONT_CANDIDATES:
        if path.exists():
            return path
    raise SystemExit("未找到中文字体，请安装微软雅黑、黑体或 Noto CJK 后重试")


def collect_chars() -> list:
    source = SOURCE.read_text(encoding="utf-8")
    chars = {ch for ch in source if 32 <= ord(ch) < 127}
    chars |= {ch for ch in source if ord(ch) > 127 and not ch.isspace()}
    chars |= set(string.ascii_letters + string.digits + string.punctuation + " ")
    chars |= set("°±·×")
    return sorted(chars)


def build(font_path: Path):
    font = ImageFont.truetype(str(font_path), SIZE)
    ascent, descent = font.getmetrics()
    line_height = ascent + descent

    entries = {}
    crops = []
    pen_x = 0
    pen_y = 0
    row_height = 0

    for ch in collect_chars():
        advance = font.getlength(ch)
        cell_w = max(1, int(round(advance))) + PAD * 2
        cell = Image.new("L", (cell_w, line_height + PAD * 2), 0)
        ImageDraw.Draw(cell).text((PAD, PAD), ch, font=font, fill=255)
        bbox = cell.getbbox()
        if bbox is None:
            entries[ch] = [0, 0, 0, 0, round(advance, 2), 0, 0]
            continue
        crop = cell.crop(bbox)
        width, height = crop.size
        if pen_x + width > ATLAS_WIDTH:
            pen_x = 0
            pen_y += row_height + GAP
            row_height = 0
        entries[ch] = [
            pen_x, pen_y, width, height, round(advance, 2),
            bbox[0] - PAD, bbox[1] - PAD,
        ]
        crops.append((crop, pen_x, pen_y))
        pen_x += width + GAP
        row_height = max(row_height, height)

    atlas = Image.new("L", (ATLAS_WIDTH, pen_y + row_height + GAP), 0)
    for crop, x, y in crops:
        atlas.paste(crop, (x, y))

    OUT_DIR.mkdir(parents=True, exist_ok=True)
    atlas.save(OUT_DIR / "hud_font_20.png")
    meta = {
        "font": font_path.name,
        "size": SIZE,
        "ascent": ascent,
        "descent": descent,
        "line_height": line_height,
        "chars": entries,
    }
    (OUT_DIR / "hud_font_20.json").write_text(
        json.dumps(meta, ensure_ascii=False, separators=(",", ":")),
        encoding="utf-8",
    )
    print(f"字形 {len(entries)} 个 | 图集 {atlas.size[0]}x{atlas.size[1]} | {font_path}")


if __name__ == "__main__":
    build(pick_font())
