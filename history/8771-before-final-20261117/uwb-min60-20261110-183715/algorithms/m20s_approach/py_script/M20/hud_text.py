"""中文 HUD 文本绘制：使用预烘焙字形图集，运行时不依赖 PIL 与系统字体。"""

import json
import os
import threading

import cv2
import numpy as np


_ASSET_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "assets")
_ATLAS_PATH = os.path.join(_ASSET_DIR, "hud_font_20.png")
_META_PATH = os.path.join(_ASSET_DIR, "hud_font_20.json")

_STATE = {"loaded": False, "atlas": None, "meta": None}
_LOCK = threading.Lock()


def _load():
    if _STATE["loaded"]:
        return
    with _LOCK:
        if _STATE["loaded"]:
            return
        atlas = None
        meta = None
        try:
            atlas = cv2.imread(_ATLAS_PATH, cv2.IMREAD_GRAYSCALE)
            with open(_META_PATH, "r", encoding="utf-8") as fp:
                meta = json.load(fp)
            if atlas is None:
                meta = None
        except Exception:
            atlas, meta = None, None
        _STATE["atlas"] = atlas
        _STATE["meta"] = meta
        _STATE["loaded"] = True


def available() -> bool:
    _load()
    return _STATE["meta"] is not None and _STATE["atlas"] is not None


def text_size(text: str, scale: float = 1.0):
    _load()
    meta = _STATE["meta"]
    if meta is None:
        (width, height), _ = cv2.getTextSize(
            str(text), cv2.FONT_HERSHEY_SIMPLEX, 0.52 * scale, 1
        )
        return int(width), int(height)
    glyphs = meta["chars"]
    width = 0.0
    for ch in str(text):
        glyph = glyphs.get(ch) or glyphs.get("?")
        if glyph is not None:
            width += glyph[4]
    return int(round(width * scale)), int(round(meta["line_height"] * scale))


def draw_text(img, text, org, color, scale: float = 1.0):
    """在 img 上以 org 为行首左上角绘制文本，color 使用 BGR。"""
    _load()
    meta = _STATE["meta"]
    atlas = _STATE["atlas"]
    if meta is None or atlas is None:
        fallback = str(text).encode("ascii", "replace").decode("ascii")
        cv2.putText(
            img, fallback, (int(org[0]), int(org[1]) + int(18 * scale)),
            cv2.FONT_HERSHEY_SIMPLEX, 0.52 * scale, color, 1, cv2.LINE_AA,
        )
        return

    glyphs = meta["chars"]
    x = float(org[0])
    top = float(org[1])
    img_h, img_w = img.shape[:2]
    color_arr = np.array(color, dtype=np.float32)

    for ch in str(text):
        glyph = glyphs.get(ch) or glyphs.get("?")
        if glyph is None:
            continue
        gx, gy, gw, gh, advance, offset_x, offset_y = glyph
        if gw > 0 and gh > 0:
            mask = atlas[gy:gy + gh, gx:gx + gw]
            if abs(scale - 1.0) > 0.01:
                mask = cv2.resize(
                    mask,
                    (max(1, int(round(gw * scale))), max(1, int(round(gh * scale)))),
                    interpolation=cv2.INTER_LINEAR,
                )
            mask_h, mask_w = mask.shape[:2]
            dst_x = int(round(x + offset_x * scale))
            dst_y = int(round(top + offset_y * scale))
            src_x0 = max(0, -dst_x)
            src_y0 = max(0, -dst_y)
            dst_x0 = max(0, dst_x)
            dst_y0 = max(0, dst_y)
            src_x1 = min(mask_w, src_x0 + max(0, img_w - dst_x0))
            src_y1 = min(mask_h, src_y0 + max(0, img_h - dst_y0))
            if src_x1 > src_x0 and src_y1 > src_y0:
                crop = mask[src_y0:src_y1, src_x0:src_x1]
                alpha = (crop.astype(np.float32) / 255.0)[..., None]
                roi = img[dst_y0:dst_y0 + (src_y1 - src_y0), dst_x0:dst_x0 + (src_x1 - src_x0)]
                blended = roi.astype(np.float32) * (1.0 - alpha) + color_arr * alpha
                roi[:] = blended.astype(np.uint8)
        x += advance * scale
