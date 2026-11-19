#!/usr/bin/env python3
"""
Generate Printable 1:1 Scale A4 PDF of DICT_4X4_50 ArUco Markers (IDs 0..3).
Sizes included: 4.0 cm x 4.0 cm, 5.0 cm x 5.0 cm, and 7.0 cm x 7.0 cm
with quiet zones, dashed cut lines, +X_body nose orientation arrows, and 10 cm calibration ruler.
"""

import argparse
import math
from pathlib import Path
import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont


DPI = 300.0
PX_PER_CM = DPI / 2.54  # ~118.110236 px/cm
A4_W = round(21.0 * PX_PER_CM)  # 2480 px
A4_H = round(29.7 * PX_PER_CM)  # 3508 px


def cm_to_px(cm: float) -> int:
    return int(round(cm * PX_PER_CM))


def generate_aruco_img(marker_id: int, size_px: int) -> Image.Image:
    if hasattr(cv2.aruco, 'ArucoDetector'):
        aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        mat = cv2.aruco.generateImageMarker(aruco_dict, marker_id, size_px, borderBits=1)
    else:
        aruco_dict = cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_50)
        mat = cv2.aruco.drawMarker(aruco_dict, marker_id, size_px, borderBits=1)
    # Use nearest-neighbor sharpness
    return Image.fromarray(mat).convert('RGB')


def draw_dashed_rect(draw: ImageDraw.ImageDraw, xy, color=(150, 150, 150), dash=16, width=2):
    x1, y1, x2, y2 = xy
    for x in range(x1, x2, dash * 2):
        draw.line([(x, y1), (min(x + dash, x2), y1)], fill=color, width=width)
        draw.line([(x, y2), (min(x + dash, x2), y2)], fill=color, width=width)
    for y in range(y1, y2, dash * 2):
        draw.line([(x1, y), (x1, min(y + dash, y2))], fill=color, width=width)
        draw.line([(x2, y), (x2, min(y + dash, y2))], fill=color, width=width)


def draw_calibration_ruler(draw: ImageDraw.ImageDraw, x0: int, y0: int, font):
    ruler_w = cm_to_px(10.0)
    draw.line([(x0, y0), (x0 + ruler_w, y0)], fill=(0, 0, 0), width=4)
    for mm in range(0, 101, 5):
        tx = x0 + cm_to_px(mm / 10.0)
        tick_h = 26 if mm % 10 == 0 else 14
        draw.line([(tx, y0 - tick_h), (tx, y0)], fill=(0, 0, 0), width=3 if mm % 10 == 0 else 2)
        if mm % 20 == 0:
            draw.text((tx - 12, y0 + 8), f'{mm // 10}', fill=(0, 0, 0), font=font)
    draw.text(
        (x0 + ruler_w + 24, y0 - 20),
        '10.0 cm Scale Check Ruler (Print at 100% / Actual Size)',
        fill=(40, 40, 40),
        font=font
    )


def stamp_marker_block(page: Image.Image, draw: ImageDraw.ImageDraw, cx: int, cy: int,
                       marker_id: int, black_cm: float, qz_cm: float, font, font_small):
    m_px = cm_to_px(black_cm)
    qz_px = cm_to_px(black_cm + 2.0 * qz_cm)
    half_q = qz_px // 2
    half_m = m_px // 2

    # Dashed cut box around quiet zone
    draw_dashed_rect(draw, (cx - half_q, cy - half_q, cx + half_q, cy + half_q), color=(140, 140, 140), dash=18, width=2)

    # Paste sharp black-bordered ArUco marker
    marker_pil = generate_aruco_img(marker_id, m_px)
    page.paste(marker_pil, (cx - half_m, cy - half_m))

    # Forward (+X_body NOSE) arrow right above quiet zone
    ay_bot = cy - half_q - 10
    ay_top = ay_bot - 52
    draw.line([(cx, ay_bot), (cx, ay_top)], fill=(200, 30, 30), width=5)
    draw.polygon([(cx, ay_top - 12), (cx - 12, ay_top + 10), (cx + 12, ay_top + 10)], fill=(200, 30, 30))
    draw.text((cx + 18, ay_top - 4), '+X NOSE', fill=(200, 30, 30), font=font_small)

    # Label below cut box
    draw.text(
        (cx - half_q + 6, cy + half_q + 10),
        f'DRONE {marker_id} | ID:{marker_id} ({black_cm:.1f}x{black_cm:.1f} cm)',
        fill=(20, 20, 20),
        font=font_small
    )


def get_fonts():
    font_candidates = [
        r'C:\Windows\Fonts\arialbd.ttf',
        r'C:\Windows\Fonts\arial.ttf',
        '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf',
        '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf',
    ]
    for fp in font_candidates:
        if Path(fp).exists():
            return (
                ImageFont.truetype(fp, 40),
                ImageFont.truetype(fp, 28),
                ImageFont.truetype(fp, 22),
            )
    dflt = ImageFont.load_default()
    return dflt, dflt, dflt


def build_pdf(output_path: Path, num_markers: int = 4):
    num_markers = max(1, min(10, int(num_markers)))
    font_title, font_med, font_small = get_fonts()

    # PAGE 1: 4.0 cm set (row of up to 4) + 5.0 cm set (2x2 grid)
    p1 = Image.new('RGB', (A4_W, A4_H), (255, 255, 255))
    d1 = ImageDraw.Draw(p1)
    total_pages = 2 + max(0, math.ceil(max(0, num_markers - 4) / 4))
    d1.text(
        (cm_to_px(1.2), cm_to_px(0.8)),
        f'DRONA PLUTO SWARM - PRINTABLE ARUCO MARKERS (DICT_4X4_50) [PAGE 1/{total_pages}]',
        fill=(15, 23, 42), font=font_title
    )
    d1.text(
        (cm_to_px(1.2), cm_to_px(1.45)),
        'IMPORTANT: Print at 100% Scale (Actual Size, Fit-to-Page OFF). Arrow points toward drone nose (+X_body).',
        fill=(180, 30, 30), font=font_small
    )
    draw_calibration_ruler(d1, cm_to_px(1.2), cm_to_px(2.4), font_small)

    first_batch = min(4, num_markers)
    d1.text((cm_to_px(1.2), cm_to_px(3.5)), 'SET A: 4.0 cm x 4.0 cm (Canopy-Mounted Direct Fit)', fill=(15, 23, 42), font=font_med)
    for i in range(first_batch):
        cx = cm_to_px(3.1 + i * 4.9)
        cy = cm_to_px(7.0)
        stamp_marker_block(p1, d1, cx, cy, i, black_cm=4.0, qz_cm=0.35, font=font_med, font_small=font_small)

    d1.text((cm_to_px(1.2), cm_to_px(10.6)), 'SET B: 5.0 cm x 5.0 cm (Lightweight Cardstock Plate)', fill=(15, 23, 42), font=font_med)
    for i in range(first_batch):
        col = i % 2
        row = i // 2
        cx = cm_to_px(5.6 + col * 9.5)
        cy = cm_to_px(15.2 + row * 7.6)
        stamp_marker_block(p1, d1, cx, cy, i, black_cm=5.0, qz_cm=0.50, font=font_med, font_small=font_small)

    # PAGE 2+: 7.0 cm set (2x2 grid per page) for high-altitude 9-10 ft detection
    extra_pages = []
    for start_id in range(0, num_markers, 4):
        page_num = 2 + (start_id // 4)
        p_hi = Image.new('RGB', (A4_W, A4_H), (255, 255, 255))
        d_hi = ImageDraw.Draw(p_hi)
        end_id = min(num_markers - 1, start_id + 3)
        d_hi.text(
            (cm_to_px(1.2), cm_to_px(0.8)),
            f'DRONA PLUTO SWARM - 7.0 cm MARKERS (IDs {start_id}..{end_id}) [PAGE {page_num}/{total_pages}]',
            fill=(15, 23, 42), font=font_title
        )
        d_hi.text(
            (cm_to_px(1.2), cm_to_px(1.45)),
            'SET C: 7.0 cm x 7.0 cm (Recommended for 9-10 ft Ceiling Camera Detection, <2g Foam/Card Mount)',
            fill=(15, 23, 42), font=font_small
        )
        draw_calibration_ruler(d_hi, cm_to_px(1.2), cm_to_px(2.4), font_small)

        for local_idx in range(min(4, num_markers - start_id)):
            marker_id = start_id + local_idx
            col = local_idx % 2
            row = local_idx // 2
            cx = cm_to_px(5.6 + col * 9.8)
            cy = cm_to_px(8.8 + row * 10.6)
            stamp_marker_block(p_hi, d_hi, cx, cy, marker_id, black_cm=7.0, qz_cm=0.70, font=font_med, font_small=font_small)
        extra_pages.append(p_hi)

    output_path.parent.mkdir(parents=True, exist_ok=True)
    p1.save(str(output_path), 'PDF', resolution=DPI, save_all=True, append_images=extra_pages)
    print(f'Generated printable 1:1 A4 ArUco PDF ({num_markers} markers): {output_path} ({output_path.stat().st_size} bytes)')


def main():
    default_out = Path(__file__).resolve().parents[3] / 'markers' / 'aruco_markers_A4.pdf'
    parser = argparse.ArgumentParser(description='Generate 1:1 A4 printable DICT_4X4_50 ArUco sheet')
    parser.add_argument('--output', type=Path, default=default_out)
    parser.add_argument('--num-markers', type=int, default=4, help='Number of marker IDs to generate (1..10)')
    args = parser.parse_args()
    build_pdf(args.output, num_markers=args.num_markers)


if __name__ == '__main__':
    main()
