#!/usr/bin/env python3
"""Generate X500 model variants with distinct ArUco IDs 0 through 3."""
from pathlib import Path
import re

import cv2


MARKER_SIZE = 0.14


def marker_visuals(marker_id, dictionary):
    if hasattr(cv2.aruco, "generateImageMarker"):
        marker = cv2.aruco.generateImageMarker(
            dictionary, marker_id, 512, borderBits=1
        )
    else:
        marker = cv2.aruco.drawMarker(dictionary, marker_id, 512, borderBits=1)

    marker_size = MARKER_SIZE
    backing_size = marker_size + 0.01
    cell_size = marker_size / 6.0
    visuals = [
        f"""      <visual name="aruco_backing">
        <geometry>
          <box>
            <size>{backing_size:.3f} {backing_size:.3f} 0.0004</size>
          </box>
        </geometry>
        <material>
          <ambient>1 1 1 1</ambient>
          <diffuse>1 1 1 1</diffuse>
        </material>
        <cast_shadows>false</cast_shadows>
      </visual>"""
    ]
    for row in range(6):
        for col in range(6):
            x = round((col + 0.5) * marker.shape[1] / 6)
            y = round((row + 0.5) * marker.shape[0] / 6)
            if marker[y, x] >= 128:
                continue
            px = (col - 2.5) * cell_size
            py = (2.5 - row) * cell_size
            visuals.append(
                f"""      <visual name="aruco_{marker_id}_cell_{row}_{col}">
        <pose>{px:.8f} {py:.8f} 0.00035 0 0 0</pose>
        <geometry><box><size>{cell_size:.8f} {cell_size:.8f} 0.0002</size></box></geometry>
        <material><ambient>0 0 0 1</ambient><diffuse>0 0 0 1</diffuse></material>
        <cast_shadows>false</cast_shadows>
      </visual>"""
            )
    return "\n".join(visuals)


def main():
    package_dir = Path(__file__).resolve().parents[1]
    template = package_dir / "models" / "x500_aruco" / "model.sdf"
    config_template = package_dir / "models" / "x500_aruco" / "model.config"
    text = template.read_text()
    backing_pattern = re.compile(
        r'      <visual name="aruco_backing">.*?      </visual>\n', re.DOTALL
    )
    cell_pattern = re.compile(
        r'      <visual name="aruco_0_cell_[^"]+">.*?      </visual>\n',
        re.DOTALL,
    )
    text, backing_count = backing_pattern.subn("", text, count=1)
    text, cell_count = cell_pattern.subn("", text)
    if backing_count != 1 or cell_count == 0:
        raise RuntimeError(f"Could not locate ArUco visuals in {template}")
    link_end = "    </link>\n\n    <joint name=\"aruco_tag_mount\""
    if link_end not in text:
        raise RuntimeError(f"Could not locate ArUco tag link in {template}")
    insert_at = text.index(link_end)

    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    config_text = config_template.read_text()
    model_specs = [("x500_aruco", 0)] + [
        (f"x500_aruco_{marker_id}", marker_id) for marker_id in range(4)
    ]
    for model_name, marker_id in model_specs:
        visuals = marker_visuals(marker_id, dictionary) + "\n"
        model_text = (
            text[:insert_at]
            + visuals
            + text[insert_at:]
        )
        if model_name != "x500_aruco":
            model_text = model_text.replace(
                'name="x500_aruco"', f'name="{model_name}"', 1
            )
        model_dir = package_dir / "models" / model_name
        model_dir.mkdir(parents=True, exist_ok=True)
        (model_dir / "model.sdf").write_text(model_text)
        config = (
            config_text
            .replace("x500_aruco", model_name)
            .replace("ID 0.", f"ID {marker_id}.")
        )
        (model_dir / "model.config").write_text(config)


if __name__ == "__main__":
    main()
