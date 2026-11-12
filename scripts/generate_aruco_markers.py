#!/usr/bin/env python3
"""Generate the four top-mounted ArUco textures used by the Gazebo world."""
from pathlib import Path
import re

import cv2

# Scaled for the 16 cm Pluto 1.2 (original X3 design was 0.47 m wide).
DRONE_SCALE = 0.16 / 0.47
MARKER_SIZE = 0.035
MARKER_BACKING_SIZE = MARKER_SIZE * 0.30 / 0.28
MARKER_Z = 0.065 * DRONE_SCALE
MARKER_CELL_Z = MARKER_Z + 0.00035


def main():
    workspace = Path(__file__).resolve().parents[1]
    output = workspace / "src/drone_sim/models/aruco_markers/materials/textures"
    output.mkdir(parents=True, exist_ok=True)
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    for marker_id in range(4):
        if hasattr(cv2.aruco, 'generateImageMarker'):
            marker = cv2.aruco.generateImageMarker(dictionary, marker_id, 512, borderBits=1)
        else:
            marker = cv2.aruco.drawMarker(dictionary, marker_id, 512, borderBits=1)
        # Give the marker a small white quiet zone so the black border stays visible.
        canvas = cv2.copyMakeBorder(marker, 32, 32, 32, 32, cv2.BORDER_CONSTANT, value=255)
        if not cv2.imwrite(str(output / f"aruco_{marker_id}.png"), canvas):
            raise RuntimeError(f"Could not write ArUco marker {marker_id}")

        # Use explicit SDF geometry for the simulated markers. Gazebo's texture
        # handling varies by renderer; individual cells remain clearly visible.
        cell = MARKER_SIZE / 6.0
        visuals = [f'''      <visual name="aruco_marker_{marker_id}_backing">
        <pose>0 0 {MARKER_Z:.6f} 0 0 0</pose>
        <geometry><box><size>{MARKER_BACKING_SIZE:.6f} {MARKER_BACKING_SIZE:.6f} 0.0005</size></box></geometry>
        <material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse></material>
        <cast_shadows>false</cast_shadows>
      </visual>''']
        for row in range(6):
            for col in range(6):
                # Sample each cell center from the generated 6x6 marker grid.
                bit_x = round((col + 0.5) * marker.shape[1] / 6)
                bit_y = round((row + 0.5) * marker.shape[0] / 6)
                if marker[bit_y, bit_x] >= 128:
                    continue
                x = (col - 2.5) * cell
                y = (2.5 - row) * cell
                visuals.append(f'''      <visual name="aruco_marker_{marker_id}_cell_{row}_{col}">
        <pose>{x:.8f} {y:.8f} {MARKER_CELL_Z:.6f} 0 0 0</pose>
        <geometry><box><size>{cell:.8f} {cell:.8f} 0.0002</size></box></geometry>
        <material><ambient>0 0 0 1</ambient><diffuse>0 0 0 1</diffuse></material>
        <cast_shadows>false</cast_shadows>
      </visual>''')

        model_path = workspace / f"src/drone_sim/models/X3_{marker_id + 1}/model.sdf"
        model_sdf = model_path.read_text()
        old_visual = re.compile(
            rf'(?:      <visual name="aruco_marker_{marker_id}[^\"]*">.*?      </visual>\n)+',
            re.DOTALL,
        )
        updated, count = old_visual.subn("\n".join(visuals) + "\n", model_sdf, count=1)
        if count != 1:
            raise RuntimeError(f"Could not find existing marker visual in {model_path}")
        model_path.write_text(updated)


if __name__ == "__main__":
    main()
