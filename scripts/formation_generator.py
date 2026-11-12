import math
import numpy as np


class FormationGenerator:
    """
    Generates formation coordinates for multi-drone swarms.
    Compatible with both X3 Gazebo simulation and Pluto hardware.
    """

    def __init__(self, num_drones=4, center=(0.0, 0.0, 1.5)):
        self.num_drones = num_drones
        self.center_x = center[0]
        self.center_y = center[1]
        self.center_z = center[2]

        self.spacing = 1.0       # line inter-drone distance (m)
        self.radius = 1.2        # circular formation radius (m)
        self.square_side = 3.0   # square side length (m)

    # 1. Square Formation (Milestone)
    def generate_square(self, side=None):
        if side is not None:
            self.square_side = side
        half = self.square_side / 2.0
        offsets = [
            (-half, -half),
            ( half, -half),
            ( half,  half),
            (-half,  half)
        ]
        return [
            (self.center_x + ox, self.center_y + oy, self.center_z)
            for ox, oy in offsets[:self.num_drones]
        ]

    # 2. Line Formation (Task 1)
    def generate_line(self, spacing=None, axis='y'):
        if spacing is not None:
            self.spacing = spacing

        positions = []
        for i in range(self.num_drones):
            offset = (i - (self.num_drones - 1) / 2.0) * self.spacing
            if axis == 'y':
                positions.append((self.center_x, self.center_y + offset, self.center_z))
            else:
                positions.append((self.center_x + offset, self.center_y, self.center_z))
        return positions

    # 3. Circular Formation (Task 2)
    def generate_circle(self, radius=None):
        if radius is not None:
            self.radius = radius

        positions = []
        for i in range(self.num_drones):
            theta = 2.0 * math.pi * i / self.num_drones
            x = self.center_x + self.radius * math.cos(theta)
            y = self.center_y + self.radius * math.sin(theta)
            z = self.center_z
            positions.append((x, y, z))
        return positions


def main():
    formation = FormationGenerator(num_drones=4, center=(0.0, 0.0, 1.5))

    print("\n========== SQUARE FORMATION ==========")
    for i, pos in enumerate(formation.generate_square(side=3.0)):
        print(f"Drone {i+1}: X={pos[0]:.2f}, Y={pos[1]:.2f}, Z={pos[2]:.2f}")

    print("\n========== LINE FORMATION ==========")
    for i, pos in enumerate(formation.generate_line(spacing=1.0)):
        print(f"Drone {i+1}: X={pos[0]:.2f}, Y={pos[1]:.2f}, Z={pos[2]:.2f}")

    print("\n========== CIRCULAR FORMATION ==========")
    for i, pos in enumerate(formation.generate_circle(radius=1.2)):
        print(f"Drone {i+1}: X={pos[0]:.2f}, Y={pos[1]:.2f}, Z={pos[2]:.2f}")


if __name__ == "__main__":
    main()

