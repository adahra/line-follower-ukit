# track.py — Track definitions for line follower simulator
# B-shaped track matching arena_line.jpg
import numpy as np
import math

# --- Constants ---
SENSOR_OFFSET_LATERAL = 0.013  # sensor kiri/kanan +/- 1.3 cm dari sumbu
SENSOR_AHEAD = 0.12            # sensor di depan poros roda
TAPE_HALF = 0.0095             # setengah lebar pita 1.9 cm
SENSOR_RAMP = 0.015            # lebar transisi baca (m)
SENSOR_FLOOR = 1.0             # bacaan di luar jangkauan
LINE_NOISE_STD = 0.3           # derau bacaan IR (skala 0-20)
WHEELBASE = 0.16               # jarak antar roda (m)
SPEED_TO_V = 0.004             # servo unit -> m/s (speed 150 = 0.6 m/s)


def _b_shape_loop():
    """B-shaped track: piecewise construction
    - Right side: long straight vertical (y from -1.3 to 1.3)
    - Top right: 90-degree turn CW
    - Top: slight curve left
    - Top left: 90-degree turn CCW
    - Left side: two S-curves
    - Bottom left: 90-degree turn CW
    - Bottom: slight curve right
    - Bottom right: 90-degree turn CW back to start
    """
    segments = []
    
    # Right straight: vertical line x=1.4, y from -1.3 to 1.3
    y_vals = np.linspace(-1.3, 1.3, 180)
    x_vals = np.full_like(y_vals, 1.4)
    segments.append(np.stack([x_vals, y_vals], axis=1))
    
    # Top right 90-degree turn CW: quarter circle from (1.4, 1.3) to (0.1, 1.4)
    # Center at (1.4, 1.4), radius 0.1
    th = np.linspace(-math.pi/2, 0, 30)
    x_turn = 1.4 + 0.1 * np.cos(th)
    y_turn = 1.4 + 0.1 * np.sin(th)
    segments.append(np.stack([x_turn, y_turn], axis=1))
    
    # Top slight curve left: x from 0.1 to -1.2, y ~ 1.4
    x_top = np.linspace(0.1, -1.2, 60)
    y_top = 1.4 + 0.05 * np.sin(np.linspace(0, math.pi, 60))
    segments.append(np.stack([x_top, y_top], axis=1))
    
    # Top left 90-degree turn CCW: quarter circle from (-1.2, 1.4) to (-1.3, 0.1)
    th = np.linspace(math.pi/2, math.pi, 30)
    x_turn = -1.3 + 0.1 * np.cos(th)
    y_turn = 1.3 + 0.1 * np.sin(th)
    segments.append(np.stack([x_turn, y_turn], axis=1))
    
    # Left side: two S-curves from y=0.1 to y=-0.1
    y_left = np.linspace(0.1, -0.1, 120)
    # S-curve 1: x from -1.3 to -0.8
    # S-curve 2: x from -0.8 to -1.3
    x_left = -1.3 + 0.5 * np.sin(4 * np.pi * (0.1 - y_left) / 0.2) + 0.1 * np.sin(8 * np.pi * (0.1 - y_left) / 0.2)
    segments.append(np.stack([x_left, y_left], axis=1))
    
    # Bottom left 90-degree turn CW: quarter circle from (-1.3, -0.1) to (-1.2, -1.3)
    th = np.linspace(math.pi, 3*math.pi/2, 30)
    x_turn = -1.3 + 0.1 * np.cos(th)
    y_turn = -1.3 + 0.1 * np.sin(th)
    segments.append(np.stack([x_turn, y_turn], axis=1))
    
    # Bottom slight curve right: x from -1.2 to 0.1, y ~ -1.4
    x_bottom = np.linspace(-1.2, 0.1, 60)
    y_bottom = -1.4 + 0.05 * np.sin(np.linspace(0, math.pi, 60))
    segments.append(np.stack([x_bottom, y_bottom], axis=1))
    
    # Bottom right 90-degree turn CW: quarter circle from (0.1, -1.3) to (1.4, -1.3)
    th = np.linspace(3*math.pi/2, 2*math.pi, 30)
    x_turn = 1.4 + 0.1 * np.cos(th)
    y_turn = -1.3 + 0.1 * np.sin(th)
    segments.append(np.stack([x_turn, y_turn], axis=1))
    
    # Concatenate all segments
    loop = np.vstack(segments)
    return loop


def _crossing_segment():
    """90-degree crossing segment at top right (start/finish) - where right straight meets top curve.
    Robot is going UP (theta=pi/2), so crossing should be HORIZONTAL (perp = (1, 0)).
    """
    perp = np.array([1.0, 0.0])  # Horizontal crossing for robot going UP
    c = np.array([1.4, 1.3])  # Top right corner of B-shape
    return np.stack([c - 0.35 * perp, c + 0.35 * perp], axis=0)


def _crossing_segment_left():
    """90-degree crossing segment at bottom left - where left S-curves meet bottom.
    Robot is going DOWN/LEFT along left S-curves, then turns RIGHT along bottom.
    Crossing should be VERTICAL (perp = (0, 1)).
    """
    perp = np.array([0.0, 1.0])  # Vertical crossing for robot going LEFT/DOWN
    c = np.array([-1.3, -0.1])  # Bottom left corner of B-shape
    return np.stack([c - 0.35 * perp, c + 0.35 * perp], axis=0)


class Track:
    """Track representation with B-shape track and crossing segments"""
    
    def __init__(self, track_type="b_shape"):
        self.track_type = track_type
        self.loop = self._create_loop()
        self.cross = _crossing_segment()
        self.cross_left = _crossing_segment_left()
        self.seg_all = [self.loop, self.cross, self.cross_left]
        self.n_loop = len(self.loop)
    
    def _create_loop(self):
        if self.track_type == "b_shape":
            return _b_shape_loop()
        elif self.track_type == "oval":
            return self._oval_loop()
        elif self.track_type == "square":
            return self._square_loop()
        else:
            return _b_shape_loop()
    
    def _oval_loop(self):
        """Standard oval track"""
        th = np.linspace(0, 2 * math.pi, 720, endpoint=False)
        r = 1.4 + 0.42 * np.sin(3 * th)
        return np.stack([r * np.cos(th), r * np.sin(th)], axis=1)
    
    def _square_loop(self):
        """Square track with 90-degree turns"""
        th = np.linspace(0, 2 * math.pi, 720, endpoint=False)
        r = 1.2 + 0.3 * np.sin(2 * th)
        return np.stack([r * np.cos(th), r * np.sin(th)], axis=1)
    
    def dist_to(self, p, poly):
        """Distance from point p to polyline"""
        a = poly[:-1]
        b = poly[1:]
        ap = p - a
        ab = b - a
        t = np.clip((ap * ab).sum(1) / (ab * ab).sum(1), 0, 1)
        proj = a + t[:, None] * ab
        return float(np.min(np.linalg.norm(p - proj, axis=1)))
    
    def baca_mentah(self, p):
        """Raw IR reading 0-20 (higher on line)"""
        d_loop = self.dist_to(p, self.loop)
        d_cross = self.dist_to(p, self.cross)
        d_cross_left = self.dist_to(p, self.cross_left)
        d = min(d_loop, d_cross, d_cross_left)
        
        # 20 when on tape (d <= TAPE_HALF), drop to floor in SENSOR_RAMP
        frac = (0.0175 - d) / SENSOR_RAMP
        frac = max(0.0, min(1.0, frac))
        return max(0.0, min(20.0, SENSOR_FLOOR + 19.0 * frac))
    
    def indeks_loop(self, p):
        """Nearest loop index (for lap timer)"""
        d2 = ((self.loop - p) ** 2).sum(1)
        return int(np.argmin(d2))
    
    def panjang_loop(self):
        """Total loop length"""
        seg = np.diff(self.loop, axis=0)
        return float(np.linalg.norm(seg, axis=1).sum())


# Backwards compatibility functions
def _main_loop():
    """Legacy function"""
    return _b_shape_loop()


if __name__ == "__main__":
    # Test track creation
    track = Track("b_shape")
    print(f"Track type: {track.track_type}")
    print(f"Loop length: {track.panjang_loop():.2f} m")
    print(f"Loop points: {len(track.loop)}")
    
    # Test sensor readings at various positions
    test_points = [
        (1.4, 0),      # Right straight
        (1.4, 1.0),    # Top right
        (0, 1.4),      # Top
        (-1.4, 1.0),   # Top left
        (-1.4, 0),     # Left curve
        (-1.4, -1.0),  # Bottom left
        (0, -1.4),     # Bottom
        (1.4, -1.0),   # Bottom right
        (1.4, 0.5),    # Right straight middle
        (-1.0, 0.5),   # Left S-curve
    ]
    
    for px, py in test_points:
        reading = track.baca_mentah(np.array([px, py]))
        print(f"Position ({px:.1f}, {py:.1f}): IR reading = {reading:.1f}")