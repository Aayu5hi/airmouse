import socket
import json
import math
import numpy as np
import cv2

# Grid & Arena Configuration
GRID_SIZE = 15.0       # 15m x 15m Arena
RESOLUTION = 0.10      # 10cm per cell -> 150x150 grid
GRID_DIM = int(GRID_SIZE / RESOLUTION)

class LiveGCSMapRenderer:
    def __init__(self):
        # 0.0 = Unknown (Gray), Negative = Free Space (White), Positive = Occupied Wall (Dark)
        self.log_odds_grid = np.zeros((GRID_DIM, GRID_DIM), dtype=np.float32)
        self.drone_path = []
        self.survivors = []

    def update_map(self, x, y, yaw, sensor_offset_deg, distance):
        if distance >= 3.8 or distance <= 0.15:
            return  # Filter noisy readings

        global_angle = math.radians(yaw + sensor_offset_deg)
        max_steps = int(distance / RESOLUTION)

        # Raytrace ultrasonic cone beam
        for step in range(max_steps + 1):
            r = step * RESOLUTION
            target_x = x + r * math.cos(global_angle)
            target_y = y + r * math.sin(global_angle)
            
            cell_x = int(target_x / RESOLUTION)
            cell_y = int(target_y / RESOLUTION)

            if 0 <= cell_x < GRID_DIM and 0 <= cell_y < GRID_DIM:
                if step < max_steps:
                    self.log_odds_grid[cell_y, cell_x] -= 0.25  # Free space probability
                else:
                    self.log_odds_grid[cell_y, cell_x] += 1.0   # Wall obstacle probability

        self.log_odds_grid = np.clip(self.log_odds_grid, -4.0, 4.0)

    def render_frame(self, current_x, current_y, current_yaw):
        # Convert log-odds matrix to image representation
        img = np.full((GRID_DIM, GRID_DIM, 3), 128, dtype=np.uint8)  # Gray = Unknown

        img[self.log_odds_grid < -0.6] = [240, 240, 240]  # White = Free Space
        img[self.log_odds_grid > 0.6] = [20, 20, 20]      # Black = Wall

        # Upscale grid for UI display (150x150 -> 600x600 pixels)
        display_img = cv2.resize(img, (600, 600), interpolation=cv2.INTER_NEAREST)
        scale = 600 / GRID_DIM

        # 1. Draw 1m Grid Overlay Lines
        for g in range(0, 600, int(1.0 / RESOLUTION * scale)):
            cv2.line(display_img, (g, 0), (g, 600), (200, 200, 200), 1)
            cv2.line(display_img, (0, g), (600, g), (200, 200, 200), 1)

        # 2. Draw Drone Flight Path History (Blue Line)
        for i in range(1, len(self.drone_path)):
            pt1 = (int(self.drone_path[i-1][0] * scale), int(self.drone_path[i-1][1] * scale))
            pt2 = (int(self.drone_path[i][0] * scale), int(self.drone_path[i][1] * scale))
            cv2.line(display_img, pt1, pt2, (255, 100, 0), 2)

        # 3. Draw Tagged Survivors (Red Markers)
        for surv in self.survivors:
            sx = int((surv['grid_x'] / RESOLUTION) * scale)
            sy = int((surv['grid_y'] / RESOLUTION) * scale)
            cv2.drawMarker(display_img, (sx, sy), (0, 0, 255), cv2.MARKER_CROSS, 18, 2)
            cv2.putText(display_img, f"SURVIVOR #{surv['id']}", (sx + 8, sy - 8),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 255), 1)

        # 4. Draw Current Drone Heading Pointer (Green Circle & Arrow)
        dx = int((current_x / RESOLUTION) * scale)
        dy = int((current_y / RESOLUTION) * scale)
        cv2.circle(display_img, (dx, dy), 6, (0, 255, 0), -1)
        
        # Heading Direction Arrow
        arrow_len = 15
        head_x = int(dx + arrow_len * math.cos(math.radians(current_yaw)))
        head_y = int(dy + arrow_len * math.sin(math.radians(current_yaw)))
        cv2.arrowedLine(display_img, (dx, dy), (head_x, head_y), (0, 255, 0), 2, tipLength=0.3)

        return display_img

def run_live_gcs():
    UDP_PORT = 5005
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", UDP_PORT))

    renderer = LiveGCSMapRenderer()
    sensor_angles = {'front': 0, 'right': 90, 'back': 180, 'left': 270}

    print(f"[LIVE GCS] Listening for telemetry on UDP Port {UDP_PORT}...")
    print("Press 'q' in the window to quit.")

    while True:
        data, _ = sock.recvfrom(2048)
        packet = json.loads(data.decode('utf-8'))

        x, y, yaw = packet['x'], packet['y'], packet['yaw']
        renderer.drone_path.append((x / RESOLUTION, y / RESOLUTION))

        # Apply incoming sensor arrays to grid
        for sensor_name, dist in packet['ranges'].items():
            if sensor_name in sensor_angles:
                renderer.update_map(x, y, yaw, sensor_angles[sensor_name], dist)

        # Check for survivor tag events
        if packet['survivor'] and packet['survivor'] not in renderer.survivors:
            renderer.survivors.append(packet['survivor'])

        # Render and update window
        frame = renderer.render_frame(x, y, yaw)
        cv2.imshow("NIDAR AirMouse - Live GCS Map Stream", frame)

        # Refresh OpenCV GUI window (1ms delay)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break

    cv2.destroyAllWindows()

if __name__ == "__main__":
    run_live_gcs()

def arrow(
    arrow_len = 15
    head_x = int(dx + arrow_len * math.cos(math.radians(current_yaw)))
    head_y = int(dy + arrow_len * math.sin(math.radians(current_yaw)))
    cv2.arrowedLine(display_img, (dx, dy), (head_x, head_y), (0, 255, 0), 2, tipLength=0.3)
)
