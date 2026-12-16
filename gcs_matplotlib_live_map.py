import socket
import json
import math
import numpy as np

# Force macOS GUI backend BEFORE importing pyplot
import matplotlib
matplotlib.use('TkAgg')
import matplotlib.pyplot as plt

# Arena & Mapping Setup
GRID_SIZE = 15.0       # 15m x 15m Arena
RESOLUTION = 0.10      # 10cm per cell -> 150x150 grid
GRID_DIM = int(GRID_SIZE / RESOLUTION)

class MatplotlibGCSMapRenderer:
    def __init__(self):
        self.log_odds_grid = np.zeros((GRID_DIM, GRID_DIM), dtype=np.float32)
        self.drone_path_x = []
        self.drone_path_y = []
        self.survivors = []

    def update_map(self, x, y, yaw, sensor_offset_deg, distance):
        if distance >= 3.8 or distance <= 0.15:
            return

        global_angle = math.radians(yaw + sensor_offset_deg)
        max_steps = int(distance / RESOLUTION)

        for step in range(max_steps + 1):
            r = step * RESOLUTION
            target_x = x + r * math.cos(global_angle)
            target_y = y + r * math.sin(global_angle)
            
            cell_x = int(target_x / RESOLUTION)
            cell_y = int(target_y / RESOLUTION)

            if 0 <= cell_x < GRID_DIM and 0 <= cell_y < GRID_DIM:
                if step < max_steps:
                    self.log_odds_grid[cell_y, cell_x] -= 0.25
                else:
                    self.log_odds_grid[cell_y, cell_x] += 1.0

        self.log_odds_grid = np.clip(self.log_odds_grid, -4.0, 4.0)

def run_matplotlib_gcs():
    UDP_PORT = 5005
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", UDP_PORT))

    renderer = MatplotlibGCSMapRenderer()
    sensor_angles = {'front': 0, 'right': 90, 'back': 180, 'left': 270}

    # Enable Matplotlib Interactive Live Mode
    plt.ion()
    fig, ax = plt.subplots(figsize=(7, 7))
    fig.canvas.manager.set_window_title("NIDAR AirMouse - Live GCS Map")

    print(f"[LIVE GCS] Listening on UDP Port {UDP_PORT}...")
    print("[LIVE GCS] Waiting for telemetry packets from simulator...")

    packet_count = 0

    while True:
        try:
            sock.settimeout(0.1)
            data, _ = sock.recvfrom(2048)
            packet = json.loads(data.decode('utf-8'))
            
            packet_count += 1
            x, y, yaw = packet['x'], packet['y'], packet['yaw']
            print(f"[PACKET #{packet_count}] Received Pose: ({x:.2f}m, {y:.2f}m, {yaw:.0f}°)")

            renderer.drone_path_x.append(x)
            renderer.drone_path_y.append(y)

            for sensor_name, dist in packet['ranges'].items():
                if sensor_name in sensor_angles:
                    renderer.update_map(x, y, yaw, sensor_angles[sensor_name], dist)

            if packet['survivor'] and packet['survivor'] not in renderer.survivors:
                renderer.survivors.append(packet['survivor'])

            # Render Frame
            ax.clear()
            
            display_grid = np.full((GRID_DIM, GRID_DIM), 0.5)
            display_grid[renderer.log_odds_grid < -0.6] = 1.0
            display_grid[renderer.log_odds_grid > 0.6] = 0.0

            ax.imshow(display_grid, cmap='gray', origin='lower',
                      extent=[0, GRID_SIZE, 0, GRID_SIZE], vmin=0, vmax=1)

            ax.set_xticks(np.arange(0, 16, 1.0))
            ax.set_yticks(np.arange(0, 16, 1.0))
            ax.grid(True, which='both', color='gray', linestyle=':', linewidth=0.5)

            if len(renderer.drone_path_x) > 1:
                ax.plot(renderer.drone_path_x, renderer.drone_path_y, color='blue', linewidth=2)

            for surv in renderer.survivors:
                ax.plot(surv['grid_x'], surv['grid_y'], 'rx', markersize=12, markeredgewidth=3)
                ax.text(surv['grid_x'] + 0.3, surv['grid_y'] + 0.3, f"SURVIVOR #{surv['id']}",
                        color='red', fontweight='bold', fontsize=9)

            ax.plot(x, y, 'go', markersize=8)
            dx = 0.6 * math.cos(math.radians(yaw))
            dy = 0.6 * math.sin(math.radians(yaw))
            ax.arrow(x, y, dx, dy, head_width=0.3, head_length=0.3, fc='green', ec='green')

            ax.set_xlim(0, 15)
            ax.set_ylim(0, 15)
            ax.set_title(f"Live GCS Arena Map | Packet #{packet_count}")
            
            plt.draw()
            plt.pause(0.001)

        except socket.timeout:
            plt.pause(0.05)
        except Exception as e:
            print("[ERROR]", e)
            break

if __name__ == "__main__":
    run_matplotlib_gcs()