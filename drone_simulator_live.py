import socket
import time
import json
import math
import random

# Ground truth maze boundaries (15m x 15m arena)
MAZE_WALLS = [
    (0, 0, 15, 0),    # Bottom wall
    (15, 0, 15, 15),  # Right wall
    (15, 15, 0, 15),  # Top wall
    (0, 15, 0, 0),    # Left wall
    (3, 0, 3, 10),    # Internal corridor wall 1
    (8, 5, 8, 15),    # Internal corridor wall 2
    (12, 0, 12, 10)   # Internal corridor wall 3
]

def ray_cast(x, y, angle_rad, max_range=4.0):
    """Simulate ultrasonic beam range-finding with acoustic noise."""
    dx = math.cos(angle_rad)
    dy = math.sin(angle_rad)
    min_dist = max_range

    for x1, y1, x2, y2 in MAZE_WALLS:
        denom = (x1 - x2) * dy - (y1 - y2) * dx
        if abs(denom) < 1e-6:
            continue
        t = ((x1 - x) * dy - (y1 - y) * dx) / denom
        u = -((x1 - x2) * (y1 - y) - (y1 - y2) * (x1 - x)) / denom

        if 0 <= t <= 1 and u > 0:
            if u < min_dist:
                min_dist = u

    noise = random.gauss(0, 0.03)
    return round(max(0.1, min(max_range, min_dist + noise)), 2)

def run_live_stream():
    UDP_IP = "127.0.0.1"  # Broadcast locally (Loopback)
    UDP_PORT = 5005
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    waypoints = [
        (1.5, 1.5, 0), (1.5, 13.5, 90), (5.5, 13.5, 180),
        (5.5, 2.0, 270), (10.0, 2.0, 0), (10.0, 13.5, 90)
    ]
    
    current_x, current_y, current_yaw = 1.5, 1.5, 0.0
    time_step = 0.0

    print(f"[SIMULATOR] Streaming live UDP telemetry to {UDP_IP}:{UDP_PORT}...")
    
    for target_x, target_y, target_yaw in waypoints:
        steps = 50  # Steps per leg for smooth live animation
        for i in range(steps):
            time_step += 0.05
            alpha = (i + 1) / steps
            
            x = current_x + alpha * (target_x - current_x)
            y = current_y + alpha * (target_y - current_y)
            yaw = current_yaw + alpha * (target_yaw - current_yaw)
            
            # Read 4 ultrasonic sensors
            angles_rel = [0, 90, 180, 270]
            ranges = {}
            for label, angle in zip(['front', 'right', 'back', 'left'], angles_rel):
                global_rad = math.radians(yaw + angle)
                ranges[label] = ray_cast(x, y, global_rad)
            
            # Trigger survivor event when passing position (5.5, 7.0)
            survivor = None
            if abs(x - 5.5) < 0.3 and abs(y - 7.0) < 0.3:
                survivor = {"id": 1, "grid_x": 5.5, "grid_y": 7.0, "confidence": 0.95}

            packet = {
                "timestamp": round(time_step, 2),
                "x": round(x, 3),
                "y": round(y, 3),
                "yaw": round(yaw, 1),
                "ranges": ranges,
                "survivor": survivor
            }

            # Send packet live over UDP
            sock.sendto(json.dumps(packet).encode('utf-8'), (UDP_IP, UDP_PORT))
            
            time.sleep(0.05)  # 20 Hz loop rate (50 ms per packet)

            current_x, current_y, current_yaw = x, y, yaw

    print("[SIMULATOR] Stream complete.")

if __name__ == "__main__":
    run_live_stream()