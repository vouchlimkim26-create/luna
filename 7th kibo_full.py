import math
import random
import time

# =====================================================================
# 1. PATH PLANNER (src/planner.py)
# =====================================================================
class PathPlanner:
    """Handles Checkpoint Ordering & 3D Euclidean Trajectory Optimization using a Nearest-Neighbor approach."""
    
    def __init__(self, start_pos=(0.0, 0.0, 0.0)):
        self.start_pos = start_pos

    def calculate_distance_3d(self, pos1, pos2):
        """Calculates the Euclidean distance between two 3D coordinate tuples."""
        return math.sqrt(sum((p1 - p2) ** 2 for p1, p2 in zip(pos1, pos2)))

    def optimize_route(self, checkpoints):
        """
        Orders checkpoints using a 3D Nearest-Neighbor algorithm to reduce total path length.
        checkpoints: List of dicts e.g., [{'id': 1, 'pos': (x, y, z), 'ar_tag': 'AR_01'}]
        """
        if not checkpoints:
            return [], 0.0

        unvisited = list(checkpoints)
        ordered_route = []
        current_pos = self.start_pos
        total_distance = 0.0

        # Calculate original unordered distance for comparison baseline
        raw_distance = 0.0
        prev_raw = self.start_pos
        for cp in checkpoints:
            raw_distance += self.calculate_distance_3d(prev_raw, cp['pos'])
            prev_raw = cp['pos']

        while unvisited:
            # Find closest next checkpoint
            closest_cp = min(unvisited, key=lambda cp: self.calculate_distance_3d(current_pos, cp['pos']))
            dist = self.calculate_distance_3d(current_pos, closest_cp['pos'])
            
            total_distance += dist
            current_pos = closest_cp['pos']
            
            ordered_route.append(closest_cp)
            unvisited.remove(closest_cp)

        reduction = ((raw_distance - total_distance) / raw_distance * 100) if raw_distance > 0 else 0.0
        print(f"[Planner] Route Optimized. NN Length: {total_distance:.2f}m vs Raw: {raw_distance:.2f}m (Saved: {reduction:.1f}%)")
        
        return ordered_route, total_distance


# =====================================================================
# 2. MARKER INSPECTOR (src/marker_inspector.py)
# =====================================================================
class MarkerInspector:
    """Handles closed-loop pose verification, alignment locks, and sensor data simulation."""
    
    def __init__(self, position_tolerance=0.05):
        self.position_tolerance = position_tolerance

    def verify_pose_lock(self, current_pose, target_pos):
        """Checks if the 3-axis bounding tolerance satisfies alignment parameters."""
        dx = abs(current_pose[0] - target_pos[0])
        dy = abs(current_pose[1] - target_pos[1])
        dz = abs(current_pose[2] - target_pos[2])
        
        is_aligned = dx <= self.position_tolerance and dy <= self.position_tolerance and dz <= self.position_tolerance
        return is_aligned, dx, dy, dz

    def scan_leak_and_ar(self, checkpoint_id, ar_tag):
        """Simulates verification of AR tags and ultrasonic/pressure leak sensors."""
        # Simulated sensor ranges mirroring real Kibo telemetry parameters
        pressure_reading = round(random.uniform(101.1, 101.4), 2)  # kPa
        ultrasonic_db = round(random.uniform(20.0, 45.0), 1)      # dB
        
        # Determine if a simulated anomaly is present
        status = "NORMAL" if ultrasonic_db < 40.0 else "LEAK DETECTED"
        
        finding = {
            "cp_id": checkpoint_id,
            "ar_tag": ar_tag,
            "sensor_reading": f"{pressure_reading} kPa / {ultrasonic_db} dB ({status})"
        }
        return finding


# =====================================================================
# 3. MISSION CONTROL MAIN EXECUTABLE (src/main_mission.py)
# =====================================================================
class IntBall2MissionControl:
    """Core state machine managing JAXA Int-Ball2 execution trace inside the ISS Kibo module."""
    
    def __init__(self):
        self.state = "INIT"
        self.current_pose = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]  # X, Y, Z, Roll, Pitch, Yaw
        self.logged_findings = []
        self.mission_time = 0.0
        
        # Hardware configuration parameters
        self.planner = PathPlanner(start_pos=(0.0, 0.0, 0.0))
        self.inspector = MarkerInspector(position_tolerance=0.05)
        
        # Test checkpoints inside JEM Kibo interior coordinates
        self.checkpoints = [
            {'id': 1, 'pos': (1.2, -0.4, 0.5), 'ar_tag': 'Tag_Alpha'},
            {'id': 2, 'pos': (0.3, 0.8, -0.2), 'ar_tag': 'Tag_Beta'},
            {'id': 3, 'pos': (2.1, 0.1, 0.9), 'ar_tag': 'Tag_Gamma'},
            {'id': 4, 'pos': (-0.5, -0.7, 0.1), 'ar_tag': 'Tag_Delta'},
            {'id': 5, 'pos': (1.5, 0.6, -0.6), 'ar_tag': 'Tag_Epsilon'}
        ]
        self.route = []
        self.total_path_length = 0.0
        self.current_target_idx = 0

    def step_state_machine(self):
        print(f"\n>>> CURRENT STATE: {self.state} <<<")
        
        if self.state == "INIT":
            print("[System] Initializing Int-Ball2 components and loading Keep-Out Zone map boundaries...")
            self.state = "PLANNING"
            
        elif self.state == "PLANNING":
            print(f"[System] Sorting {len(self.checkpoints)} target checkpoints via 3D Nearest-Neighbor path routing...")
            self.route, self.total_path_length = self.planner.optimize_route(self.checkpoints)
            self.current_target_idx = 0
            self.state = "NAVIGATING"
            
        elif self.state == "NAVIGATING":
            target = self.route[self.current_target_idx]
            print(f"[Telemetry] Moving to Checkpoint {target['id']} at coordinates {target['pos']}...")
            
            # Simulate closed-loop positioning step towards target coordinates
            self.current_pose[0] = target['pos'][0]
            self.current_pose[1] = target['pos'][1]
            self.current_pose[2] = target['pos'][2]
            
            self.state = "ALIGNING"
            
        elif self.state == "ALIGNING":
            target = self.route[self.current_target_idx]
            aligned, dx, dy, dz = self.inspector.verify_pose_lock(self.current_pose, target['pos'])
            
            print(f"[Verification] Delta Matrix -> dx: {dx:.2f}, dy: {dy:.2f}, dz: {dz:.2f}")
            if aligned:
                print(f"[Verification] 3-axis bounding alignment locked within ±{self.inspector.position_tolerance}m tolerance.")
                self.state = "SCAN_AR"
            else:
                print("[Warning] Realignment thruster pulse required.")
                
        elif self.state == "SCAN_AR":
            target = self.route[self.current_target_idx]
            print(f"[Sensor] Capturing image payload and executing ultrasonic analysis on {target['ar_tag']}...")
            finding = self.inspector.scan_leak_and_ar(target['id'], target['ar_tag'])
            self.logged_findings.append(finding)
            print(f"[Sensor] Recorded Logged Finding: {finding['sensor_reading']}")
            
            # Progress checking loop structure
            self.current_target_idx += 1
            if self.current_target_idx < len(self.route):
                self.state = "NAVIGATING"
            else:
                self.state = "REPORT"
                
        elif self.state == "REPORT":
            self.report_mission_complete()
            self.state = "FINISHED"

    def report_mission_complete(self):
        """Transmits completion signal data parameters to JAXA's ground management framework portal."""
        print("\n================ MISSION COMPLETED LOG REPORT ================")
        print(f"Total Evaluated Checkpoints: {len(self.logged_findings)} / {len(self.checkpoints)}")
        print(f"Final Trajectory Path Length: {self.total_path_length:.2f} meters")
        print("\n--- Telemetry Logs Received ---")
        for log in self.logged_findings:
            print(f"CP {log['cp_id']} [{log['ar_tag']}] -> Sensors: {log['sensor_reading']}")
        print("===============================================================")

    def run_full_simulation(self):
        """Runs through the entire autonomous trace lifecycle automatically."""
        start_time = time.time()
        while self.state != "FINISHED":
            self.step_state_machine()
            time.sleep(0.1)  # Minimal delay for readability of simulation logs
        self.mission_time = round(time.time() - start_time, 2)
        print(f"\nExecution loop complete. Total elapsed runtime simulator log: {self.mission_time}s")


if __name__ == "__main__":
    mission = IntBall2MissionControl()
    mission.run_full_simulation()
