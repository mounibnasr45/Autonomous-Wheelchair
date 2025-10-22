"""
Hybrid A* Planner

Combines A* search with kinematic constraints for wheelchair navigation.
Generates smooth, drivable paths.
"""

import numpy as np
import heapq
from typing import List, Tuple, Optional
from dataclasses import dataclass, field
from scipy.interpolate import CubicSpline


@dataclass(order=True)
class Node:
    """Search node for Hybrid A*"""
    f: float  # Total cost (g + h)
    g: float = field(compare=False)  # Cost from start
    h: float = field(compare=False)  # Heuristic to goal
    x: float = field(compare=False)  # Position x
    y: float = field(compare=False)  # Position y
    theta: float = field(compare=False)  # Heading (radians)
    parent: Optional['Node'] = field(default=None, compare=False)
    steering: float = field(default=0.0, compare=False)  # Steering angle


class HybridAStarPlanner:
    """
    Hybrid A* path planner for wheelchair navigation
    
    Features:
    - Considers kinematic constraints (turning radius)
    - Smooth paths suitable for wheelchair
    - Efficient search with heuristics
    """
    
    def __init__(
        self,
        resolution: float = 0.5,  # Grid resolution (m)
        theta_resolution: float = np.pi / 8,  # Angle discretization
        wheelbase: float = 0.5,  # Wheelchair wheelbase (m)
        max_steering: float = np.pi / 4,  # Max steering angle (45°)
        step_size: float = 0.5,  # Forward step size (m)
        num_steer_samples: int = 5  # Number of steering samples
    ):
        """
        Initialize Hybrid A* planner
        
        Args:
            resolution: Spatial discretization (m)
            theta_resolution: Angular discretization (rad)
            wheelbase: Distance between wheels (m)
            max_steering: Maximum steering angle (rad)
            step_size: Forward motion step size (m)
            num_steer_samples: Number of steering angles to try
        """
        self.resolution = resolution
        self.theta_resolution = theta_resolution
        self.wheelbase = wheelbase
        self.max_steering = max_steering
        self.step_size = step_size
        self.num_steer_samples = num_steer_samples
        
        # Generate steering samples
        self.steering_samples = np.linspace(
            -max_steering,
            max_steering,
            num_steer_samples
        )
        
        print(f"[HybridA*] Initialized with {num_steer_samples} steering samples")
    
    def plan(
        self,
        start: np.ndarray,  # [x, y, theta]
        goal: np.ndarray,  # [x, y, theta] (theta optional)
        costmap: np.ndarray,  # (H, W) with 0=free, 1=occupied
        map_resolution: float,
        timeout: float = 5.0
    ) -> Optional[np.ndarray]:
        """
        Plan path from start to goal
        
        Args:
            start: [x, y, theta] start pose
            goal: [x, y] or [x, y, theta] goal pose
            costmap: Occupancy grid (0=free, 1=occupied)
            map_resolution: Costmap resolution (m/cell)
            timeout: Max planning time (seconds)
            
        Returns:
            Path as (N, 3) array of [x, y, theta] or None if no path
        """
        import time
        start_time = time.time()
        
        # Ensure start/goal have theta
        if len(start) == 2:
            start = np.array([start[0], start[1], 0.0])
        if len(goal) == 2:
            goal = np.array([goal[0], goal[1], 0.0])
        
        # Initialize search
        start_node = Node(
            f=self._heuristic(start, goal),
            g=0.0,
            h=self._heuristic(start, goal),
            x=start[0],
            y=start[1],
            theta=start[2]
        )
        
        open_set = [start_node]
        closed_set = set()
        
        iterations = 0
        max_iterations = 10000
        
        while open_set and iterations < max_iterations:
            iterations += 1
            
            # Check timeout
            if time.time() - start_time > timeout:
                print(f"[HybridA*] Timeout after {iterations} iterations")
                return None
            
            # Get node with lowest f
            current = heapq.heappop(open_set)
            
            # Check if reached goal
            dist_to_goal = np.sqrt(
                (current.x - goal[0])**2 + (current.y - goal[1])**2
            )
            if dist_to_goal < 0.5:  # Within 0.5m
                print(f"[HybridA*] Path found in {iterations} iterations")
                return self._reconstruct_path(current)
            
            # Mark as explored
            state_key = self._discretize_state(current.x, current.y, current.theta)
            if state_key in closed_set:
                continue
            closed_set.add(state_key)
            
            # Expand neighbors
            for steering in self.steering_samples:
                # Simulate motion
                new_x, new_y, new_theta = self._simulate_motion(
                    current.x, current.y, current.theta,
                    steering, self.step_size
                )
                
                # Check collision
                if self._is_collision(new_x, new_y, costmap, map_resolution):
                    continue
                
                # Check if already explored
                new_state_key = self._discretize_state(new_x, new_y, new_theta)
                if new_state_key in closed_set:
                    continue
                
                # Calculate costs
                move_cost = self.step_size
                steer_cost = abs(steering) * 0.5  # Penalize turning
                
                new_g = current.g + move_cost + steer_cost
                new_h = self._heuristic(np.array([new_x, new_y, new_theta]), goal)
                new_f = new_g + new_h
                
                # Create new node
                neighbor = Node(
                    f=new_f,
                    g=new_g,
                    h=new_h,
                    x=new_x,
                    y=new_y,
                    theta=new_theta,
                    parent=current,
                    steering=steering
                )
                
                heapq.heappush(open_set, neighbor)
        
        print(f"[HybridA*] No path found after {iterations} iterations")
        return None
    
    def _simulate_motion(
        self,
        x: float,
        y: float,
        theta: float,
        steering: float,
        distance: float
    ) -> Tuple[float, float, float]:
        """
        Simulate bicycle model motion
        
        Args:
            x, y, theta: Current pose
            steering: Steering angle (rad)
            distance: Forward distance to move (m)
            
        Returns:
            (new_x, new_y, new_theta)
        """
        if abs(steering) < 0.01:
            # Straight line
            new_x = x + distance * np.cos(theta)
            new_y = y + distance * np.sin(theta)
            new_theta = theta
        else:
            # Arc motion
            turning_radius = self.wheelbase / np.tan(steering)
            d_theta = distance / turning_radius
            
            new_x = x + turning_radius * (np.sin(theta + d_theta) - np.sin(theta))
            new_y = y - turning_radius * (np.cos(theta + d_theta) - np.cos(theta))
            new_theta = theta + d_theta
            
            # Normalize angle
            new_theta = np.arctan2(np.sin(new_theta), np.cos(new_theta))
        
        return new_x, new_y, new_theta
    
    def _is_collision(
        self,
        x: float,
        y: float,
        costmap: np.ndarray,
        resolution: float,
        safety_margin: float = 0.3
    ) -> bool:
        """
        Check if position collides with obstacles
        
        Args:
            x, y: World coordinates
            costmap: Occupancy grid
            resolution: Costmap resolution (m/cell)
            safety_margin: Extra clearance (m)
            
        Returns:
            True if collision
        """
        # Convert to grid coordinates
        grid_x = int(x / resolution)
        grid_y = int(y / resolution)
        
        # Check bounds
        if (grid_x < 0 or grid_x >= costmap.shape[0] or
            grid_y < 0 or grid_y >= costmap.shape[1]):
            return True
        
        # Check footprint (wheelchair is about 0.6m wide, 0.8m long)
        margin_cells = int(safety_margin / resolution)
        for dx in range(-margin_cells, margin_cells + 1):
            for dy in range(-margin_cells, margin_cells + 1):
                cx = grid_x + dx
                cy = grid_y + dy
                
                if (cx < 0 or cx >= costmap.shape[0] or
                    cy < 0 or cy >= costmap.shape[1]):
                    continue
                
                if costmap[cx, cy] > 0.5:  # Occupied
                    return True
        
        return False
    
    def _heuristic(self, state: np.ndarray, goal: np.ndarray) -> float:
        """
        Heuristic function (Euclidean distance + angle difference)
        
        Args:
            state: [x, y, theta]
            goal: [x, y, theta]
            
        Returns:
            Heuristic cost
        """
        # Euclidean distance
        dist = np.sqrt((state[0] - goal[0])**2 + (state[1] - goal[1])**2)
        
        # Angle difference (if goal has orientation)
        if len(goal) > 2 and len(state) > 2:
            angle_diff = abs(state[2] - goal[2])
            angle_diff = min(angle_diff, 2 * np.pi - angle_diff)
            return dist + angle_diff * 0.5
        
        return dist
    
    def _discretize_state(
        self,
        x: float,
        y: float,
        theta: float
    ) -> Tuple[int, int, int]:
        """Discretize continuous state for duplicate detection"""
        grid_x = int(x / self.resolution)
        grid_y = int(y / self.resolution)
        grid_theta = int(theta / self.theta_resolution)
        return (grid_x, grid_y, grid_theta)
    
    def _reconstruct_path(self, node: Node) -> np.ndarray:
        """
        Reconstruct path from goal node to start
        
        Args:
            node: Goal node
            
        Returns:
            Path as (N, 3) array of [x, y, theta]
        """
        path = []
        current = node
        
        while current is not None:
            path.append([current.x, current.y, current.theta])
            current = current.parent
        
        path.reverse()
        return np.array(path)


class CostmapGenerator:
    """
    Generates costmaps from various sources for planning
    """
    
    @staticmethod
    def from_occupancy(
        occupancy_grid: np.ndarray,
        inflation_radius: float = 0.5,
        resolution: float = 0.1
    ) -> np.ndarray:
        """
        Convert occupancy grid to costmap with inflation
        
        Args:
            occupancy_grid: (H, W) grid with 0=free, 1=occupied, 0.5=unknown
            inflation_radius: Inflate obstacles by this amount (m)
            resolution: Grid resolution (m/cell)
            
        Returns:
            Costmap with values 0-1
        """
        from scipy.ndimage import distance_transform_edt
        
        # Treat unknown as occupied for safety
        binary_grid = (occupancy_grid > 0.3).astype(float)
        
        # Distance transform
        free_dist = distance_transform_edt(1 - binary_grid) * resolution
        
        # Convert to cost (0 at obstacles, decreases with distance)
        inflation_cells = int(inflation_radius / resolution)
        costmap = np.exp(-free_dist / inflation_cells)
        
        # Clip to [0, 1]
        costmap = np.clip(costmap, 0.0, 1.0)
        
        return costmap
    
    @staticmethod
    def from_depth(
        depth_image: np.ndarray,
        camera_params: dict,
        current_pose: np.ndarray,
        map_size: Tuple[int, int],
        resolution: float
    ) -> np.ndarray:
        """
        Create local costmap from depth image
        
        Args:
            depth_image: (H, W) depth in meters
            camera_params: Camera intrinsics
            current_pose: [x, y, theta] current pose
            map_size: (height, width) of output costmap
            resolution: Costmap resolution (m/cell)
            
        Returns:
            Local costmap centered on robot
        """
        # TODO: Implement depth projection to costmap
        # For now, return empty costmap
        return np.zeros(map_size)


# Quick test
if __name__ == "__main__":
    print("Testing Hybrid A* Planner...")
    
    planner = HybridAStarPlanner()
    
    # Create simple costmap (empty with obstacle)
    costmap = np.zeros((100, 100))
    costmap[40:60, 45:55] = 1.0  # Obstacle
    
    # Plan path
    start = np.array([10.0, 10.0, 0.0])
    goal = np.array([80.0, 80.0, 0.0])
    
    print(f"Planning from {start[:2]} to {goal[:2]}...")
    path = planner.plan(start, goal, costmap, map_resolution=1.0, timeout=2.0)
    
    if path is not None:
        print(f"[OK] Path found with {len(path)} waypoints")
        print(f"     Start: {path[0]}")
        print(f"     End: {path[-1]}")
    else:
        print("[WARNING] No path found (expected for complex test)")
    
    print("\nTesting CostmapGenerator...")
    costmap2 = CostmapGenerator.from_occupancy(costmap, inflation_radius=2.0)
    print(f"[OK] Generated costmap with shape {costmap2.shape}")
