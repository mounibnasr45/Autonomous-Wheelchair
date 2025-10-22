"""
World Model - Occupancy Grid Mapping

Maintains a 2D occupancy grid representing free/occupied space.
Supports path planning and spatial reasoning.
"""

import numpy as np
from typing import Tuple, List, Optional, Dict
import heapq


class OccupancyGrid:
    """
    2D occupancy grid for spatial mapping.
    
    Each cell stores probability of occupancy:
    - 0.0 = definitely free
    - 0.5 = unknown
    - 1.0 = definitely occupied
    """
    
    def __init__(self, resolution: float = 0.1, size: float = 50.0):
        """
        Initialize occupancy grid.
        
        Args:
            resolution: Cell size in meters (default: 10cm)
            size: Total size in meters (default: 50m x 50m)
        """
        self.resolution = resolution
        self.size = size
        self.grid_size = int(size / resolution)
        
        # Initialize grid (unknown = 0.5)
        self.grid = np.ones((self.grid_size, self.grid_size), dtype=np.float32) * 0.5
        
        # Grid origin is at center
        self.origin = np.array([self.grid_size // 2, self.grid_size // 2])
        
        print(f"[OccupancyGrid] Created {self.grid_size}×{self.grid_size} grid")
        print(f"  Resolution: {resolution}m, Total size: {size}m × {size}m")
    
    def world_to_grid(self, world_pos: np.ndarray) -> np.ndarray:
        """
        Convert world coordinates to grid indices.
        
        Args:
            world_pos: (x, y) in meters
            
        Returns:
            (i, j) grid indices
        """
        grid_pos = (world_pos / self.resolution + self.origin).astype(np.int32)
        return grid_pos
    
    def grid_to_world(self, grid_pos: np.ndarray) -> np.ndarray:
        """
        Convert grid indices to world coordinates.
        
        Args:
            grid_pos: (i, j) grid indices
            
        Returns:
            (x, y) in meters
        """
        world_pos = (grid_pos - self.origin) * self.resolution
        return world_pos
    
    def is_valid(self, grid_pos: np.ndarray) -> bool:
        """Check if grid position is within bounds."""
        i, j = grid_pos
        return 0 <= i < self.grid_size and 0 <= j < self.grid_size
    
    def set_free(self, grid_pos: np.ndarray, confidence: float = 0.2):
        """Mark cell as free space."""
        if self.is_valid(grid_pos):
            i, j = grid_pos
            self.grid[i, j] = min(self.grid[i, j], confidence)
    
    def set_occupied(self, grid_pos: np.ndarray, confidence: float = 0.9):
        """Mark cell as occupied."""
        if self.is_valid(grid_pos):
            i, j = grid_pos
            self.grid[i, j] = max(self.grid[i, j], confidence)
    
    def get_occupancy(self, grid_pos: np.ndarray) -> float:
        """Get occupancy value at grid position."""
        if self.is_valid(grid_pos):
            i, j = grid_pos
            return self.grid[i, j]
        return 1.0  # Out of bounds = occupied
    
    def is_free(self, grid_pos: np.ndarray, threshold: float = 0.3) -> bool:
        """Check if cell is free (low occupancy)."""
        occupancy = self.get_occupancy(grid_pos)
        return occupancy < threshold or occupancy == 0.5  # Unknown is free
    
    def is_occupied(self, grid_pos: np.ndarray, threshold: float = 0.7) -> bool:
        """Check if cell is occupied (high occupancy)."""
        return self.get_occupancy(grid_pos) > threshold
    
    def update_from_depth(self, 
                         depth_image: np.ndarray,
                         segmentation: np.ndarray,
                         wheelchair_pos: np.ndarray,
                         wheelchair_heading: float,
                         camera_fov: float = 69.0,
                         navigable_classes: List[int] = [3]):
        """
        Update occupancy grid from RGB-D observation.
        
        Args:
            depth_image: (H, W) depth map in meters
            segmentation: (H, W) semantic segmentation
            wheelchair_pos: (x, y) wheelchair position in meters
            wheelchair_heading: Heading angle in radians
            camera_fov: Camera field of view in degrees
            navigable_classes: List of navigable class IDs
        """
        H, W = depth_image.shape
        fov_rad = np.deg2rad(camera_fov)
        
        # Sample every 4th pixel for speed
        for v in range(0, H, 4):
            for u in range(0, W, 4):
                d = depth_image[v, u]
                
                # Skip invalid depths
                if d < 0.3 or d > 8.0:
                    continue
                
                # Compute angle relative to camera center
                angle_offset = (u - W/2) / (W/2) * (fov_rad / 2)
                world_angle = wheelchair_heading + angle_offset
                
                # Project to world coordinates
                world_x = wheelchair_pos[0] + d * np.cos(world_angle)
                world_y = wheelchair_pos[1] + d * np.sin(world_angle)
                
                # Convert to grid coordinates
                grid_pos = self.world_to_grid(np.array([world_x, world_y]))
                
                # Update occupancy based on segmentation
                class_id = segmentation[v, u]
                if class_id in navigable_classes:
                    self.set_free(grid_pos, confidence=0.2)
                else:
                    self.set_occupied(grid_pos, confidence=0.8)
    
    def get_local_map(self, center_pos: np.ndarray, 
                     radius: float = 10.0) -> np.ndarray:
        """
        Extract local map around a position.
        
        Args:
            center_pos: (x, y) world position
            radius: Radius in meters
            
        Returns:
            Local grid patch
        """
        grid_center = self.world_to_grid(center_pos)
        grid_radius = int(radius / self.resolution)
        
        i_min = max(0, grid_center[0] - grid_radius)
        i_max = min(self.grid_size, grid_center[0] + grid_radius)
        j_min = max(0, grid_center[1] - grid_radius)
        j_max = min(self.grid_size, grid_center[1] + grid_radius)
        
        return self.grid[i_min:i_max, j_min:j_max].copy()
    
    def clear(self):
        """Reset grid to unknown."""
        self.grid.fill(0.5)


class AStarPlanner:
    """
    A* path planning algorithm for occupancy grid.
    """
    
    def __init__(self, occupancy_grid: OccupancyGrid):
        """
        Initialize A* planner.
        
        Args:
            occupancy_grid: OccupancyGrid instance
        """
        self.grid = occupancy_grid
    
    def heuristic(self, pos: Tuple[int, int], goal: Tuple[int, int]) -> float:
        """Euclidean distance heuristic."""
        return np.sqrt((pos[0] - goal[0])**2 + (pos[1] - goal[1])**2)
    
    def get_neighbors(self, pos: Tuple[int, int]) -> List[Tuple[int, int]]:
        """Get valid neighbors (8-connected)."""
        neighbors = []
        for di in [-1, 0, 1]:
            for dj in [-1, 0, 1]:
                if di == 0 and dj == 0:
                    continue
                
                neighbor = (pos[0] + di, pos[1] + dj)
                
                # Check if valid and free
                neighbor_array = np.array(neighbor)
                if self.grid.is_valid(neighbor_array) and self.grid.is_free(neighbor_array):
                    neighbors.append(neighbor)
        
        return neighbors
    
    def plan(self, start_world: np.ndarray, goal_world: np.ndarray) -> Optional[List[np.ndarray]]:
        """
        Plan path from start to goal.
        
        Args:
            start_world: (x, y) start position in meters
            goal_world: (x, y) goal position in meters
            
        Returns:
            List of waypoints [(x1,y1), (x2,y2), ...] or None if no path
        """
        # Convert to grid coordinates
        start_grid = tuple(self.grid.world_to_grid(start_world))
        goal_grid = tuple(self.grid.world_to_grid(goal_world))
        
        # Check if start and goal are valid
        if not self.grid.is_valid(np.array(start_grid)):
            print("[A*] Start position out of bounds")
            return None
        
        if not self.grid.is_valid(np.array(goal_grid)):
            print("[A*] Goal position out of bounds")
            return None
        
        if self.grid.is_occupied(np.array(goal_grid)):
            print("[A*] Goal position is occupied")
            return None
        
        # A* algorithm
        open_set = []
        heapq.heappush(open_set, (0, start_grid))
        
        came_from = {}
        g_score = {start_grid: 0}
        f_score = {start_grid: self.heuristic(start_grid, goal_grid)}
        
        closed_set = set()
        
        while open_set:
            _, current = heapq.heappop(open_set)
            
            # Goal reached
            if current == goal_grid:
                return self._reconstruct_path(came_from, current)
            
            if current in closed_set:
                continue
            
            closed_set.add(current)
            
            # Explore neighbors
            for neighbor in self.get_neighbors(current):
                if neighbor in closed_set:
                    continue
                
                # Cost to move (diagonal = sqrt(2), straight = 1)
                dx = abs(neighbor[0] - current[0])
                dy = abs(neighbor[1] - current[1])
                move_cost = np.sqrt(dx**2 + dy**2)
                
                tentative_g = g_score[current] + move_cost
                
                if neighbor not in g_score or tentative_g < g_score[neighbor]:
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g
                    f_score[neighbor] = tentative_g + self.heuristic(neighbor, goal_grid)
                    heapq.heappush(open_set, (f_score[neighbor], neighbor))
        
        print("[A*] No path found")
        return None
    
    def _reconstruct_path(self, came_from: Dict, current: Tuple[int, int]) -> List[np.ndarray]:
        """Reconstruct path from goal to start."""
        path = [current]
        
        while current in came_from:
            current = came_from[current]
            path.append(current)
        
        path.reverse()
        
        # Convert to world coordinates and downsample
        world_path = []
        for i in range(0, len(path), 5):  # Every 5th waypoint
            grid_pos = np.array(path[i])
            world_pos = self.grid.grid_to_world(grid_pos)
            world_path.append(world_pos)
        
        # Always include final waypoint
        if len(path) > 0:
            final_grid = np.array(path[-1])
            final_world = self.grid.grid_to_world(final_grid)
            if len(world_path) == 0 or not np.allclose(world_path[-1], final_world):
                world_path.append(final_world)
        
        return world_path


class WorldModel:
    """
    Complete world model combining occupancy grid and path planning.
    """
    
    def __init__(self, resolution: float = 0.1, size: float = 50.0):
        """
        Initialize world model.
        
        Args:
            resolution: Grid resolution in meters
            size: Grid size in meters
        """
        self.occupancy_grid = OccupancyGrid(resolution, size)
        self.planner = AStarPlanner(self.occupancy_grid)
        
        print("[WorldModel] Initialized")
    
    def update(self, 
               depth_image: np.ndarray,
               segmentation: np.ndarray,
               wheelchair_pos: np.ndarray,
               wheelchair_heading: float):
        """Update world model with new observation."""
        self.occupancy_grid.update_from_depth(
            depth_image,
            segmentation,
            wheelchair_pos,
            wheelchair_heading
        )
    
    def plan_path(self, start: np.ndarray, goal: np.ndarray) -> Optional[List[np.ndarray]]:
        """Plan path from start to goal."""
        return self.planner.plan(start, goal)
    
    def get_grid(self) -> np.ndarray:
        """Get occupancy grid."""
        return self.occupancy_grid.grid
    
    def clear(self):
        """Clear world model."""
        self.occupancy_grid.clear()
