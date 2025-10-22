"""
Navigator - Path Planning and Goal Management

Responsibilities:
- Maintain occupancy map from sensor data
- Plan paths to goals using A*
- Trigger replanning when needed
- Monitor path validity
- NO CONTROL - only planning
"""

import numpy as np
from typing import Dict, List, Optional, Tuple
import sys
from pathlib import Path

# Add parent to path for imports
sys.path.insert(0, str(Path(__file__).parent.parent))

from reasoning.world_model import WorldModel


class Navigator:
    """
    Path planning and goal management.
    
    Responsibilities:
    - Maintain occupancy map from sensor data
    - Plan paths to goals
    - Replan when obstacles detected
    - Monitor navigation progress
    
    Does NOT:
    - Compute wheel speeds (use MotionController)
    - Make behavior decisions (use BehaviorController)
    """
    
    def __init__(self, world_model: Optional[WorldModel] = None, config: Optional[Dict] = None):
        """
        Initialize navigator.
        
        Args:
            world_model: WorldModel instance (creates new if None)
            config: Configuration dictionary
        """
        # Configuration
        default_config = {
            'map_resolution': 0.1,      # Grid resolution (meters)
            'map_size': 50.0,           # Map size (meters)
            'replan_threshold': 2.0,    # Replan if path blocked within this distance
            'update_map_interval': 5,   # Update map every N frames
        }
        
        if config is not None:
            default_config.update(config)
        
        self.config = default_config
        
        # World model and planner
        if world_model is None:
            self.world_model = WorldModel(
                resolution=default_config['map_resolution'],
                size=default_config['map_size']
            )
        else:
            self.world_model = world_model
        
        # Navigation state
        self.current_goal = None
        self.current_path = None
        self.path_valid = False
        self.frame_count = 0
        # Replan cooldown (seconds)
        self._last_replan_time = 0.0
        self._replan_cooldown = 0.5
        
        # Statistics
        self.stats = {
            'plans_computed': 0,
            'replans': 0,
            'goals_set': 0,
            'map_updates': 0
        }
        
        print("[Navigator] Initialized")
    
    def set_goal(self, goal_position: np.ndarray) -> bool:
        """
        Set navigation goal and plan initial path.
        
        Args:
            goal_position: [x, y] goal position in meters
            
        Returns:
            True if path found, False otherwise
        """
        self.current_goal = goal_position
        self.stats['goals_set'] += 1
        
        print(f"[Navigator] New goal set: {goal_position}")
        
        return True  # Goal set, path will be planned on first update
    
    def update(self,
               scene_analysis: Dict,
               wheelchair_state: Dict) -> Optional[List[np.ndarray]]:
        """
        Update navigation system with new sensor data.
        
        Args:
            scene_analysis: Output from SceneUnderstanding.analyze_scene()
            wheelchair_state: Current wheelchair state
            
        Returns:
            Updated path waypoints or None if no goal set
        """
        self.frame_count += 1
        
        # Extract state
        position = wheelchair_state['position'][:2]
        heading = wheelchair_state['heading']
        
        # Update occupancy map periodically (or on first frame)
        if self.frame_count == 1 or self.frame_count % self.config['update_map_interval'] == 0:
            self._update_map(scene_analysis, position, heading)
        
        # If no goal, return None
        if self.current_goal is None:
            return None
        
        # Check if goal reached
        distance_to_goal = np.linalg.norm(position - self.current_goal)
        if distance_to_goal < 0.8:
            print(f"[Navigator] ✓ Goal reached! Distance: {distance_to_goal:.2f}m")
            self.current_goal = None
            self.current_path = None
            return None
        
        # Plan path if needed
        if self.current_path is None:
            self.current_path = self._plan_path(position, self.current_goal)
            if self.current_path is None:
                print("[Navigator] ⚠️  No path found to goal")
                return None
        
        # Check if replan needed
        if self._should_replan(scene_analysis, position):
            print("[Navigator] Replanning due to obstacles...")
            self.current_path = self._plan_path(position, self.current_goal)
            self.stats['replans'] += 1
        
        return self.current_path
    
    def _update_map(self, scene_analysis: Dict, position: np.ndarray, heading: float):
        """
        Update occupancy map with new sensor data.
        
        Args:
            scene_analysis: Scene analysis from perception
            position: Current position [x, y]
            heading: Current heading (radians)
        """
        depth = scene_analysis['raw_depth']
        segmentation = scene_analysis['segmentation']
        
        # Update world model
        self.world_model.update(
            depth_image=depth,
            segmentation=segmentation,
            wheelchair_pos=position,
            wheelchair_heading=heading
        )
        
        self.stats['map_updates'] += 1
    
    def _plan_path(self, start: np.ndarray, goal: np.ndarray) -> Optional[List[np.ndarray]]:
        """
        Plan path from start to goal using A*.
        
        Args:
            start: Start position [x, y]
            goal: Goal position [x, y]
            
        Returns:
            List of waypoints or None if no path found
        """
        print(f"[Navigator] Planning path from {start} to {goal}")
        
        path = self.world_model.plan_path(start, goal)
        
        if path is not None:
            self.stats['plans_computed'] += 1
            print(f"[Navigator] ✓ Path found with {len(path)} waypoints")
            self.path_valid = True
        else:
            print("[Navigator] ✗ No path found")
            self.path_valid = False
        
        return path
    
    def _should_replan(self, scene_analysis: Dict, position: np.ndarray) -> bool:
        """
        Check if replanning is needed.
        
        Args:
            scene_analysis: Scene analysis from perception
            position: Current position
            
        Returns:
            True if replanning needed
        """
        if self.current_path is None:
            return True
        
        # Check if immediate path is blocked
        safety_level = scene_analysis['safety']['level']
        min_distance = scene_analysis['safety']['min_distance']
        
        # Avoid replanning immediately on spurious zero distances; require reasonable min_distance
        if safety_level == "DANGER" and min_distance < self.config['replan_threshold'] and min_distance > 0.02:
            # Respect cooldown to prevent thrashing
            import time
            if time.time() - self._last_replan_time > self._replan_cooldown:
                self._last_replan_time = time.time()
                return True
        
        # Check if significantly off path (simplified check)
        if len(self.current_path) > 0:
            next_waypoint = self.current_path[0]
            distance_to_waypoint = np.linalg.norm(position - next_waypoint)
            
            # If waypoint is unreasonably far, replan
            if distance_to_waypoint > 5.0:
                return True
        
        return False
    
    def clear_goal(self):
        """Clear current goal and path."""
        self.current_goal = None
        self.current_path = None
        self.path_valid = False
        print("[Navigator] Goal cleared")
    
    def reset(self):
        """Reset navigator state."""
        self.current_goal = None
        self.current_path = None
        self.path_valid = False
        self.frame_count = 0
        self.world_model.clear()
        print("[Navigator] Reset complete")
    
    def get_status(self) -> Dict:
        """Get navigator status."""
        return {
            'has_goal': self.current_goal is not None,
            'has_path': self.current_path is not None,
            'path_valid': self.path_valid,
            'path_length': len(self.current_path) if self.current_path else 0,
            'stats': self.stats.copy()
        }
    
    def get_occupancy_map(self) -> np.ndarray:
        """Get current occupancy grid."""
        return self.world_model.get_grid()
