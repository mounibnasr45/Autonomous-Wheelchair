"""
Goal Resolver - Semantic Goal to World Coordinates

Converts semantic goals ("door", "chair") to world coordinates
using scene analysis and coordinate transforms.
"""

import numpy as np
from typing import Optional, Dict, Union, Tuple


class GoalResolver:
    """
    Resolves semantic goals to world coordinates.
    
    Responsibilities:
    - Find objects in scene analysis
    - Convert object position to world frame
    - Compute safe approach positions
    - Handle multiple object instances
    """
    
    def __init__(self, config: Optional[Dict] = None):
        """
        Initialize goal resolver.
        
        Args:
            config: Configuration dictionary
        """
        default_config = {
            'approach_distance': 0.5,     # Stop this far from object (meters)
            'camera_offset_x': 0.3,       # Camera forward offset from wheelchair center
            'camera_offset_y': 0.0,       # Camera lateral offset
            'min_detection_confidence': 0.5,  # Minimum confidence for object
            'prefer_closest': True,       # Prefer closest object if multiple found
        }
        
        if config:
            default_config.update(config)
        
        self.config = default_config
        print("[GoalResolver] Initialized")
    
    def resolve(self, 
                goal: Union[str, np.ndarray, Tuple[float, float]],
                scene_analysis: Dict,
                wheelchair_pose: np.ndarray) -> Optional[np.ndarray]:
        """
        Resolve any goal type to world coordinates.
        
        Args:
            goal: Semantic string ("door") or coordinates [x, y]
            scene_analysis: Output from SceneUnderstanding.analyze_scene()
            wheelchair_pose: [x, y, heading] current wheelchair pose
            
        Returns:
            [x, y] goal position in world coordinates or None if not found
        """
        # Already coordinate goal
        if isinstance(goal, (tuple, list, np.ndarray)):
            return np.array(goal[:2])
        
        # Semantic goal - resolve to coordinates
        if isinstance(goal, str):
            return self.semantic_to_world(goal, scene_analysis, wheelchair_pose)
        
        return None
    
    def semantic_to_world(self,
                         object_name: str,
                         scene_analysis: Dict,
                         wheelchair_pose: np.ndarray) -> Optional[np.ndarray]:
        """
        Convert semantic goal to world coordinates.
        
        Args:
            object_name: Name of object to navigate to ("door", "chair", etc.)
            scene_analysis: Scene analysis with detected objects
            wheelchair_pose: [x, y, heading] wheelchair pose
            
        Returns:
            [x, y] goal position or None if object not found
        """
        objects = scene_analysis.get('objects', [])
        
        if not objects:
            print(f"[GoalResolver] No objects detected in scene")
            return None
        
        # Find matching objects
        matching_objects = []
        for obj in objects:
            obj_name = obj.get('name', '').lower()
            if object_name.lower() in obj_name or obj_name in object_name.lower():
                matching_objects.append(obj)
        
        if not matching_objects:
            print(f"[GoalResolver] Object '{object_name}' not found in scene")
            print(f"[GoalResolver] Available objects: {[o['name'] for o in objects]}")
            return None
        
        # Select target object
        if self.config['prefer_closest']:
            # Pick closest object
            target_obj = min(matching_objects, key=lambda o: o.get('distance', float('inf')))
        else:
            # Pick first match
            target_obj = matching_objects[0]
        
        print(f"[GoalResolver] Found '{target_obj['name']}' at {target_obj.get('distance', 0):.2f}m")
        
        # Convert to world coordinates
        goal_world = self._object_to_world_coordinates(target_obj, wheelchair_pose)
        
        if goal_world is not None:
            print(f"[GoalResolver] ✓ Goal resolved to world position: ({goal_world[0]:.2f}, {goal_world[1]:.2f})")
        
        return goal_world
    
    def _object_to_world_coordinates(self,
                                    obj: Dict,
                                    wheelchair_pose: np.ndarray) -> Optional[np.ndarray]:
        """
        Convert object from camera frame to world coordinates.
        
        Args:
            obj: Object dict with 'distance', 'horizontal_angle'
            wheelchair_pose: [x, y, heading]
            
        Returns:
            [x, y] goal position in world frame
        """
        # Extract object position in camera frame
        distance = obj.get('distance', None)
        h_angle_deg = obj.get('horizontal_angle', 0.0)
        
        if distance is None or distance <= 0:
            print(f"[GoalResolver] Invalid object distance: {distance}")
            return None
        
        h_angle_rad = np.deg2rad(h_angle_deg)
        
        # Object position in camera frame (camera forward is +x, right is +y)
        obj_camera_x = distance * np.cos(h_angle_rad)
        obj_camera_y = distance * np.sin(h_angle_rad)
        
        # Extract wheelchair state
        wheelchair_x = wheelchair_pose[0]
        wheelchair_y = wheelchair_pose[1]
        wheelchair_heading = wheelchair_pose[2]
        
        # Rotation matrix for wheelchair heading
        cos_h = np.cos(wheelchair_heading)
        sin_h = np.sin(wheelchair_heading)
        
        # Camera offset from wheelchair center (in robot frame)
        camera_offset_robot = np.array([
            self.config['camera_offset_x'],
            self.config['camera_offset_y']
        ])
        
        # Camera position in world frame
        camera_world_x = wheelchair_x + cos_h * camera_offset_robot[0] - sin_h * camera_offset_robot[1]
        camera_world_y = wheelchair_y + sin_h * camera_offset_robot[0] + cos_h * camera_offset_robot[1]
        
        # Object position in world frame
        obj_world_x = camera_world_x + cos_h * obj_camera_x - sin_h * obj_camera_y
        obj_world_y = camera_world_y + sin_h * obj_camera_x + cos_h * obj_camera_y
        
        obj_world = np.array([obj_world_x, obj_world_y])
        
        # Compute approach position (stop before object)
        approach_pos = self._compute_approach_position(
            obj_world,
            wheelchair_pose[:2],
            self.config['approach_distance']
        )
        
        return approach_pos
    
    def _compute_approach_position(self,
                                  object_pos: np.ndarray,
                                  wheelchair_pos: np.ndarray,
                                  approach_distance: float) -> np.ndarray:
        """
        Compute safe approach position before object.
        
        Args:
            object_pos: [x, y] object position
            wheelchair_pos: [x, y] current wheelchair position
            approach_distance: Distance to stop before object
            
        Returns:
            [x, y] approach position
        """
        # Direction from wheelchair to object
        direction = object_pos - wheelchair_pos
        distance = np.linalg.norm(direction)
        
        if distance < approach_distance:
            # Already close enough, return current wheelchair position
            return wheelchair_pos.copy()
        
        # Unit direction vector
        direction_unit = direction / distance
        
        # Approach position: object position minus approach distance along direction
        approach_pos = object_pos - direction_unit * approach_distance
        
        return approach_pos
    
    def list_available_objects(self, scene_analysis: Dict) -> list:
        """
        Get list of available objects in scene.
        
        Args:
            scene_analysis: Scene analysis dict
            
        Returns:
            List of object names
        """
        objects = scene_analysis.get('objects', [])
        return [obj.get('name', 'unknown') for obj in objects]
