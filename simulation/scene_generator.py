"""
Scene Generator

Creates procedural indoor environments for testing.
Generates rooms with walls, doors, furniture, and obstacles.
"""

import numpy as np
import pybullet as p
from typing import List, Tuple


class SceneGenerator:
    """
    Procedural scene generation for wheelchair navigation testing.
    
    Creates realistic indoor environments with:
    - Walls and rooms
    - Doors and doorways
    - Furniture (chairs, tables, sofas)
    - Dynamic obstacles (people)
    """
    
    def __init__(self):
        self.objects = []  # Track created objects for cleanup
        
    def create_simple_room(self, size: Tuple[float, float] = (10, 10)) -> List[int]:
        """
        Create a simple rectangular room with walls.
        
        Args:
            size: (width, depth) of room in meters
            
        Returns:
            List of PyBullet object IDs
        """
        width, depth = size
        wall_height = 2.5
        wall_thickness = 0.2
        
        created_objects = []
        
        # Define walls: [position, dimensions]
        walls = [
            # North wall
            ([width/2, 0, wall_height/2], [width/2, wall_thickness/2, wall_height/2]),
            # South wall
            ([width/2, depth, wall_height/2], [width/2, wall_thickness/2, wall_height/2]),
            # East wall
            ([0, depth/2, wall_height/2], [wall_thickness/2, depth/2, wall_height/2]),
            # West wall (with door opening)
            ([width, depth/2, wall_height/2], [wall_thickness/2, depth/2, wall_height/2]),
        ]
        
        for pos, half_extents in walls:
            wall_id = self._create_box(pos, half_extents, color=[0.8, 0.8, 0.8, 1.0])
            created_objects.append(wall_id)
        
        self.objects.extend(created_objects)
        return created_objects
    
    def create_room_with_door(self, size: Tuple[float, float] = (10, 10),
                             door_position: str = "north") -> List[int]:
        """
        Create room with a door opening.
        
        Args:
            size: (width, depth) of room
            door_position: "north", "south", "east", or "west"
            
        Returns:
            List of object IDs
        """
        width, depth = size
        wall_height = 2.5
        wall_thickness = 0.2
        door_width = 1.0
        
        created_objects = []
        
        # Create walls with door opening
        if door_position == "north":
            # North wall with door in center
            # Left segment
            pos = [width/4, 0, wall_height/2]
            dims = [width/4 - door_width/2, wall_thickness/2, wall_height/2]
            created_objects.append(self._create_box(pos, dims, [0.8, 0.8, 0.8, 1.0]))
            
            # Right segment
            pos = [3*width/4, 0, wall_height/2]
            dims = [width/4 - door_width/2, wall_thickness/2, wall_height/2]
            created_objects.append(self._create_box(pos, dims, [0.8, 0.8, 0.8, 1.0]))
            
            # Door frame (visual only)
            door_pos = [width/2, 0, wall_height/2]
            created_objects.append(
                self._create_box(door_pos, [door_width/2, 0.05, wall_height/2], 
                               [0.6, 0.3, 0.1, 1.0], collision=False)
            )
        
        # South wall
        pos = [width/2, depth, wall_height/2]
        dims = [width/2, wall_thickness/2, wall_height/2]
        created_objects.append(self._create_box(pos, dims, [0.8, 0.8, 0.8, 1.0]))
        
        # East wall
        pos = [0, depth/2, wall_height/2]
        dims = [wall_thickness/2, depth/2, wall_height/2]
        created_objects.append(self._create_box(pos, dims, [0.8, 0.8, 0.8, 1.0]))
        
        # West wall
        pos = [width, depth/2, wall_height/2]
        dims = [wall_thickness/2, depth/2, wall_height/2]
        created_objects.append(self._create_box(pos, dims, [0.8, 0.8, 0.8, 1.0]))
        
        self.objects.extend(created_objects)
        return created_objects
    
    def add_furniture(self, position: Tuple[float, float, float],
                     furniture_type: str = "chair") -> int:
        """
        Add furniture object to scene.
        
        Args:
            position: (x, y, z) position
            furniture_type: "chair", "table", "sofa", "bed"
            
        Returns:
            Object ID
        """
        if furniture_type == "chair":
            # Simple chair (box on box)
            seat_id = self._create_box(
                [position[0], position[1], 0.25],
                [0.25, 0.25, 0.05],
                [0.6, 0.4, 0.2, 1.0]
            )
            return seat_id
            
        elif furniture_type == "table":
            # Simple table
            table_id = self._create_box(
                position,
                [0.6, 0.4, 0.4],
                [0.7, 0.5, 0.3, 1.0]
            )
            return table_id
            
        elif furniture_type == "sofa":
            # Simple sofa
            sofa_id = self._create_box(
                position,
                [0.9, 0.4, 0.35],
                [0.4, 0.5, 0.6, 1.0]
            )
            return sofa_id
        
        else:
            raise ValueError(f"Unknown furniture type: {furniture_type}")
    
    def add_obstacle(self, position: Tuple[float, float, float],
                    obstacle_type: str = "cylinder") -> int:
        """
        Add obstacle to scene.
        
        Args:
            position: (x, y, z) position
            obstacle_type: "cylinder", "box", "person"
            
        Returns:
            Object ID
        """
        if obstacle_type == "cylinder":
            # Cylindrical obstacle (like a pillar)
            col_shape = p.createCollisionShape(
                p.GEOM_CYLINDER,
                radius=0.2,
                height=1.5
            )
            vis_shape = p.createVisualShape(
                p.GEOM_CYLINDER,
                radius=0.2,
                length=1.5,
                rgbaColor=[0.5, 0.5, 0.5, 1.0]
            )
            
            obj_id = p.createMultiBody(
                baseMass=50.0,
                baseCollisionShapeIndex=col_shape,
                baseVisualShapeIndex=vis_shape,
                basePosition=position
            )
            
            self.objects.append(obj_id)
            return obj_id
            
        elif obstacle_type == "person":
            # Simple person representation (cylinder)
            col_shape = p.createCollisionShape(
                p.GEOM_CYLINDER,
                radius=0.25,
                height=1.7
            )
            vis_shape = p.createVisualShape(
                p.GEOM_CYLINDER,
                radius=0.25,
                length=1.7,
                rgbaColor=[0.9, 0.7, 0.5, 1.0]  # Skin-ish color
            )
            
            obj_id = p.createMultiBody(
                baseMass=70.0,
                baseCollisionShapeIndex=col_shape,
                baseVisualShapeIndex=vis_shape,
                basePosition=position
            )
            
            self.objects.append(obj_id)
            return obj_id
        
        else:
            # Default box obstacle
            return self._create_box(
                position,
                [0.3, 0.3, 0.5],
                [0.7, 0.7, 0.7, 1.0]
            )
    
    def create_test_scenario(self, scenario: str = "simple") -> dict:
        """
        Create predefined test scenarios.
        
        Args:
            scenario: "simple", "furniture", "crowded", "narrow"
            
        Returns:
            Dictionary with object IDs and metadata
        """
        scenario_objects = {
            'walls': [],
            'furniture': [],
            'obstacles': [],
            'target': None
        }
        
        if scenario == "simple":
            # Simple room with door
            scenario_objects['walls'] = self.create_room_with_door((10, 10))
            
            # Add target (door)
            scenario_objects['target'] = {
                'type': 'door',
                'position': [5.0, 0.0, 1.0],
                'name': 'door'
            }
            
        elif scenario == "furniture":
            # Large room with furniture and wide spaces
            scenario_objects['walls'] = self.create_room_with_door((30, 30))
            
            # Add furniture with large gaps between them (at least 3-4 meters)
            chair1 = self.add_furniture([5, 5, 0.25], "chair")
            chair2 = self.add_furniture([25, 5, 0.25], "chair")
            table = self.add_furniture([15, 15, 0.4], "table")
            sofa = self.add_furniture([5, 25, 0.35], "sofa")
            
            scenario_objects['furniture'] = [chair1, chair2, table, sofa]
            
            # Target: navigate to sofa
            scenario_objects['target'] = {
                'type': 'sofa',
                'position': [5, 25, 0.35],
                'name': 'sofa'
            }
            
        elif scenario == "crowded":
            # Crowded room with people
            scenario_objects['walls'] = self.create_room_with_door((12, 12))
            
            # Add people obstacles
            person1 = self.add_obstacle([4, 4, 0.85], "person")
            person2 = self.add_obstacle([7, 5, 0.85], "person")
            person3 = self.add_obstacle([5, 8, 0.85], "person")
            
            scenario_objects['obstacles'] = [person1, person2, person3]
            
            # Target: navigate to door
            scenario_objects['target'] = {
                'type': 'door',
                'position': [6.0, 0.0, 1.0],
                'name': 'door'
            }
            
        elif scenario == "narrow":
            # Narrow corridor
            # Create long narrow room
            scenario_objects['walls'] = self.create_simple_room((3, 15))
            
            # Add obstacles in corridor
            obs1 = self.add_obstacle([1.5, 5, 0.75], "cylinder")
            obs2 = self.add_obstacle([1.5, 10, 0.75], "cylinder")
            
            scenario_objects['obstacles'] = [obs1, obs2]
            
            # Target: end of corridor
            scenario_objects['target'] = {
                'type': 'goal',
                'position': [1.5, 14, 0.0],
                'name': 'corridor_end'
            }
        
        return scenario_objects
    
    def _create_box(self, position: List[float], half_extents: List[float],
                   color: List[float], collision: bool = True) -> int:
        """
        Helper to create a box object.
        
        Args:
            position: [x, y, z]
            half_extents: [half_width, half_depth, half_height]
            color: RGBA [r, g, b, a]
            collision: Enable collision
            
        Returns:
            Object ID
        """
        if collision:
            col_shape = p.createCollisionShape(
                p.GEOM_BOX,
                halfExtents=half_extents
            )
        else:
            col_shape = -1
        
        vis_shape = p.createVisualShape(
            p.GEOM_BOX,
            halfExtents=half_extents,
            rgbaColor=color
        )
        
        obj_id = p.createMultiBody(
            baseMass=0.0 if not collision else 100.0,
            baseCollisionShapeIndex=col_shape,
            baseVisualShapeIndex=vis_shape,
            basePosition=position
        )
        
        self.objects.append(obj_id)
        return obj_id
    
    def clear_scene(self):
        """Remove all generated objects."""
        for obj_id in self.objects:
            try:
                p.removeBody(obj_id)
            except:
                pass
        self.objects = []
