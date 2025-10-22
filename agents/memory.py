"""
Memory Systems for Agentic Navigation

Three types of memory:
1. Spatial Memory: Occupancy grid + topological map
2. Episodic Memory: Past experiences and failures
3. Semantic Graph: High-level scene understanding
"""

import numpy as np
import networkx as nx
from typing import Dict, List, Tuple, Optional
from collections import deque
from dataclasses import dataclass
import time


@dataclass
class Place:
    """A memorable location in the environment"""
    id: int
    position: np.ndarray  # [x, y]
    descriptor: np.ndarray  # Visual embedding
    visit_count: int = 0
    last_visited: float = 0.0
    connections: List[int] = None
    
    def __post_init__(self):
        if self.connections is None:
            self.connections = []


@dataclass
class Experience:
    """A past navigation experience"""
    timestamp: float
    state: Dict  # position, heading, etc.
    action: np.ndarray
    observation: Dict  # rgb, depth
    reward: float
    success: bool
    description: str


class SpatialMemory:
    """
    Maintains a persistent map of the environment
    
    Uses:
    - Occupancy grid for obstacle memory
    - Topological graph for place recognition
    """
    
    def __init__(
        self,
        map_size: Tuple[float, float] = (60.0, 60.0),
        resolution: float = 0.1,
        place_threshold: float = 2.0
    ):
        """
        Initialize spatial memory
        
        Args:
            map_size: (width, height) in meters
            resolution: Grid cell size in meters
            place_threshold: Min distance between places (m)
        """
        self.map_size = map_size
        self.resolution = resolution
        self.place_threshold = place_threshold
        
        # Occupancy grid: 0=free, 1=occupied, 0.5=unknown
        self.grid_shape = (
            int(map_size[0] / resolution),
            int(map_size[1] / resolution)
        )
        self.occupancy_grid = np.ones(self.grid_shape) * 0.5
        
        # Topological map (graph of places)
        self.places: List[Place] = []
        self.place_graph = nx.Graph()
        self.next_place_id = 0
        
        # Confidence map (how certain are we about each cell?)
        self.confidence_map = np.zeros(self.grid_shape)
        
        print(f"[SpatialMemory] Initialized {self.grid_shape} grid")
    
    def update_occupancy(
        self,
        position: np.ndarray,
        depth_scan: np.ndarray,
        angles: np.ndarray,
        max_range: float = 10.0
    ):
        """
        Update occupancy grid from depth scan
        
        Args:
            position: [x, y] current position
            depth_scan: (N,) depth readings
            angles: (N,) corresponding angles (radians)
            max_range: Maximum sensor range
        """
        pos_grid = self._world_to_grid(position)
        
        for depth, angle in zip(depth_scan, angles):
            if depth >= max_range or depth <= 0:
                continue
            
            # End point of ray
            end_x = position[0] + depth * np.cos(angle)
            end_y = position[1] + depth * np.sin(angle)
            end_grid = self._world_to_grid(np.array([end_x, end_y]))
            
            # Ray tracing - mark cells along ray
            ray_cells = self._bresenham(pos_grid, end_grid)
            
            for i, cell in enumerate(ray_cells[:-1]):
                if self._is_valid_cell(cell):
                    # Cells before obstacle are free
                    self.occupancy_grid[cell[0], cell[1]] = \
                        self.occupancy_grid[cell[0], cell[1]] * 0.7 + 0.0 * 0.3
                    self.confidence_map[cell[0], cell[1]] += 0.1
            
            # Last cell is occupied
            if self._is_valid_cell(end_grid):
                self.occupancy_grid[end_grid[0], end_grid[1]] = \
                    self.occupancy_grid[end_grid[0], end_grid[1]] * 0.7 + 1.0 * 0.3
                self.confidence_map[end_grid[0], end_grid[1]] += 0.2
    
    def add_place(
        self,
        position: np.ndarray,
        descriptor: np.ndarray,
        force: bool = False
    ) -> Optional[int]:
        """
        Add a new memorable place to topological map
        
        Args:
            position: [x, y] world coordinates
            descriptor: Visual embedding of this place
            force: Add even if close to existing place
            
        Returns:
            Place ID if added, None otherwise
        """
        # Check if too close to existing place
        if not force:
            for place in self.places:
                dist = np.linalg.norm(place.position - position)
                if dist < self.place_threshold:
                    # Update existing place
                    place.visit_count += 1
                    place.last_visited = time.time()
                    return place.id
        
        # Create new place
        place = Place(
            id=self.next_place_id,
            position=position.copy(),
            descriptor=descriptor.copy(),
            visit_count=1,
            last_visited=time.time()
        )
        
        self.places.append(place)
        self.place_graph.add_node(place.id, position=position)
        
        # Connect to nearby places
        for other in self.places[:-1]:
            dist = np.linalg.norm(other.position - position)
            if dist < 10.0:  # Connect places within 10m
                self.place_graph.add_edge(place.id, other.id, weight=dist)
                place.connections.append(other.id)
                other.connections.append(place.id)
        
        self.next_place_id += 1
        return place.id
    
    def get_nearest_place(self, position: np.ndarray) -> Optional[Place]:
        """Find nearest memorable place"""
        if not self.places:
            return None
        
        distances = [np.linalg.norm(p.position - position) for p in self.places]
        nearest_idx = np.argmin(distances)
        
        if distances[nearest_idx] < 10.0:  # Within 10m
            return self.places[nearest_idx]
        return None
    
    def get_costmap(self, inflation_radius: float = 0.5) -> np.ndarray:
        """
        Get costmap for planning (inflated occupancy grid)
        
        Args:
            inflation_radius: Inflate obstacles by this amount (m)
            
        Returns:
            Costmap with values 0 (free) to 1 (occupied)
        """
        from scipy.ndimage import gaussian_filter
        
        # Inflate obstacles
        inflation_cells = int(inflation_radius / self.resolution)
        costmap = gaussian_filter(
            self.occupancy_grid,
            sigma=inflation_cells,
            mode='constant',
            cval=0.5
        )
        
        return costmap
    
    def _world_to_grid(self, position: np.ndarray) -> Tuple[int, int]:
        """Convert world coordinates to grid indices"""
        x = int(position[0] / self.resolution)
        y = int(position[1] / self.resolution)
        return (x, y)
    
    def _grid_to_world(self, grid_pos: Tuple[int, int]) -> np.ndarray:
        """Convert grid indices to world coordinates"""
        x = (grid_pos[0] + 0.5) * self.resolution
        y = (grid_pos[1] + 0.5) * self.resolution
        return np.array([x, y])
    
    def _is_valid_cell(self, cell: Tuple[int, int]) -> bool:
        """Check if grid cell is within bounds"""
        return (0 <= cell[0] < self.grid_shape[0] and
                0 <= cell[1] < self.grid_shape[1])
    
    def _bresenham(
        self,
        start: Tuple[int, int],
        end: Tuple[int, int]
    ) -> List[Tuple[int, int]]:
        """Bresenham's line algorithm for ray tracing"""
        cells = []
        x0, y0 = start
        x1, y1 = end
        
        dx = abs(x1 - x0)
        dy = abs(y1 - y0)
        sx = 1 if x0 < x1 else -1
        sy = 1 if y0 < y1 else -1
        err = dx - dy
        
        while True:
            cells.append((x0, y0))
            
            if x0 == x1 and y0 == y1:
                break
            
            e2 = 2 * err
            if e2 > -dy:
                err -= dy
                x0 += sx
            if e2 < dx:
                err += dx
                y0 += sy
        
        return cells


class EpisodicMemory:
    """
    Stores past experiences for learning and failure recovery
    """
    
    def __init__(self, max_size: int = 10000):
        """
        Initialize episodic memory
        
        Args:
            max_size: Maximum number of experiences to store
        """
        self.max_size = max_size
        self.experiences: deque = deque(maxlen=max_size)
        self.failure_experiences: List[Experience] = []
        
        print(f"[EpisodicMemory] Initialized with capacity {max_size}")
    
    def add(self, experience: Experience):
        """Add new experience"""
        self.experiences.append(experience)
        
        # Track failures for later analysis
        if not experience.success and experience.reward < -0.5:
            self.failure_experiences.append(experience)
    
    def get_recent(self, n: int = 100) -> List[Experience]:
        """Get N most recent experiences"""
        return list(self.experiences)[-n:]
    
    def get_failures(self, n: Optional[int] = None) -> List[Experience]:
        """Get failure experiences for analysis"""
        if n is None:
            return self.failure_experiences
        return self.failure_experiences[-n:]
    
    def find_similar(
        self,
        current_state: Dict,
        k: int = 5
    ) -> List[Experience]:
        """
        Find similar past experiences using position
        (In full system, would use visual similarity)
        
        Args:
            current_state: Current state dict with 'position'
            k: Number of similar experiences to return
            
        Returns:
            List of similar experiences
        """
        if not self.experiences:
            return []
        
        current_pos = current_state['position'][:2]
        
        # Compute distances
        distances = []
        for exp in self.experiences:
            exp_pos = exp.state['position'][:2]
            dist = np.linalg.norm(current_pos - exp_pos)
            distances.append((dist, exp))
        
        # Sort and return k closest
        distances.sort(key=lambda x: x[0])
        return [exp for _, exp in distances[:k]]


class SemanticGraph:
    """
    High-level semantic understanding of environment
    
    Nodes: Semantic concepts (door, hallway, room, etc.)
    Edges: Spatial relationships
    """
    
    def __init__(self):
        """Initialize semantic graph"""
        self.graph = nx.DiGraph()
        self.concept_id = 0
        
        print("[SemanticGraph] Initialized")
    
    def add_concept(
        self,
        concept_type: str,
        position: np.ndarray,
        properties: Dict
    ) -> int:
        """
        Add semantic concept to graph
        
        Args:
            concept_type: 'door', 'hallway', 'room', etc.
            position: [x, y] world coordinates
            properties: Additional properties
            
        Returns:
            Concept ID
        """
        concept_id = self.concept_id
        self.graph.add_node(
            concept_id,
            type=concept_type,
            position=position,
            **properties
        )
        self.concept_id += 1
        return concept_id
    
    def add_relation(
        self,
        from_id: int,
        to_id: int,
        relation: str
    ):
        """
        Add relationship between concepts
        
        Args:
            from_id: Source concept ID
            to_id: Target concept ID
            relation: 'leads_to', 'inside', 'adjacent', etc.
        """
        self.graph.add_edge(from_id, to_id, relation=relation)
    
    def query(self, concept_type: str) -> List[int]:
        """Find all concepts of given type"""
        return [
            n for n, data in self.graph.nodes(data=True)
            if data.get('type') == concept_type
        ]
    
    def get_path(self, from_id: int, to_id: int) -> Optional[List[int]]:
        """Find semantic path between concepts"""
        try:
            return nx.shortest_path(self.graph, from_id, to_id)
        except nx.NetworkXNoPath:
            return None


# Quick test
if __name__ == "__main__":
    print("Testing Memory Systems...")
    
    # Test Spatial Memory
    print("\n1. Testing Spatial Memory...")
    spatial = SpatialMemory()
    
    # Simulate depth scan
    position = np.array([5.0, 5.0])
    angles = np.linspace(-np.pi/2, np.pi/2, 100)
    depths = np.ones(100) * 3.0  # 3m to obstacle
    
    spatial.update_occupancy(position, depths, angles)
    print(f"   Updated occupancy grid")
    
    # Add place
    descriptor = np.random.rand(512)
    place_id = spatial.add_place(position, descriptor)
    print(f"   Added place {place_id}")
    
    # Test Episodic Memory
    print("\n2. Testing Episodic Memory...")
    episodic = EpisodicMemory(max_size=100)
    
    exp = Experience(
        timestamp=time.time(),
        state={'position': position},
        action=np.array([1.0, 0.5]),
        observation={'rgb': None, 'depth': None},
        reward=1.0,
        success=True,
        description="Navigated successfully"
    )
    episodic.add(exp)
    print(f"   Added experience")
    
    # Test Semantic Graph
    print("\n3. Testing Semantic Graph...")
    semantic = SemanticGraph()
    
    room1 = semantic.add_concept('room', np.array([0, 0]), {'name': 'bedroom'})
    door1 = semantic.add_concept('door', np.array([5, 0]), {'state': 'open'})
    room2 = semantic.add_concept('room', np.array([10, 0]), {'name': 'kitchen'})
    
    semantic.add_relation(room1, door1, 'has_exit')
    semantic.add_relation(door1, room2, 'leads_to')
    print(f"   Created semantic graph with {len(semantic.graph.nodes)} concepts")
    
    print("\n[OK] All memory systems tested!")
