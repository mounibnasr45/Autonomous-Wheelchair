"""
Vision-Language-Action Agent

Uses CLIP for vision encoding and generates high-level navigation strategies.
This is a lightweight VLA implementation that can run on consumer GPUs.
"""

import torch
import torch.nn as nn
import numpy as np
from typing import Dict, List, Tuple, Optional
from dataclasses import dataclass
import open_clip
from PIL import Image


@dataclass
class SubGoal:
    """Represents a high-level subgoal for the wheelchair"""
    position: np.ndarray  # [x, y] in world coordinates
    description: str  # Natural language description
    confidence: float  # 0-1
    priority: int  # Higher = more urgent


class VLAAgent:
    """
    Vision-Language-Action Agent for high-level reasoning
    
    Architecture:
    - CLIP vision encoder: Understands RGB images
    - Spatial reasoning head: Predicts subgoals
    - Action decoder: Generates navigation commands
    """
    
    def __init__(
        self,
        device: str = "cuda" if torch.cuda.is_available() else "cpu",
        vision_model: str = "ViT-B-32",
        pretrained: str = "laion2b_s34b_b79k"
    ):
        """
        Initialize VLA Agent
        
        Args:
            device: 'cuda' or 'cpu'
            vision_model: CLIP model architecture
            pretrained: Pretrained weights to use
        """
        self.device = device
        print(f"[VLA] Initializing on {device}...")
        
        # Load CLIP model for vision understanding
        self.clip_model, _, self.preprocess = open_clip.create_model_and_transforms(
            vision_model, 
            pretrained=pretrained,
            device=device
        )
        self.clip_model.eval()
        
        # Get embedding dimension
        with torch.no_grad():
            dummy = torch.zeros(1, 3, 224, 224).to(device)
            self.embed_dim = self.clip_model.encode_image(dummy).shape[-1]
        
        print(f"[VLA] CLIP embedding dim: {self.embed_dim}")
        
        # Spatial reasoning head - predicts subgoal location
        self.spatial_head = nn.Sequential(
            nn.Linear(self.embed_dim, 512),
            nn.ReLU(),
            nn.Dropout(0.1),
            nn.Linear(512, 256),
            nn.ReLU(),
            nn.Dropout(0.1),
            nn.Linear(256, 128),
            nn.ReLU(),
            nn.Linear(128, 2)  # [dx, dy] relative to current position
        ).to(device)
        
        # Confidence head - how certain are we about this subgoal?
        self.confidence_head = nn.Sequential(
            nn.Linear(self.embed_dim, 256),
            nn.ReLU(),
            nn.Dropout(0.1),
            nn.Linear(256, 128),
            nn.ReLU(),
            nn.Linear(128, 1),
            nn.Sigmoid()
        ).to(device)
        
        # Action type classifier
        self.action_classifier = nn.Sequential(
            nn.Linear(self.embed_dim, 256),
            nn.ReLU(),
            nn.Dropout(0.1),
            nn.Linear(256, 128),
            nn.ReLU(),
            nn.Linear(128, 7)  # 7 action types (see below)
        ).to(device)
        
        self.action_types = [
            "NAVIGATE_STRAIGHT",
            "TURN_LEFT",
            "TURN_RIGHT", 
            "SLOW_DOWN",
            "STOP",
            "REVERSE",
            "EXPLORE"
        ]
        
        # Initialize with random weights (will be trained later)
        self._init_weights()
        
        print("[VLA] Agent initialized successfully!")
    
    def _init_weights(self):
        """Initialize network weights"""
        for module in [self.spatial_head, self.confidence_head, self.action_classifier]:
            for m in module.modules():
                if isinstance(m, nn.Linear):
                    nn.init.xavier_uniform_(m.weight)
                    if m.bias is not None:
                        nn.init.constant_(m.bias, 0)
    
    @torch.no_grad()
    def perceive(self, rgb_image: np.ndarray) -> torch.Tensor:
        """
        Encode RGB image into semantic embedding
        
        Args:
            rgb_image: (H, W, 3) numpy array
            
        Returns:
            embedding: (embed_dim,) tensor
        """
        # Convert to PIL and preprocess
        if rgb_image.dtype == np.uint8:
            pil_image = Image.fromarray(rgb_image)
        else:
            pil_image = Image.fromarray((rgb_image * 255).astype(np.uint8))
        
        image_tensor = self.preprocess(pil_image).unsqueeze(0).to(self.device)
        
        # Get CLIP embedding
        embedding = self.clip_model.encode_image(image_tensor)
        
        return embedding.squeeze(0)
    
    @torch.no_grad()
    def reason(
        self,
        observation: Dict,
        goal: np.ndarray,
        current_position: np.ndarray,
        spatial_memory: Optional[object] = None
    ) -> SubGoal:
        """
        High-level reasoning: What should we do next?
        
        Args:
            observation: Dict with 'rgb', 'depth'
            goal: [x, y] goal position
            current_position: [x, y] current position
            spatial_memory: Optional spatial memory for context
            
        Returns:
            SubGoal with position and description
        """
        # 1. Perceive scene
        embedding = self.perceive(observation['rgb'])
        
        # 2. Predict relative subgoal
        relative_subgoal = self.spatial_head(embedding).cpu().numpy()
        
        # 3. Get confidence
        confidence = self.confidence_head(embedding).cpu().item()
        
        # 4. Classify action type
        action_logits = self.action_classifier(embedding)
        action_idx = torch.argmax(action_logits).item()
        action_type = self.action_types[action_idx]
        
        # 5. Convert to absolute coordinates
        # Scale relative prediction based on distance to goal
        to_goal = goal - current_position
        distance_to_goal = np.linalg.norm(to_goal)
        
        # Subgoal is between current position and goal
        # Scale factor: closer to goal = smaller steps
        scale = min(distance_to_goal * 0.3, 5.0)  # Max 5m steps
        absolute_subgoal = current_position + relative_subgoal * scale
        
        # 6. Ensure subgoal is in direction of goal (safety constraint)
        # Project subgoal onto line toward goal
        to_subgoal = absolute_subgoal - current_position
        projection = np.dot(to_subgoal, to_goal) / (np.linalg.norm(to_goal) + 1e-6)
        
        if projection < 0:  # Subgoal points away from goal
            # Override: point toward goal
            absolute_subgoal = current_position + to_goal * min(0.3, distance_to_goal)
            action_type = "NAVIGATE_STRAIGHT"
            confidence = 0.5
        
        # 7. Create SubGoal object
        subgoal = SubGoal(
            position=absolute_subgoal,
            description=f"{action_type}: Move to ({absolute_subgoal[0]:.1f}, {absolute_subgoal[1]:.1f})",
            confidence=confidence,
            priority=1
        )
        
        return subgoal
    
    def describe_scene(self, embedding: torch.Tensor) -> str:
        """
        Generate natural language description of scene
        (Placeholder - would use language model in full VLA)
        
        Args:
            embedding: Scene embedding from perceive()
            
        Returns:
            Natural language description
        """
        # In a full VLA, this would use an LLM
        # For now, return simple classification
        action_logits = self.action_classifier(embedding)
        action_idx = torch.argmax(action_logits).item()
        action = self.action_types[action_idx]
        
        confidence = self.confidence_head(embedding).item()
        
        descriptions = {
            "NAVIGATE_STRAIGHT": f"Clear path ahead (confidence: {confidence:.2f})",
            "TURN_LEFT": f"Obstacle on right, turning left (confidence: {confidence:.2f})",
            "TURN_RIGHT": f"Obstacle on left, turning right (confidence: {confidence:.2f})",
            "SLOW_DOWN": f"Narrow passage detected (confidence: {confidence:.2f})",
            "STOP": f"Blocked path (confidence: {confidence:.2f})",
            "REVERSE": f"Dead end, need to reverse (confidence: {confidence:.2f})",
            "EXPLORE": f"Uncertain environment, exploring (confidence: {confidence:.2f})"
        }
        
        return descriptions[action]
    
    def save(self, path: str):
        """Save agent weights"""
        torch.save({
            'spatial_head': self.spatial_head.state_dict(),
            'confidence_head': self.confidence_head.state_dict(),
            'action_classifier': self.action_classifier.state_dict()
        }, path)
        print(f"[VLA] Saved to {path}")
    
    def load(self, path: str):
        """Load agent weights"""
        checkpoint = torch.load(path, map_location=self.device)
        self.spatial_head.load_state_dict(checkpoint['spatial_head'])
        self.confidence_head.load_state_dict(checkpoint['confidence_head'])
        self.action_classifier.load_state_dict(checkpoint['action_classifier'])
        print(f"[VLA] Loaded from {path}")


# Quick test
if __name__ == "__main__":
    print("Testing VLA Agent...")
    
    agent = VLAAgent()
    
    # Create dummy observation
    dummy_rgb = np.random.rand(480, 640, 3)
    dummy_obs = {'rgb': dummy_rgb, 'depth': np.random.rand(480, 640)}
    
    # Test reasoning
    subgoal = agent.reason(
        observation=dummy_obs,
        goal=np.array([10.0, 5.0]),
        current_position=np.array([0.0, 0.0])
    )
    
    print(f"\nSubgoal: {subgoal.description}")
    print(f"Position: {subgoal.position}")
    print(f"Confidence: {subgoal.confidence:.2f}")
    
    print("\n[OK] VLA Agent test passed!")
