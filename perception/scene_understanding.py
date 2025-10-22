"""
Scene Understanding Module

Fuses RGB, Depth, and Segmentation to create actionable scene intelligence.
Provides high-level understanding: navigable space, obstacles, object locations.
"""

import numpy as np
import cv2
from typing import Dict, List, Optional
from .semantic_segmentation import SemanticSegmenter


class SceneUnderstanding:
    """
    Multi-modal scene understanding system.
    
    Combines:
    - RGB image (appearance)
    - Depth map (geometry)
    - Semantic segmentation (meaning)
    
    Produces:
    - Navigable space identification
    - Object detection with 3D positions
    - Free space analysis
    - Safety assessment
    """
    
    def __init__(self, camera, config: Optional[Dict] = None):
        """
        Initialize scene understanding.
        
        Args:
            camera: RGBDCamera instance
            config: Configuration dictionary
        """
        self.camera = camera
        self.segmenter = SemanticSegmenter(config)
        
        # Default configuration
        default_config = {
            'min_depth': 0.3,
            'max_depth': 8.0,
            'angular_bins': 36,  # 10-degree resolution
            'safety_distance': 0.5,
            'caution_distance': 1.0
        }
        
        if config is not None:
            default_config.update(config)
        
        self.config = default_config
        # Exponential moving average for min distance smoothing
        self._ema_min_distance = None
    
    def analyze_scene(self, rgb: np.ndarray, depth: np.ndarray) -> Dict:
        """
        Complete scene analysis pipeline.
        
        Args:
            rgb: (H, W, 3) RGB image
            depth: (H, W) depth map in meters
            
        Returns:
            Dictionary with comprehensive scene information:
            - segmentation: Pixel-wise class labels
            - navigable_mask: Boolean mask of navigable areas
            - objects: List of detected objects with 3D positions
            - free_space: Angular free space analysis
            - safety: Safety assessment
            - raw_rgb: Original RGB image
            - raw_depth: Original depth map
        """
        # 1. Semantic segmentation
        segmentation = self.segmenter.segment(rgb)
        
        # 2. Extract navigable space
        navigable_mask = self.segmenter.get_navigable_mask(segmentation)
        
        # 3. Combine with depth constraints
        valid_depth = (depth > self.config['min_depth']) & (depth < self.config['max_depth'])
        navigable_3d = navigable_mask & valid_depth
        
        # 4. Detect important objects
        objects = self.detect_important_objects(segmentation, depth)
        
        # 5. Compute free space
        free_space = self.compute_free_space(navigable_3d, depth)
        
        # 6. Safety assessment
        safety = self.assess_safety(depth, navigable_3d)
        
        return {
            'segmentation': segmentation,
            'navigable_mask': navigable_3d,
            'objects': objects,
            'free_space': free_space,
            'safety': safety,
            'raw_rgb': rgb,
            'raw_depth': depth
        }
    
    def detect_important_objects(self, segmentation: np.ndarray, 
                                 depth: np.ndarray) -> List[Dict]:
        """
        Detect and localize important objects in 3D.
        
        Args:
            segmentation: (H, W) segmentation map
            depth: (H, W) depth map
            
        Returns:
            List of object dictionaries with:
            - name: Object class name
            - class_id: Class ID
            - distance: Distance in meters
            - horizontal_angle: Horizontal angle in degrees
            - vertical_angle: Vertical angle in degrees
            - pixel_center: (x, y) pixel coordinates
            - size: Number of pixels
        """
        objects = []
        
        # Get vocabulary from segmenter
        for name, class_id in self.segmenter.object_vocabulary.items():
            obj_data = self.segmenter.find_objects(segmentation, class_id)
            
            if obj_data is None:
                continue
            
            # Get 3D position
            cy, cx = obj_data['center_pixel']
            cy, cx = int(cy), int(cx)
            
            # Check bounds
            H, W = depth.shape
            if cy >= H or cx >= W:
                continue
            
            # Get depth at center
            distance = depth[cy, cx]
            
            # Skip if invalid depth
            if distance < self.config['min_depth'] or distance > self.config['max_depth']:
                continue
            
            # Convert pixel to angles
            horizontal_angle, vertical_angle = self._pixel_to_angles(cx, cy, W, H)
            
            objects.append({
                'name': name,
                'class_id': class_id,
                'distance': float(distance),
                'horizontal_angle': float(horizontal_angle),
                'vertical_angle': float(vertical_angle),
                'pixel_center': (int(cx), int(cy)),
                'size': int(obj_data['num_pixels']),
                'bbox': obj_data['bbox']
            })
        
        return objects
    
    def _pixel_to_angles(self, u: int, v: int, W: int, H: int) -> tuple:
        """
        Convert pixel coordinates to angular coordinates.
        
        Args:
            u: Pixel column (x)
            v: Pixel row (y)
            W: Image width
            H: Image height
            
        Returns:
            (horizontal_angle, vertical_angle) in degrees
        """
        # Horizontal angle (left-right)
        # Center = 0°, left = positive, right = negative
        horizontal_angle = (u - W/2) / (W/2) * (self.camera.fov / 2)
        
        # Vertical angle (up-down)
        # Center = 0°, up = positive, down = negative
        vertical_angle = -(v - H/2) / (H/2) * (self.camera.fov / 2)
        
        return horizontal_angle, vertical_angle
    
    def compute_free_space(self, navigable_mask: np.ndarray, 
                          depth: np.ndarray) -> Dict:
        """
        Analyze free space in angular bins.
        
        Args:
            navigable_mask: (H, W) boolean navigable mask
            depth: (H, W) depth map
            
        Returns:
            Dictionary with:
            - angles: List of bin center angles
            - scores: List of free space scores
            - best_angle: Angle with most free space
        """
        H, W = navigable_mask.shape
        n_bins = self.config['angular_bins']
        
        bin_scores = []
        bin_angles = []
        
        for i in range(n_bins):
            # Define angular bin
            angle = -self.camera.fov/2 + (i+0.5) * (self.camera.fov / n_bins)
            bin_angles.append(angle)
            
            # Get pixel column range for this angle
            col_start = int(i * W / n_bins)
            col_end = int((i+1) * W / n_bins)
            
            # Extract region
            bin_region = navigable_mask[:, col_start:col_end]
            depth_region = depth[:, col_start:col_end]
            
            # Score: navigable ratio × average depth (capped at 5m)
            if bin_region.size > 0:
                navigable_ratio = bin_region.sum() / bin_region.size
                
                if bin_region.any():
                    avg_depth = depth_region[bin_region].mean()
                else:
                    avg_depth = 0.0
                
                score = navigable_ratio * min(avg_depth, 5.0)
            else:
                score = 0.0
            
            bin_scores.append(score)
        
        # Find best angle
        best_idx = np.argmax(bin_scores)
        
        # Calculate overall percentage of navigable space
        total_navigable = navigable_mask.sum()
        total_pixels = navigable_mask.size
        percentage = (total_navigable / total_pixels * 100.0) if total_pixels > 0 else 0.0
        
        return {
            'angles': bin_angles,
            'scores': bin_scores,
            'best_angle': bin_angles[best_idx],
            'percentage': percentage
        }
    
    def assess_safety(self, depth: np.ndarray, 
                     navigable_mask: np.ndarray) -> Dict:
        """
        Assess overall safety of current situation.
        
        Args:
            depth: (H, W) depth map
            navigable_mask: (H, W) navigable mask
            
        Returns:
            Dictionary with:
            - level: Safety level string
            - min_distance: Minimum distance to obstacle (meters)
            - navigable_percent: Percentage of navigable space ahead
        """
        H, W = depth.shape

        # Front region (center 40% of image)
        col_start = int(W * 0.3)
        col_end = int(W * 0.7)
        front_region = depth[:, col_start:col_end]
        front_navigable = navigable_mask[:, col_start:col_end]

        # Valid depth mask in front region
        valid_depth_mask = (front_region > self.config['min_depth']) & \
                           (front_region < self.config['max_depth']) & \
                           np.isfinite(front_region)

        if valid_depth_mask.any():
            min_depth_valid = float(front_region[valid_depth_mask].min())
        else:
            # No valid depth measurements in front region, use max depth as conservative fallback
            min_depth_valid = float(self.config['max_depth'])

        # Preferred: minimum distance within navigable pixels (if available and depth-valid)
        if front_navigable.any():
            nav_valid_mask = front_navigable & valid_depth_mask
            if nav_valid_mask.any():
                min_distance_ahead = float(front_region[nav_valid_mask].min())
            else:
                # Navigable pixels exist but no valid depth for them — fallback to front valid depth
                min_distance_ahead = min_depth_valid
        else:
            # No navigable pixels detected — fall back to overall front-region depth
            min_distance_ahead = min_depth_valid

        # Smooth min-distance using exponential moving average to avoid spurious zeros
        alpha = 0.6
        if self._ema_min_distance is None:
            self._ema_min_distance = min_distance_ahead
        else:
            self._ema_min_distance = alpha * self._ema_min_distance + (1 - alpha) * min_distance_ahead

        # Use the smoothed value for downstream safety checks
        min_distance_ahead = float(self._ema_min_distance)
        
        # Percentage of navigable space ahead
        if front_navigable.size > 0:
            navigable_percent = front_navigable.sum() / front_navigable.size
        else:
            navigable_percent = 0.0
        
        # Determine safety level
        if min_distance_ahead < self.config['safety_distance']:
            safety_level = "DANGER"
        elif min_distance_ahead < self.config['caution_distance']:
            safety_level = "CAUTION"
        elif navigable_percent < 0.3:
            safety_level = "LIMITED"
        else:
            safety_level = "SAFE"
        
        # Count non-navigable obstacles in front region
        obstacle_pixels = (~front_navigable).sum()
        obstacle_count = 1 if obstacle_pixels > 1000 else 0  # Threshold for significant obstacle

        return {
            'level': safety_level,
            'min_distance': float(min_distance_ahead),
            'navigable_percent': float(navigable_percent),
            'obstacle_count': obstacle_count
        }
