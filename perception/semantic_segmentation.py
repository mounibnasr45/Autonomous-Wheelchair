"""
Semantic Segmentation

Uses pre-trained SegFormer model to classify every pixel in the image.
Identifies floors, walls, doors, furniture, people, etc.
"""

import numpy as np
import torch
from typing import Dict, Optional, Tuple
import warnings

# Suppress transformer warnings
warnings.filterwarnings('ignore')


class SemanticSegmenter:
    """
    Semantic segmentation using SegFormer (pre-trained on ADE20K).
    
    Classifies each pixel into one of 150 semantic classes.
    Key classes for wheelchair navigation:
    - Floor (navigable)
    - Walls (obstacles)
    - Doors (targets)
    - Furniture (obstacles)
    - People (dynamic obstacles)
    """
    
    def __init__(self, config: Optional[Dict] = None):
        """
        Initialize semantic segmenter.
        
        Args:
            config: Configuration dictionary with:
                - model_name: HuggingFace model name
                - device: 'auto', 'cuda', or 'cpu'
                - navigable_classes: List of class IDs for navigable areas
                - obstacle_classes: List of class IDs for obstacles
        """
        # Default configuration
        default_config = {
            'model_name': 'nvidia/segformer-b0-finetuned-ade-512-512',
            'device': 'auto',
            'navigable_classes': [3],  # floor
            'obstacle_classes': [0, 12, 19, 15],  # wall, person, chair, table
            'object_vocabulary': {
                'door': 7,
                'person': 12,
                'chair': 19,
                'table': 15,
                'sofa': 17,
                'bed': 4,
                'window': 8
            }
        }
        
        if config is not None:
            default_config.update(config)
        
        self.config = default_config
        self.navigable_classes = default_config['navigable_classes']
        self.obstacle_classes = default_config['obstacle_classes']
        self.object_vocabulary = default_config['object_vocabulary']
        
        # Setup device with CUDA optimization
        if default_config['device'] == 'auto':
            self.device = 'cuda' if torch.cuda.is_available() else 'cpu'
        else:
            self.device = default_config['device']
        
        print(f"[Segmenter] Using device: {self.device}")
        if self.device == 'cuda':
            print(f"[Segmenter] CUDA device: {torch.cuda.get_device_name(0)}")
            print(f"[Segmenter] CUDA version: {torch.version.cuda}")
            # Enable CUDA optimizations
            torch.backends.cudnn.benchmark = True
            torch.backends.cudnn.enabled = True
        
        # Load model (lazy loading)
        self.processor = None
        self.model = None
        self._load_model()
    
    def _load_model(self):
        """Load SegFormer model and processor."""
        try:
            from transformers import AutoImageProcessor, SegformerForSemanticSegmentation
            
            print(f"[Segmenter] Loading model: {self.config['model_name']}")
            
            # Use fast processor if available to avoid slow processor warning
            self.processor = AutoImageProcessor.from_pretrained(
                self.config['model_name'],
                use_fast=True
            )
            self.model = SegformerForSemanticSegmentation.from_pretrained(
                self.config['model_name']
            )
            
            # Move to device and set to eval mode
            self.model.to(self.device)
            self.model.eval()
            
            # Enable mixed precision for faster inference on CUDA
            if self.device == 'cuda':
                self.model = self.model.half()  # Use FP16 for faster inference
                print("[Segmenter] Enabled FP16 mixed precision for CUDA")
            
            print("[Segmenter] Model loaded successfully")
            
        except Exception as e:
            print(f"[Segmenter] Error loading model: {e}")
            print("[Segmenter] Falling back to dummy segmentation")
            self.model = None
    
    def segment(self, rgb_image: np.ndarray) -> np.ndarray:
        """
        Perform semantic segmentation on RGB image.
        
        Args:
            rgb_image: (H, W, 3) uint8 array
            
        Returns:
            segmentation: (H, W) int array where each value is a class ID
        """
        if self.model is None:
            # Fallback: dummy segmentation (all floor)
            return self._dummy_segment(rgb_image)
        
        try:
            # Resize image to model's expected size (512x512)
            import cv2
            resized_image = cv2.resize(rgb_image, (512, 512), interpolation=cv2.INTER_LINEAR)
            
            # Preprocess image
            inputs = self.processor(images=resized_image, return_tensors="pt")
            inputs = {k: v.to(self.device) for k, v in inputs.items()}
            
            # Convert inputs to FP16 if model is FP16 (CUDA)
            if self.device == 'cuda':
                inputs = {k: v.half() if v.dtype == torch.float32 else v 
                         for k, v in inputs.items()}
            
            # Forward pass (no gradient computation)
            with torch.no_grad():
                outputs = self.model(**inputs)
                logits = outputs.logits  # (1, num_classes, H/4, W/4)
            
            # Upsample to original resolution
            logits = torch.nn.functional.interpolate(
                logits,
                size=(512, 512),
                mode="bilinear",
                align_corners=False
            )
            
            # Get predicted class for each pixel
            segmentation = logits.argmax(dim=1)[0].cpu().numpy()  # (512, 512)
            
            # Resize back to original image size
            segmentation = cv2.resize(segmentation, (rgb_image.shape[1], rgb_image.shape[0]), 
                                    interpolation=cv2.INTER_NEAREST)
            
            return segmentation.astype(np.int32)
            
        except Exception as e:
            print(f"[Segmenter] Error during segmentation: {e}")
            return self._dummy_segment(rgb_image)
    
    def _dummy_segment(self, rgb_image: np.ndarray) -> np.ndarray:
        """
        Fallback segmentation when model is unavailable.
        Simple heuristic: bottom half = floor, top half = wall/unknown.
        """
        H, W = rgb_image.shape[:2]
        segmentation = np.zeros((H, W), dtype=np.int32)
        
        # Bottom 60% = floor (class 3)
        segmentation[int(H * 0.4):, :] = 3
        
        # Top 40% = wall (class 0)
        segmentation[:int(H * 0.4), :] = 0
        
        return segmentation
    
    def get_navigable_mask(self, segmentation: np.ndarray) -> np.ndarray:
        """
        Extract binary navigable mask.
        
        Args:
            segmentation: (H, W) segmentation map
            
        Returns:
            (H, W) boolean array: True = navigable, False = obstacle
        """
        return np.isin(segmentation, self.navigable_classes)
    
    def get_obstacle_mask(self, segmentation: np.ndarray) -> np.ndarray:
        """
        Extract binary obstacle mask.
        
        Args:
            segmentation: (H, W) segmentation map
            
        Returns:
            (H, W) boolean array: True = obstacle, False = free
        """
        return np.isin(segmentation, self.obstacle_classes)
    
    def find_objects(self, segmentation: np.ndarray, 
                    class_id: int) -> Optional[Dict]:
        """
        Find all pixels belonging to a specific class.
        
        Args:
            segmentation: (H, W) segmentation map
            class_id: Class ID to find
            
        Returns:
            Dictionary with object information or None if not found:
            - class_id: The class ID
            - mask: Binary mask of object pixels
            - center_pixel: (y, x) center of mass
            - num_pixels: Number of pixels
            - bbox: (y_min, x_min, y_max, x_max) bounding box
        """
        mask = (segmentation == class_id)
        
        if not mask.any():
            return None
        
        # Get coordinates of all object pixels
        coords = np.argwhere(mask)  # Returns (N, 2) array of (y, x)
        
        # Compute center
        center = coords.mean(axis=0)  # (y, x)
        
        # Compute bounding box
        y_min, x_min = coords.min(axis=0)
        y_max, x_max = coords.max(axis=0)
        
        return {
            'class_id': class_id,
            'mask': mask,
            'center_pixel': center,
            'num_pixels': mask.sum(),
            'bbox': (y_min, x_min, y_max, x_max)
        }
    
    def get_class_name(self, class_id: int) -> str:
        """
        Get human-readable name for class ID.
        
        Args:
            class_id: Class ID
            
        Returns:
            Class name string
        """
        # Common ADE20K classes (partial list)
        class_names = {
            0: "wall",
            1: "building",
            2: "sky",
            3: "floor",
            4: "bed",
            7: "door",
            8: "window",
            12: "person",
            15: "table",
            17: "sofa",
            19: "chair"
        }
        
        return class_names.get(class_id, f"class_{class_id}")
    
    def visualize_segmentation(self, segmentation: np.ndarray) -> np.ndarray:
        """
        Convert segmentation to colored visualization.
        
        Args:
            segmentation: (H, W) segmentation map
            
        Returns:
            (H, W, 3) RGB image with color-coded classes
        """
        # Create color map
        H, W = segmentation.shape
        colored = np.zeros((H, W, 3), dtype=np.uint8)
        
        # Define colors for important classes
        colors = {
            0: [128, 128, 128],  # wall - gray
            3: [200, 200, 200],  # floor - light gray
            4: [150, 100, 50],   # bed - brown
            7: [100, 150, 255],  # door - blue
            8: [150, 200, 255],  # window - light blue
            12: [255, 150, 100], # person - orange
            15: [150, 100, 100], # table - dark red
            17: [100, 150, 100], # sofa - dark green
            19: [200, 150, 100], # chair - tan
        }
        
        # Apply colors
        for class_id, color in colors.items():
            mask = (segmentation == class_id)
            colored[mask] = color
        
        return colored
