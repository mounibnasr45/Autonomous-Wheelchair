"""
Safety Monitor - Explicit Safety Checking

Monitors scene for hazards and determines safety restrictions.
Provides emergency stop logic and speed limiting.
"""

import numpy as np
from typing import Dict, List, Optional


class SafetyLevel:
    """Safety level constants."""
    SAFE = "SAFE"
    LIMITED = "LIMITED"
    CAUTION = "CAUTION"
    DANGER = "DANGER"


class SafetyMonitor:
    """
    Monitors safety and enforces restrictions.
    
    Responsibilities:
    - Assess immediate hazards
    - Determine safe maximum speed
    - Trigger emergency stops
    - Track safety statistics
    """
    
    def __init__(self, config: Optional[Dict] = None):
        """
        Initialize safety monitor.
        
        Args:
            config: Configuration dictionary
        """
        default_config = {
            # Distance thresholds (meters)
            'emergency_distance': 0.4,    # Emergency stop
            'danger_distance': 0.8,       # High danger, very slow
            'caution_distance': 1.5,      # Caution, reduce speed
            'safe_distance': 3.0,         # Safe, full speed
            
            # Speed limits (m/s)
            'max_speed_full': 2.0,
            'max_speed_limited': 1.2,
            'max_speed_caution': 0.6,
            'max_speed_danger': 0.3,
            
            # Safety margins
            'side_buffer': 0.15,          # Extra safety on sides
            'front_priority': 1.5,        # Prioritize front obstacles
            
            # Emergency stop
            'emergency_stop_duration': 2.0,  # seconds
        }
        
        if config:
            default_config.update(config)
        
        self.config = default_config
        
        # State
        self.emergency_stop_active = False
        self.emergency_stop_timer = 0.0
        self.emergency_stop_reason = None
        
        # Statistics
        self.stats = {
            'emergency_stops': 0,
            'danger_events': 0,
            'caution_events': 0,
            'total_checks': 0,
        }
        
        print("[SafetyMonitor] Initialized")
    
    def check(self, scene_analysis: Dict) -> Dict:
        """
        Perform safety check on current scene.
        
        Args:
            scene_analysis: Output from SceneUnderstanding.analyze_scene()
            
        Returns:
            Safety status dict with:
                - emergency_stop: bool
                - safety_level: str (SAFE, LIMITED, CAUTION, DANGER)
                - max_speed: float (0.0-1.0 multiplier)
                - min_distance: float (meters)
                - warnings: list of warning strings
                - reason: str explanation
        """
        self.stats['total_checks'] += 1
        
        # Extract safety information from scene analysis
        safety_info = scene_analysis.get('safety', {})
        min_distance = safety_info.get('min_distance', 10.0)
        level = safety_info.get('level', SafetyLevel.SAFE)
        
        # Handle active emergency stop
        if self.emergency_stop_active:
            return self._emergency_stop_status()
        
        # Determine safety level and restrictions
        if min_distance < self.config['emergency_distance']:
            return self._trigger_emergency_stop(
                "Obstacle too close",
                min_distance
            )
        
        elif min_distance < self.config['danger_distance']:
            self.stats['danger_events'] += 1
            return {
                'emergency_stop': False,
                'safety_level': SafetyLevel.DANGER,
                'max_speed': self.config['max_speed_danger'] / self.config['max_speed_full'],
                'min_distance': min_distance,
                'warnings': [f'DANGER: Obstacle at {min_distance:.2f}m'],
                'reason': 'Very close obstacle detected'
            }
        
        elif min_distance < self.config['caution_distance']:
            self.stats['caution_events'] += 1
            # Proportional speed reduction
            speed_factor = (min_distance - self.config['danger_distance']) / \
                          (self.config['caution_distance'] - self.config['danger_distance'])
            speed_factor = np.clip(speed_factor, 0.3, 0.6)
            
            return {
                'emergency_stop': False,
                'safety_level': SafetyLevel.CAUTION,
                'max_speed': speed_factor,
                'min_distance': min_distance,
                'warnings': [f'Caution: Obstacle at {min_distance:.2f}m'],
                'reason': 'Approaching obstacle'
            }
        
        elif min_distance < self.config['safe_distance']:
            # Limited speed in moderately close proximity
            speed_factor = (min_distance - self.config['caution_distance']) / \
                          (self.config['safe_distance'] - self.config['caution_distance'])
            speed_factor = np.clip(speed_factor, 0.6, 1.0)
            
            return {
                'emergency_stop': False,
                'safety_level': SafetyLevel.LIMITED,
                'max_speed': speed_factor,
                'min_distance': min_distance,
                'warnings': [],
                'reason': 'Moderate proximity to obstacles'
            }
        
        else:
            # All clear - full speed
            return {
                'emergency_stop': False,
                'safety_level': SafetyLevel.SAFE,
                'max_speed': 1.0,
                'min_distance': min_distance,
                'warnings': [],
                'reason': 'Clear path'
            }
    
    def _trigger_emergency_stop(self, reason: str, min_distance: float) -> Dict:
        """
        Trigger emergency stop.
        
        Args:
            reason: Reason for emergency stop
            min_distance: Distance to nearest obstacle
            
        Returns:
            Emergency stop status dict
        """
        if not self.emergency_stop_active:
            self.emergency_stop_active = True
            self.emergency_stop_timer = self.config['emergency_stop_duration']
            self.emergency_stop_reason = reason
            self.stats['emergency_stops'] += 1
            print(f"[SafetyMonitor] 🛑 EMERGENCY STOP: {reason} (dist={min_distance:.2f}m)")
        
        return self._emergency_stop_status()
    
    def _emergency_stop_status(self) -> Dict:
        """Get emergency stop status."""
        return {
            'emergency_stop': True,
            'safety_level': 'EMERGENCY',
            'max_speed': 0.0,
            'min_distance': 0.0,
            'warnings': [f'EMERGENCY STOP: {self.emergency_stop_reason}'],
            'reason': self.emergency_stop_reason or 'Emergency stop active'
        }
    
    def update_emergency_stop(self, dt: float):
        """
        Update emergency stop timer.
        
        Args:
            dt: Time step in seconds
        """
        if self.emergency_stop_active:
            self.emergency_stop_timer -= dt
            
            if self.emergency_stop_timer <= 0:
                self.emergency_stop_active = False
                self.emergency_stop_reason = None
                print("[SafetyMonitor] ✓ Emergency stop released")
    
    def force_emergency_stop(self, reason: str):
        """
        Manually trigger emergency stop.
        
        Args:
            reason: Reason for emergency stop
        """
        self.emergency_stop_active = True
        self.emergency_stop_timer = self.config['emergency_stop_duration']
        self.emergency_stop_reason = reason
        self.stats['emergency_stops'] += 1
        print(f"[SafetyMonitor] 🛑 FORCED EMERGENCY STOP: {reason}")
    
    def clear_emergency_stop(self):
        """Manually clear emergency stop."""
        self.emergency_stop_active = False
        self.emergency_stop_timer = 0.0
        self.emergency_stop_reason = None
        print("[SafetyMonitor] Emergency stop cleared")
    
    def is_safe_to_proceed(self, scene_analysis: Dict) -> bool:
        """
        Quick check if safe to proceed with navigation.
        
        Args:
            scene_analysis: Scene analysis dict
            
        Returns:
            True if safe to proceed
        """
        status = self.check(scene_analysis)
        return not status['emergency_stop'] and status['safety_level'] != SafetyLevel.DANGER
    
    def get_status(self) -> Dict:
        """Get current safety monitor status."""
        return {
            'emergency_stop_active': self.emergency_stop_active,
            'emergency_stop_timer': self.emergency_stop_timer,
            'emergency_stop_reason': self.emergency_stop_reason,
            'stats': self.stats.copy(),
        }
    
    def reset(self):
        """Reset safety monitor."""
        self.emergency_stop_active = False
        self.emergency_stop_timer = 0.0
        self.emergency_stop_reason = None
        print("[SafetyMonitor] Reset")
