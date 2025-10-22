"""
Behavior Controller - High-Level Decision Making

Makes high-level navigation decisions based on state and safety.
Implements behavior tree logic for navigation.
"""

import numpy as np
from typing import Dict, Optional, Tuple
from enum import Enum


class Behavior(Enum):
    """Behavior types."""
    STOP = "stop"
    FOLLOW_PATH = "follow_path"
    RECOVERY = "recovery"
    EMERGENCY = "emergency"
    GOAL_REACHED = "goal_reached"


class BehaviorController:
    """
    High-level behavior decision making.
    
    Responsibilities:
    - Determine which behavior to execute
    - Implement behavior tree logic
    - Handle transitions between behaviors
    - No direct motion control
    """
    
    def __init__(self, config: Optional[Dict] = None):
        """
        Initialize behavior controller.
        
        Args:
            config: Configuration dictionary
        """
        default_config = {
            'recovery_backup_distance': 0.5,    # meters to back up
            'recovery_rotation_angle': 45.0,    # degrees to rotate
            'stuck_recovery_attempts': 3,       # Max recovery attempts
        }
        
        if config:
            default_config.update(config)
        
        self.config = default_config
        
        # Current behavior
        self.current_behavior = Behavior.STOP
        self.recovery_attempts = 0
        # Cooldown to avoid rapid stop/recovery toggles
        self._last_recovery_time = 0.0
        self._recovery_cooldown = 1.0  # seconds
        
        # Statistics
        self.stats = {
            'decisions': 0,
            'behavior_changes': 0,
            'recovery_attempts': 0,
        }
        
        print("[BehaviorController] Initialized")
    
    def decide(self,
               state_manager,
               path: Optional[list],
               safety_status: Dict) -> Behavior:
        """
        Decide which behavior to execute.
        
        Modified: Removed STOP and EMERGENCY behaviors to allow accidents.
        Always try to follow path or recover.
        
        Args:
            state_manager: StateManager instance
            path: Current planned path (list of waypoints)
            safety_status: Safety status from SafetyMonitor
            
        Returns:
            Behavior to execute
        """
        self.stats['decisions'] += 1
        
        # Get state
        from reasoning.state_manager import NavigationMode
        mode = state_manager.mode
        
        # 1. HIGHEST PRIORITY: Emergency stop - DISABLED to allow accidents
        # if safety_status.get('emergency_stop', False):
        #     return self._set_behavior(Behavior.EMERGENCY)
        
        # 2. Goal reached
        if mode == NavigationMode.GOAL_REACHED:
            return self._set_behavior(Behavior.GOAL_REACHED)
        
        # Check if goal actually reached
        if state_manager.is_goal_reached():
            return self._set_behavior(Behavior.GOAL_REACHED)
        
        # 3. Stuck - need recovery
        if mode == NavigationMode.STUCK:
            self.recovery_attempts += 1
            self.stats['recovery_attempts'] += 1

            # If we've tried too many times, try to continue anyway
            if self.recovery_attempts > self.config['stuck_recovery_attempts']:
                print("[BehaviorController] Max recovery attempts - continuing anyway")
                self.recovery_attempts = 0
                return self._set_behavior(Behavior.FOLLOW_PATH)

            # Respect a short cooldown between recovery attempts
            import time
            if time.time() - self._last_recovery_time < self._recovery_cooldown:
                return self._set_behavior(Behavior.FOLLOW_PATH)

            self._last_recovery_time = time.time()
            return self._set_behavior(Behavior.RECOVERY)
        
        # 4. No goal set - idle - try to follow path anyway
        if mode == NavigationMode.IDLE:
            self.recovery_attempts = 0  # Reset on idle
            return self._set_behavior(Behavior.FOLLOW_PATH)
        
        # 5. Navigating - check if we have valid path
        if mode == NavigationMode.NAVIGATING:
            self.recovery_attempts = 0  # Reset on successful navigation
            
            if path is None or len(path) == 0:
                # No path available - try to follow anyway
                return self._set_behavior(Behavior.FOLLOW_PATH)
            
            # Valid path - follow it
            return self._set_behavior(Behavior.FOLLOW_PATH)
        
        # Default: try to follow path
        return self._set_behavior(Behavior.FOLLOW_PATH)
    
    def _set_behavior(self, behavior: Behavior) -> Behavior:
        """
        Set current behavior and track changes.
        
        Args:
            behavior: New behavior
            
        Returns:
            The behavior (for convenience)
        """
        if behavior != self.current_behavior:
            old = self.current_behavior
            self.current_behavior = behavior
            self.stats['behavior_changes'] += 1
            print(f"[BehaviorController] Behavior: {old.value} → {behavior.value}")
        
        return behavior
    
    def get_status(self) -> Dict:
        """Get behavior controller status."""
        return {
            'current_behavior': self.current_behavior.value,
            'recovery_attempts': self.recovery_attempts,
            'stats': self.stats.copy(),
        }
    
    def reset(self):
        """Reset behavior controller."""
        self.current_behavior = Behavior.STOP
        self.recovery_attempts = 0
        print("[BehaviorController] Reset")
