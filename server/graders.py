import numpy as np

def calculate_base_score(env):
    """
    Calculates a base score strictly between 0.01 and 0.99.
    """
    try:
        # Access unwrapped environment to get positions
        unwrapped = getattr(env, 'unwrapped', env)
        drone_pos = getattr(unwrapped, 'drone_pos', None)
        target_pos = getattr(unwrapped, 'target_pos', None)
        grid_size = getattr(unwrapped, 'grid_size', 30)

        if drone_pos is not None and target_pos is not None:
            if drone_pos == target_pos:
                return 0.95  # Success score

            d = np.linalg.norm(np.array(drone_pos) - np.array(target_pos))
            max_d = np.sqrt(2) * grid_size
            proximity = 1.0 - (d / max_d)
            # Clip to [0.01, 0.85] for non-success
            return float(np.clip(0.01 + (proximity * 0.84), 0.01, 0.85))
        
        return 0.05  # Fallback
    except Exception:
        return 0.02  # Exception fallback

def grade_normal_delivery(env):
    """Easy task: standard delivery."""
    return calculate_base_score(env)

def grade_urgent_transport(env):
    """Medium task: urgent transport, penalty for low battery."""
    score = calculate_base_score(env)
    unwrapped = getattr(env, 'unwrapped', env)
    battery = getattr(unwrapped, 'battery', 500)
    
    # Slight adjustment based on battery efficiency
    battery_factor = np.clip(battery / 500.0, 0.0, 1.0)
    final_score = (score * 0.7) + (battery_factor * 0.25)
    return float(np.clip(final_score, 0.01, 0.99))

def grade_storm_evasion(env):
    """Hard task: navigation through obstacles."""
    # Obstacle avoidance is implicit in reaching target, 
    # but we can add verification here if needed.
    return calculate_base_score(env)

def grade_battery_efficiency(env):
    """Bonus task for battery conservation."""
    unwrapped = getattr(env, 'unwrapped', env)
    battery = getattr(unwrapped, 'battery', 500)
    # Ensure score is strictly between 0.01 and 0.99
    return float(np.clip(battery / 500.0, 0.01, 0.99))
