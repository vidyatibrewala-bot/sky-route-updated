import sys
import os
import numpy as np

# Mock environment class
class MockEnv:
    def __init__(self, drone_pos, target_pos, battery=500.0, grid_size=30):
        self.drone_pos = drone_pos
        self.target_pos = target_pos
        self.battery = battery
        self.grid_size = grid_size
        self.unwrapped = self

def test_graders():
    sys.path.append(os.getcwd())
    from server import graders
    
    test_cases = [
        ("Success", MockEnv((10, 10), (10, 10), 500)),
        ("Far", MockEnv((0, 0), (29, 29), 500)),
        ("Near", MockEnv((10, 10), (11, 11), 500)),
        ("Low Battery Success", MockEnv((10, 10), (10, 10), 10.0)),
        ("Empty Battery Fail", MockEnv((0, 0), (29, 29), 0.0)),
    ]
    
    grader_funcs = [
        graders.grade_normal_delivery,
        graders.grade_urgent_transport,
        graders.grade_storm_evasion,
        graders.grade_battery_efficiency
    ]
    
    all_passed = True
    print("Testing Graders for (0, 1) range compliance:\n")
    
    for name, env in test_cases:
        print(f"Case: {name}")
        for func in grader_funcs:
            try:
                score = func(env)
                is_valid = 0.0 < score < 1.0
                status = "PASSED" if is_valid else "FAILED"
                print(f"  {func.__name__}: {score:.4f} -> {status}")
                if not is_valid:
                    all_passed = False
            except Exception as e:
                print(f"  {func.__name__}: ERROR {e}")
                all_passed = False
        print("-" * 30)
    
    if all_passed:
        print("\nALL GRADERS PASSED (0, 1) RANGE VALIDATION.")
    else:
        print("\nSOME GRADERS FAILED VALIDATION.")
        sys.exit(1)

if __name__ == "__main__":
    test_graders()
