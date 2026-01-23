import numpy as np
import json

# Configure numpy to print floats in fixed-point notation (not scientific)
np.set_printoptions(suppress=True, floatmode='fixed')

def compute_camera_matrices(camera_params):
    """
    Compute D, K, R, P matrices from camera parameters dictionary.
    
    Args:
        camera_params: Dictionary containing 'camera_intrinsic', 'distortion_coefficient',
                      'rotation' (quaternion), and 'translation'
    
    Returns:
        dict: {'D': distortion coefficients array,
               'K': 3x3 intrinsic matrix,
               'R': 3x3 rotation matrix,
               'P': 3x4 projection matrix}
    """
    
    # K - Camera Intrinsic Matrix (already in correct format)
    K = np.array(camera_params['camera_intrinsic'])
    
    # D - Distortion Coefficients
    D = np.array(camera_params['distortion_coefficient'])
    
    # R - Rotation Matrix (convert from quaternion)
    quat = camera_params['rotation']  # [w, x, y, z]
    R = quaternion_to_rotation_matrix(quat)
    
    # P - Projection Matrix
    t = np.array(camera_params['translation']).reshape(3, 1)
    Rt = np.hstack([R, t])  # [R | t] is 3x4
    P = K @ Rt  # 3x3 @ 3x4 = 3x4
    
    return {
        'D': D,
        'K': K,
        'R': R,
        'P': P
    }


def quaternion_to_rotation_matrix(quat):
    """
    Convert quaternion to 3x3 rotation matrix.
    
    Args:
        quat: Quaternion as [w, x, y, z] or [x, y, z, w]
              (function assumes [w, x, y, z] format)
    
    Returns:
        3x3 rotation matrix
    """
    w, x, y, z = quat
    
    # Normalize quaternion
    norm = np.sqrt(w**2 + x**2 + y**2 + z**2)
    w, x, y, z = w/norm, x/norm, y/norm, z/norm
    
    # Compute rotation matrix
    R = np.array([
        [1 - 2*(y**2 + z**2),     2*(x*y - w*z),     2*(x*z + w*y)],
        [    2*(x*y + w*z), 1 - 2*(x**2 + z**2),     2*(y*z - w*x)],
        [    2*(x*z - w*y),     2*(y*z + w*x), 1 - 2*(x**2 + y**2)]
    ])
    
    return R


# Example usage:
calibration_json = "/media/zl3466/新加卷1/may/sensor_calibration/sensor_calibration_highres.json"
calibration_data = json.load(open(calibration_json))
camera_data = calibration_data['mike']['FL']

result = compute_camera_matrices(camera_data)

print("K (Intrinsic Matrix):")
print(result['K'])
print("\nD (Distortion Coefficients):")
print(result['D'])
print("\nR (Rotation Matrix):")
print(result['R'])
r_flat = result['R'].flatten()
print("[" + ", ".join(f"{x:.6f}" for x in r_flat) + "]")
print("\nP (Projection Matrix):")
print(result['P'])
p_flat = result['P'].flatten()
print("[" + ", ".join(f"{x:.6f}" for x in p_flat) + "]")