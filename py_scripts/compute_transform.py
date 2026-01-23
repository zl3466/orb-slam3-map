import numpy as np
import json

def quaternion_to_rotation_matrix(quat):
    """
    Convert quaternion to 3x3 rotation matrix.
    
    Args:
        quat: Quaternion as [w, x, y, z]
    
    Returns:
        3x3 rotation matrix
    """
    w, x, y, z = quat
    
    # Normalize quaternion
    norm = np.sqrt(w**2 + x**2 + y**2 + z**2)
    if norm < 1e-10:
        raise ValueError("Quaternion norm is too small, cannot normalize")
    w, x, y, z = w/norm, x/norm, y/norm, z/norm
    
    # Compute rotation matrix
    R = np.array([
        [1 - 2*(y**2 + z**2),     2*(x*y - w*z),     2*(x*z + w*y)],
        [    2*(x*y + w*z), 1 - 2*(x**2 + z**2),     2*(y*z - w*x)],
        [    2*(x*z - w*y),     2*(y*z + w*x), 1 - 2*(x**2 + y**2)]
    ])
    
    return R


def dict_to_transform_matrix(sensor_transform):
    """
    Convert sensor transformation dict to 4x4 homogeneous transformation matrix.
    
    Args:
        sensor_transform: Dictionary with 'translation' and 'rotation' keys
            - translation: [x, y, z]
            - rotation: [w, x, y, z] quaternion
    
    Returns:
        4x4 homogeneous transformation matrix
    """
    # Extract translation
    t = np.array(sensor_transform['translation']).reshape(3, 1)
    
    # Convert quaternion to rotation matrix
    R = quaternion_to_rotation_matrix(sensor_transform['rotation'])
    
    # Build 4x4 homogeneous transformation matrix
    T = np.vstack([
        np.hstack([R, t]),
        [0, 0, 0, 1]
    ])
    
    return T


def compute_transform(sensor1_transform, sensor2_transform):
    """
    Compute the 4x4 transformation matrix from sensor1 to sensor2.
    
    Args:
        sensor1_transform: Dictionary with 'translation' and 'rotation' keys for sensor1
        sensor2_transform: Dictionary with 'translation' and 'rotation' keys for sensor2
    
    Returns:
        4x4 transformation matrix from sensor1 frame to sensor2 frame
    
    The returned transformation T satisfies:
        point_in_sensor2_frame = T @ point_in_sensor1_frame
    """
    # Convert both sensor transformations to 4x4 matrices
    T1 = dict_to_transform_matrix(sensor1_transform)
    T2 = dict_to_transform_matrix(sensor2_transform)
    
    # Compute relative transformation: T_s1_to_s2 = inv(T1) @ T2
    # This transforms a point from sensor1's frame to sensor2's frame
    T_s1_to_s2 = np.linalg.inv(T1) @ T2
    
    return T_s1_to_s2


# Example usage
if __name__ == "__main__":
    calibration_json = "/media/zl3466/新加卷1/may/sensor_calibration/sensor_calibration_highres.json"
    calibration_data = json.load(open(calibration_json))
    cam_fl = calibration_data['mike']['FL']
    cam_fl_cal = {"translation": cam_fl['translation'], "rotation": cam_fl['rotation']}
    imu_cal = calibration_data['mike']['imu']
    
    # Compute transformation matrix
    T = compute_transform(cam_fl_cal, imu_cal)
    
    print("Transformation matrix from sensor1 to sensor2:")
    print(T)
    print("\nFormatted output:")
    print("[")
    for row in T:
        print("  [" + ", ".join(f"{x:.10f}" for x in row) + "]")
    print("]")
