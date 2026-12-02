from .geometry import Vector2, Pose

def geolocate(target_2d: Vector2, fov: Vector2, drone_to_camera: Pose, altitude: float) -> Pose | None:
    """
    Project a camera space position (detected object) into the ground

    Args:
        target_2d (Point2D):    The normalized (0..1, origin in top-left) camera space position of the object
        fov (Vector2):          The fov of the camera (in radians). X is horizontal, Y is vertical
        drone_to_camera (Pose): The location of the camera relative to the origin of the drone
        altitude (float):       The altitude of the drone (in meters) when the object was detected

    Returns:
        Pose:   The location of the projected object relative to the drone (in meters)
    """

    return None

