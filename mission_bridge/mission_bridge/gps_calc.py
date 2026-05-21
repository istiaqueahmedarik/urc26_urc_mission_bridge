import math

def gps_to_odometry(lat_start, lon_start, alt_start,  # Starting GPS (robot position)
                     lat_goal, lon_goal, alt_goal,     # Goal GPS (destination)
                     theta):                           # Heading from North (clockwise, radians)
    """
    Convert GPS destination to robot's body frame coordinates.
    
    Coordinate System (ROS 2 REP 103 / ZED ROS 2 Wrapper):
        +X = Forward (where rover points)
        +Y = Left
        +Z = Up
    
    Args:
        lat_start, lon_start, alt_start: Starting GPS position (degrees, meters)
        lat_goal, lon_goal, alt_goal: Goal GPS position (degrees, meters)
        theta: Heading from North, clockwise positive (radians)
               0 = North, π/2 = East, π = South, 3π/2 = West
    
    Returns:
        (x_goal, y_goal, z_goal): Goal position in robot's body frame (meters)
    """
    
    # WGS84 ellipsoid radii (meters)
    R_east = 6378137.0      # Equatorial radius (for longitude)
    R_north = 6356752.3142  # Polar radius (for latitude)
    
    # Convert starting latitude to radians (for longitude scaling)
    lat_start_rad = math.radians(lat_start)
    
    # GPS displacement in degrees
    delta_lat = lat_goal - lat_start
    delta_lon = lon_goal - lon_start
    delta_alt = alt_goal - alt_start
    
    # Convert to ENU (East-North-Up) meters
    East = math.radians(delta_lon) * R_east * math.cos(lat_start_rad)
    North = math.radians(delta_lat) * R_north
    Up = delta_alt
    
    # Rotate from ENU to body frame (X=Forward, Y=Left, Z=Up)
    # Forward vector in ENU: (sin(theta), cos(theta))
    # Left vector in ENU: (-cos(theta), sin(theta))
    x_goal = East * math.sin(theta) + North * math.cos(theta)
    y_goal = North * math.sin(theta) - East * math.cos(theta)
    z_goal = Up
    
    return x_goal, y_goal, z_goal