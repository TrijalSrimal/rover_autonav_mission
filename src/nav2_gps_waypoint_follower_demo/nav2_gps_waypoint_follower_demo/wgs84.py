#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import math
import random
from geometry_msgs.msg import Point
from sensor_msgs.msg import NavSatFix
from rclpy.clock import Clock
from my_custom_msgs.msg import PositionMsg
from builtin_interfaces.msg import Time

class EnuToWgs84Converter(Node):

    def __init__(self):
        super().__init__('enu_to_wgs84_converter')

        # Declare parameters for the reference point in WGS84
        self.declare_parameter('ref_lat', 0.0)
        self.declare_parameter('ref_lon', 0.0)
        self.declare_parameter('ref_alt', 0.0)

        self.ref_lat = 1.292493
        self.ref_lon = 103.773539
        self.ref_alt = 30.0

        # Convert the reference point to ECEF coordinates
        self.ref_ecef = self.geodetic_to_ecef(self.ref_lat, self.ref_lon, self.ref_alt)

        # Subscribe to ENU coordinates
        self.subscription = self.create_subscription(
            PositionMsg,
            '/enu_coords',
            self.listener_callback,
            10)
        
        # Publish WGS84 coordinates
        self.publisher_ = self.create_publisher(
            NavSatFix,
            '/gps/fix',
            10)
        
        self.get_logger().info('EnuToWgs84Converter node has been started.')


    def listener_callback(self, msg):
        # Extract ENU coordinates
        east = msg.x
        north = msg.y
        up = msg.z
        time_msg = Time()

        # Extract the integer part for seconds
        time_msg.sec = int(msg.timestamp)

        # Extract the fractional part and convert it to nanoseconds
        time_msg.nanosec = int((msg.timestamp - time_msg.sec) * 1e9)

        # Convert ENU to ECEF
        x, y, z = self.enu_to_ecef(east, north, up)

        # Convert ECEF to geodetic coordinates (latitude, longitude, altitude)
        lat, lon, alt = self.ecef_to_geodetic(x, y, z)

        # Create NavSatFix message
        navsat_msg = NavSatFix()
        navsat_msg.header.stamp = time_msg
        navsat_msg.header.frame_id = "zed_camera_link"
        navsat_msg.latitude = lat
        navsat_msg.longitude = lon
        navsat_msg.altitude = alt
        navsat_msg.status.service = 1
        navsat_msg.position_covariance = [random.uniform(0.0001, 0.0005), 0.0, 0.0, 0.0, random.uniform(0.0001, 0.0005), 0.0, 0.0, 0.0, random.uniform(0.0001, 0.0005)]  # Dummy covariance (variance)
        navsat_msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN

        # Publish WGS84 coordinates
        self.publisher_.publish(navsat_msg)

    def geodetic_to_ecef(self, lat, lon, h):
        # Convert geodetic coordinates to ECEF
        lat_rad = math.radians(lat)
        lon_rad = math.radians(lon)

        a = 6378137.0  # WGS84 semi-major axis
        f = 1 / 298.257223563  # WGS84 flattening
        e_sq = f * (2 - f)  # Square of eccentricity

        N = a / math.sqrt(1 - e_sq * math.sin(lat_rad)**2)

        x = (N + h) * math.cos(lat_rad) * math.cos(lon_rad)
        y = (N + h) * math.cos(lat_rad) * math.sin(lon_rad)
        z = (N * (1 - e_sq) + h) * math.sin(lat_rad)

        return x, y, z

    def enu_to_ecef(self, east, north, up):
        # Convert ENU coordinates to ECEF coordinates
        lat0 = math.radians(self.ref_lat)
        lon0 = math.radians(self.ref_lon)

        x0, y0, z0 = self.ref_ecef

        # Rotation matrix from ENU to ECEF
        sin_lat = math.sin(lat0)
        cos_lat = math.cos(lat0)
        sin_lon = math.sin(lon0)
        cos_lon = math.cos(lon0)

        t = [
            [-sin_lon, -sin_lat * cos_lon,  cos_lat * cos_lon],
            [ cos_lon, -sin_lat * sin_lon,  cos_lat * sin_lon],
            [      0.0,          cos_lat,           sin_lat]
        ]

        dx = t[0][0]*east + t[0][1]*north + t[0][2]*up
        dy = t[1][0]*east + t[1][1]*north + t[1][2]*up
        dz = t[2][0]*east + t[2][1]*north + t[2][2]*up

        x = x0 + dx
        y = y0 + dy
        z = z0 + dz

        return x, y, z

    def ecef_to_geodetic(self, x, y, z):
        # Convert ECEF coordinates to geodetic coordinates
        a = 6378137.0  # WGS84 semi-major axis
        f = 1 / 298.257223563  # WGS84 flattening
        b = a * (1 - f)  # Semi-minor axis
        e_sq = f * (2 - f)
        e_prime_sq = e_sq / (1 - e_sq)

        p = math.sqrt(x**2 + y**2)
        theta = math.atan2(z * a, p * b)

        sin_theta = math.sin(theta)
        cos_theta = math.cos(theta)

        lat = math.atan2(
            z + e_prime_sq * b * sin_theta**3,
            p - e_sq * a * cos_theta**3
        )
        lon = math.atan2(y, x)
        N = a / math.sqrt(1 - e_sq * math.sin(lat)**2)
        alt = p / math.cos(lat) - N

        lat_deg = math.degrees(lat)
        lon_deg = math.degrees(lon)

        return lat_deg, lon_deg, alt

def main(args=None):
    rclpy.init(args=args)
    node = EnuToWgs84Converter()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
