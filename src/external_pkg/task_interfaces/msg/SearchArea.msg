# Select GPS (legacy) or SLAM map ENU coordinates for the rectangle center.
uint8 COORDINATE_GPS=0
uint8 COORDINATE_ENU=1
uint8 coordinate_mode
# GPS center used when coordinate_mode is COORDINATE_GPS.
sensor_msgs/NavSatFix center
# Map-frame center used when coordinate_mode is COORDINATE_ENU.
geometry_msgs/Point center_enu
# Dimensions in meters; yaw_deg is counterclockwise from map-frame east.
float64 length_m
float64 width_m
float64 yaw_deg
