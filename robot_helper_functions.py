# Some useful functions to help control robots
# NJW

# Required libraries
import numpy as np
import math



def euler_from_quaternion(quaternion):
    """
    Converts quaternion (w in last place) to euler roll, pitch, yaw
    quaternion = [x, y, z, w]
    """
    x = quaternion.x
    y = quaternion.y
    z = quaternion.z
    w = quaternion.w

    sinr_cosp = 2 * (w * x + y * z)
    cosr_cosp = 1 - 2 * (x * x + y * y)
    roll = np.arctan2(sinr_cosp, cosr_cosp)

    sinp = 2 * (w * y - z * x)
    pitch = np.arcsin(sinp)

    siny_cosp = 2 * (w * z + x * y)
    cosy_cosp = 1 - 2 * (y * y + z * z)
    yaw = np.arctan2(siny_cosp, cosy_cosp)

    return roll, pitch, yaw




def normalize_angle(angle):
    """
    When you rotate your turtlebot and look at the YAW (the z axis), you'll see 
    that the values range between -pi and pi. If you create new angles, you can normalize them
    to this range using the following code (which expects radians as an argument)
    """
    return (angle +math.pi) % (2 * math.pi) - math.pi


# to deal with rotation in the range -pi to pi
# Let's say you want to rotate 45 degrees, you could
# (a) find out what the new orientation SHOULD be from your current orientation (say plus or minus 45 degrees)
# (b) NORMALIZE that new angle in the range -pi to pi
# (c) take the difference between the target orientation and the current orientation - call it something like the offset
# (d) normalize that?
# (e) while that offset is larger than some tolerance values (say, 0.01)
# (f) turn the robot
# (g) RECALCULATE the current offset (take the new orientation of the robot away from the target)






      