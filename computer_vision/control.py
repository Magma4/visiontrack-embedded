"""Image-space error only; the STM32 will own the motor controller."""
from config import DEADBAND


def image_error(center, width, height, deadband=DEADBAND):
    if width <= 0 or height <= 0:
        raise ValueError('Invalid image size')
    x = (center[0]-width/2)/(width/2)
    y = (center[1]-height/2)/(height/2)
    def axis(value):
        value = max(-1., min(1., value))
        return 0. if abs(value) <= deadband else value
    return axis(x), axis(y)
