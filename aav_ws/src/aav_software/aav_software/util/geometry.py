from __future__ import annotations
import math


class Vector2:
    def __init__(self, x: float = 0.0, y: float = 0.0) -> None:
        self.x = x
        self.y = y 

    @classmethod
    def from_mag_angle(cls, mag: float, angle: float) -> Vector2:
        return Vector2(mag * math.cos(angle), mag * math.sin(angle))

    def mag(self) -> float:
        return math.sqrt(self.x**2 + self.y**2)

    def plus(self, other: Vector2) -> Vector2:
        return Vector2(self.x + other.x, self.y + other.y)

    def minus(self, other: Vector2) -> Vector2:
        return Vector2(self.x - other.x, self.y - other.y)

    def times(self, a: float) -> Vector2:
        return Vector2(self.x * a, self.y * a)

    def dot(self, other: Vector2) -> float:
        return self.x * other.x + self.y * other.y

    def cross_mag(self, other: Vector2) -> float:
        return abs(self.x * other.y - self.y * other.x)

class Vector3:
    pass

class Quaternion:
    pass
    
class Pose:
    pass