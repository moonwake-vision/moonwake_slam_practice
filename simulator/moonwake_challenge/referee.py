"""Evaluation uses simulator time and truth only within the private domain."""
import math


class Referee:
    def __init__(self, course, distance, hold):
        self.course = course
        self.distance = distance
        self.hold = hold
        self.round = 0
        self.reset()

    def reset(self):
        self.round += 1
        self.spawn, self.yaw, self.goals = self.course.start()
        self.stage = 1
        self.start = self.last = self.since = None
        self.previous = self.spawn
        self.travel = 0.
        self.contacts = 0
        self.touching = self.stopped = False

    def collision(self, active):
        if active and not self.touching and self.goals:
            self.contacts += 1
        self.touching = active

    def update(self, now, xy, speed, angular):
        self.stopped = speed <= 0.02 and abs(angular) <= 0.05
        if not self.goals:
            return False
        if self.start is None:
            self.start = now
        if self.last is not None and (now < self.last or now - self.last > 0.5):
            self.since = None
        self.last = now
        self.travel += math.dist(self.previous, xy)
        self.previous = xy
        slot = next((i for i, pt in self.goals.items()
                     if math.dist(pt, xy) <= self.distance), None)
        if slot is None or not self.stopped:
            self.since = None
            return False
        if self.since is None or self.since[0] != slot:
            self.since = (slot, now)
        if now - self.since[1] < self.hold:
            return False
        self.since = None
        previous = self.goals.pop(slot)
        if self.stage == 1:
            self.goals = self.course.pair(previous, self.distance)
            self.stage = 2
        return True
