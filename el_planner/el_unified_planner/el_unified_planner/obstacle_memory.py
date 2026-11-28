"""Keeps detected obstacles until the car has passed them.

/perception/obstacles (tracking.py) only publishes obstacles that are in front of the
car (isInFront), so an obstacle disappears from the topic while the car is still next
to it. Without memory the corridor would reopen and pull the path back into it.
An obstacle is kept while it is ahead or alongside, and dropped once the car is past
it, or when it has not been seen for `ttl_unseen` seconds while still far ahead
(a far obstacle that is not seen any more was a false detection or was re-drawn).
No rclpy here.
"""
from dataclasses import replace


class ObstacleMemory:
    def __init__(self, track_length, match_s=0.5, match_d=0.3,
                 passed_dist=1.0, near_dist=5.0, ttl_unseen=2.0):
        self.L = track_length
        self.match_s = match_s
        self.match_d = match_d
        self.passed_dist = passed_dist
        self.near_dist = near_dist
        self.ttl_unseen = ttl_unseen
        self.items = []  # [RawObstacle, last_seen_time]

    def _rel(self, s, s_ref):
        return (s - s_ref + 0.5 * self.L) % self.L - 0.5 * self.L

    def update(self, detections, car_s, now):
        for det in detections:
            for it in self.items:
                if abs(self._rel(det.s_center, it[0].s_center)) < self.match_s and \
                        abs(det.d_center - it[0].d_center) < self.match_d:
                    it[0], it[1] = replace(det), now
                    break
            else:
                self.items.append([replace(det), now])
        kept = []
        for it in self.items:
            rel = self._rel(it[0].s_center, car_s)
            if rel < -self.passed_dist:
                continue                      # passed
            if now - it[1] > self.ttl_unseen and rel > self.near_dist:
                continue                      # far ahead and not confirmed any more
            kept.append(it)
        self.items = kept
        return [it[0] for it in self.items]
