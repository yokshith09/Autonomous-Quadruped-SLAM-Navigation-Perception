"""Keep the LIMO moving when planning fails: a recovery ladder in the style of Nav2's recovery behaviours
(clear costmap -> spin -> give up on the goal; no back-up: the LIMO's lidar is blind behind it, and backing up hit a
chair leg in the mock on 16 Dec), triggered by lack of progress, not by any one agent.

Why (run limo_20261216_144914): false obstacle cells on floor the robot had already driven over left it a 1.7 m2
pocket of reachable floor; every target was "unreachable" and the robot turned on the spot for 90 s. Nothing in the
agents noticed that it was not moving. This watches the measured position only.

Pure Python; ros2_main.py executes the actions.
"""
import math

STALL_S = 10.0        # no 0.25 m of progress for this long -> next rung
PROGRESS_M = 0.25
SPIN_S = 9.0          # at SPIN_W: about one full turn, so the lidar sees all round again
SPIN_W = 0.7
LADDER = ("clear", "spin", "return")


class Recovery:
    def __init__(self):
        self.anchor = None          # (x, y, t) where progress was last measured
        self.rung = 0               # next rung to use
        self.action, self.action_end = None, 0.0
        self.log = []               # (t, action) for summary.json
        self.fired = None           # the rung started on the last step() call, else None

    def step(self, t, x, y, active=True):
        """-> the action to run now: None (agents drive), "clear" (one-shot), "spin" (timed) or "return"."""
        self.fired = None
        if self.action == "spin" and t < self.action_end:
            return self.action
        if self.action == "spin":
            self.action = None
            self.anchor = (x, y, t)         # give the agents a fresh STALL_S after a manoeuvre
        if not active:
            self.anchor = (x, y, t)
            return None
        if self.anchor is None or math.hypot(x - self.anchor[0], y - self.anchor[1]) >= PROGRESS_M:
            if self.anchor is not None and math.hypot(x - self.anchor[0], y - self.anchor[1]) >= PROGRESS_M:
                self.rung = 0               # real progress: start the ladder from the bottom next time
            self.anchor = (x, y, t)
            return None
        if t - self.anchor[2] < STALL_S:
            return None
        act = LADDER[self.rung % len(LADDER)]   # after "return", start again from "clear" (mock 16 Dec: repeating
                                                # "return" every 10 s left the robot stalled for 110 s)
        self.rung += 1
        self.log.append((round(t, 1), act))
        self.fired = act
        self.anchor = (x, y, t)
        if act == "spin":
            self.action, self.action_end = act, t + SPIN_S
        else:
            self.action = None
        return act
