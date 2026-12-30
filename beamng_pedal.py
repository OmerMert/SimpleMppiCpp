"""beamng_pedal.py - what the MPPI asks for, as the controls of BeamNG's car.

One place for the bridge (beamng_bridge.py) and the RL environment (beamng_cars.py).
Pedal: from the acceleration asked for it keeps the speed the car should have by now; the farther
the car is behind it, the more throttle. Until Log/87 it never looked at whether the car gained
speed and gave at most 32 % throttle: on a climb of 15 deg the car stopped and rolled back.
send_controls: hands steering, throttle and brake to BeamNG.
"""
PER_ACCEL = 0.0875        # throttle, or brake, per m/s^2 asked for
PER_SPEED = 0.28          # throttle per m/s the car is behind the speed it should have
MAX_THROTTLE = 0.60       # enough on 15 deg; 90 % gained nothing there (Log/87)
SPEED_BRAKE = 0.10        # at most so much of the brake comes from being faster than it should
ABOVE_TARGET = 0.5        # [m/s] the speed it should have stays below the target speed + this, or
#                           the car shoots forward when what held it lets go


class Pedal:
    def __init__(self, target_speed):
        self.top = target_speed + ABOVE_TARGET
        self.reset()

    def reset(self):
        self.speed = self.t = None             # the speed the car should have [m/s], and when

    def __call__(self, accel, v, t):
        """(throttle, brake) for the acceleration asked for [m/s^2], the car's speed v [m/s,
        negative: rolling back] and the time t [s]."""
        if self.t is None:
            self.speed, self.t = v, t
        speed = min(self.speed + accel * (t - self.t), self.top)
        self.speed, self.t = max(speed, v - SPEED_BRAKE / PER_SPEED, 0.0), t
        # The brake fades out as the car comes to a stop: held at a standstill, it makes BeamNG's
        # automatic gearbox shift to reverse (beamng_bridge.full_stop).
        u = PER_ACCEL * max(accel, -4.0 * max(v, 0.0)) + PER_SPEED * (self.speed - v)
        return min(max(u, 0.0), MAX_THROTTLE), max(-u, 0.0)


def send_controls(veh, steering, throttle, brake):
    """Give the car its controls as they are; steering -1 .. 1, + = right. beamngpy's
    vehicle.control() hands them over as a gamepad's, and BeamNG smooths a gamepad's steering:
    full lock then takes half a second (Log/88). Raises if BeamNG could not run the command."""
    veh.queue_lua_command(" ".join(
        f"input.event('{name}', {value:.5f}, FILTER_DIRECT)"
        for name, value in (("steering", steering), ("throttle", throttle), ("brake", brake))),
        response=True)
