"""The steady state of a climb (or descent) at a set pitch angle, for the engine page's SEP plot (Leo, 2026-12-10).

The state: the nose held `pitch` degrees above the horizon, no angular rates, no sideslip, the flight path straight.
It is the level-flight point solve's own state with gravity turned: the same unknowns (angle of attack, the small bank
that carries the side force, the three controls, the wing history, the propulsion), the same equations, the same
admission checks. Only two things of a point differ, both set here and nowhere in the solver's own modules:

* the direction of gravity in the aircraft's axes. In level flight it is normal to the velocity; here the velocity
  climbs at the path angle gamma, where sin(pitch) = cos(alpha) sin(gamma) + sin(alpha) cos(bank) cos(gamma) (wings
  level: gamma = pitch - alpha). The force normal to the path then carries weight x cos(gamma). gamma depends on the
  angle of attack being solved for, so it is part of the residual: the solve's own Newton steps close it, with no outer
  loop around the solve.
* the game step that reports SEP and checks that the path stays straight. It is taken from the climbing velocity and
  the pitched attitude: SEP is its gain of energy height per second, as in level flight, and the check 'vertical step
  did not close' reads the velocity normal to the path instead of the vertical one (the same thing at gamma 0).

Above 9,900 m the game takes speed off an ascending aircraft (kinematics.altitude_velocity_correction: the upward
velocity loses `rate` m/s every second, up to 3 m/s2 at 16 km). A climb is ascending, so a steady one carries that
as well: gravity counts (1 + rate / g) times, normal to the path and along it, and SEP, read from the step, has it.

Everything runs through the chart's Python solve (the compiled point solver has the level geometry built in).
"""
import math

import numpy as np

from body_dynamics import G
from component_assembly import f32
from em_operating import flight_condition
from em_solver import TrimSolver, turn_direction
from em_stationary_baseline import BaselineSolver
from kinematics import airborne_step, altitude_velocity_correction

PITCH_RANGE = (-30., 90.)   # degrees the page offers


def path_angle(pitch_deg, alpha_deg, bank_deg=0.):
    """The flight path's angle above the horizon (radians) with the nose `pitch_deg` above it, at this angle of attack
    and bank about the velocity, no sideslip: sin(pitch) = cos(alpha) sin(gamma) + sin(alpha) cos(bank) cos(gamma)."""
    alpha, bank = math.radians(alpha_deg), math.radians(bank_deg)
    a, b = math.cos(alpha), math.sin(alpha) * math.cos(bank)
    return math.asin(max(-1., min(1., math.sin(math.radians(pitch_deg)) / math.hypot(a, b)))) - math.atan2(b, a)


def gravity_factor(height, ascending, dt):
    """How many times gravity counts for an aircraft ending its step at `height`: 1, or above 9,900 m while it ascends
    1 + rate / g with the game's `rate` there (altitude_velocity_correction takes rate x dt off the upward velocity)."""
    if not ascending:return 1.
    return 1. - (altitude_velocity_correction(height, 1., dt) - 1.) / (float(G) * float(dt))


def pitched(quaternion, gamma):
    """A level attitude (x, y, z, w) turned nose up by gamma about the world's lateral axis, in the game's binary32."""
    s, c = math.sin(gamma * .5), math.cos(gamma * .5)
    x, y, z, w = map(float, quaternion)
    return [f32(c * x - s * y), f32(c * y + s * x), f32(c * z + s * w), f32(c * w - s * z)]


def condition(self, speed, load, x):
    """em_operating.flight_condition of the climb: the level condition's body velocity, air and (zero) rates, with the
    world's up in aircraft axes (times the gravity factor) and the pitched attitude."""
    if self.sideslip_attitude_deg != 0.:raise ValueError('The climb state has no sideslip')
    velocity, air, geometry, dt = flight_condition(self, speed, 1., x)
    gamma = path_angle(self.climb_pitch_deg, x[0], turn_direction(self.config) * x[1])
    sg, cg = math.sin(gamma), math.cos(gamma)
    factor = gravity_factor(self.config['altitude_m'] + speed * sg * float(self.dt), sg > 0., self.dt)
    level_up = geometry['up']
    geometry = dict(geometry, up=factor * (sg * geometry['forward'] + cg * level_up), level_up=level_up,
                    quaternion=pitched(geometry['quaternion'], gamma), path_angle=gamma, gravity_factor=factor)
    return velocity, air, geometry, dt


def report(self, value):
    """em_operating.complete_reporting of the climb: the game step from the climbing velocity and pitched attitude.
    `ps` is its gain of energy height per second; `kinematic.velocity` is given along the path, normal to it (what
    'vertical step did not close' reads) and sideways, with the step's own world velocity beside it."""
    kinematic = value.get('kinematic')
    if kinematic is not None and 'world_velocity' in kinematic:return value
    speed, geometry, r = value['speed'], value['geometry'], value['result']
    gamma = geometry['path_angle'];sg, cg = math.sin(gamma), math.cos(gamma)
    height = self.config['altitude_m']
    force = np.asarray(r['force'])
    kinematic = airborne_step([0., height, 0.], [speed * cg, speed * sg, 0.], geometry['quaternion'], r['omega_for_flow'],
                              r['force'], r['stored_moment'], self.mass['mass'], self.mass['inertia'], self.dt)
    vy = kinematic['velocity'][1]
    kinematic['velocity'][1] = altitude_velocity_correction(kinematic['position'][1], vy, self.dt)
    world = list(kinematic['velocity'])
    ps = ((kinematic['position'][1] - height) + (sum(v * v for v in world) - speed * speed) / (2 * float(G))) / self.dt
    kinematic.update(world_velocity=world, velocity=[world[0] * cg + world[1] * sg, world[1] * cg - world[0] * sg, world[2]])
    value.update(ps=ps, ps_continuous=float(force.dot(geometry['forward']) * speed / self.weight), kinematic=kinematic,
                 altitude_correction=world[1] != vy, search_only=False)
    return value


class ClimbCore(TrimSolver):
    """The solver's evaluator with the climb's flight condition and game step."""

    def operating_point(self, speed, load, x, *args, **kwargs):
        cache = kwargs.get('_evaluation_cache')
        if cache is None:cache = kwargs['_evaluation_cache'] = {}
        if 'flight' not in cache:cache['flight'] = condition(self, speed, load, x)
        value = TrimSolver.operating_point(self, speed, load, x, *args, **kwargs)
        # a call that reports took the level step on its way out
        if value.get('kinematic') is not None:report(self, value)
        return value

    complete_reporting = report

    def initial_guess(self, speed, load):
        return climb_guess(self, speed)


def climb_guess(self, speed):
    """TrimSolver.initial_guess for the climb: the linear lift line's angle of attack for weight x cos(gamma), wings
    level, controls neutral."""
    guess = TrimSolver.initial_guess(self, speed, 1.)
    twice = TrimSolver.initial_guess(self, speed, 2.)
    slope = twice[0] - guess[0]   # degrees of angle of attack per weight carried (0 where the guess is clipped)
    alpha = guess[0]
    for _ in range(40):
        target = guess[0] + slope * (math.cos(path_angle(self.climb_pitch_deg, alpha)) - 1.)
        if abs(target - alpha) < 1e-9:break
        alpha += .5 * (target - alpha)
    return [alpha, 0., 0., 0., 0.]


class ClimbSolver(BaselineSolver):
    """The EM chart's solver for a climb at chart.climb_pitch_deg; solve(speed_kmh, 1., initial) is a point of it."""
    climbing = True   # engine_performance.level_row: the point is a climb's
    climb_pitch_deg = 0.

    def core(self):
        core = BaselineSolver.core(self)
        core.__class__ = ClimbCore
        return core

    def initial_guess(self, speed, load):
        return climb_guess(self, speed)


def climbing(chart, pitch_deg):
    """A level chart (a BaselineSolver, built as the engine page builds its level-flight solver) made the climb chart
    at this pitch angle. The compiled loop is taken off: the climb runs through the Python solve."""
    import em_march_native
    if not PITCH_RANGE[0] <= pitch_deg <= PITCH_RANGE[1]:raise ValueError('Pitch angle out of range')
    em_march_native.detach(chart)
    chart.__class__ = ClimbSolver
    chart.climb_pitch_deg = float(pitch_deg)
    return chart


def climb_fields(chart, point):
    """What the page shows of a solved climb point besides its level-flight fields: the path angle, the climb rate
    V sin(gamma) and the acceleration along the path g (SEP - climb rate) / V."""
    speed = point['speed_kmh'] / 3.6
    gamma = path_angle(chart.climb_pitch_deg, point['alpha_deg'], turn_direction(chart.config) * point['bank_deg'])
    climb = speed * math.sin(gamma)
    return dict(path_deg=math.degrees(gamma), climb_mps=climb,
                accel_mps2=float(G) * (point['ps_mps'] - climb) / speed if speed > 0. else None)
