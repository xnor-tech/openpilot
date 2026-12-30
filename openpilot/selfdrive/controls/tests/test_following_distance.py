import itertools
from openpilot.common.test import OpenpilotTestCase
from openpilot.common.parameterized import parameterized_class

from openpilot.cereal import log

from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import get_safe_obstacle_distance, get_stopped_equivalence_factor, get_T_FOLLOW
from openpilot.selfdrive.test.longitudinal_maneuvers.maneuver import Maneuver


def desired_follow_distance(v_ego, v_lead, t_follow=None):
  if t_follow is None:
    t_follow = get_T_FOLLOW()
  return get_safe_obstacle_distance(v_ego, t_follow) - get_stopped_equivalence_factor(v_lead)

def run_following_distance_simulation(v_lead, t_end=100.0, personality=0, distance_setting=0):
  man = Maneuver(
    '',
    duration=t_end,
    initial_speed=float(v_lead),
    lead_relevancy=True,
    initial_distance_lead=100,
    speed_lead_values=[v_lead],
    breakpoints=[0.],
    personality=personality,
    distance_setting=distance_setting,
  )
  valid, output = man.evaluate()
  assert valid
  return output[-1,2] - output[-1,1]


@parameterized_class(("personality", "speed"), itertools.product(
                      [log.LongitudinalPersonality.relaxed, # personality
                       log.LongitudinalPersonality.standard,
                       log.LongitudinalPersonality.aggressive],
                      [0,10,35])) # speed
class TestFollowingDistance(OpenpilotTestCase):
  personality: int
  speed: int

  def test_following_distance(self):
    v_lead = float(self.speed)
    simulation_steady_state = run_following_distance_simulation(v_lead, personality=self.personality)
    correct_steady_state = desired_follow_distance(v_lead, v_lead, get_T_FOLLOW(self.personality))
    abs_err_margin = 0.5 if v_lead > 0.0 else 1.15
    self.assertAlmostEqual(simulation_steady_state, correct_steady_state,
                           delta=0.2 * correct_steady_state + abs_err_margin)


class TestDistanceSetting(OpenpilotTestCase):
  def test_distance_setting(self):
    v_lead = 25.0
    # the setting wins over the personality
    for personality, setting in ((log.LongitudinalPersonality.standard, 1), (log.LongitudinalPersonality.aggressive, 4),
                                 (log.LongitudinalPersonality.relaxed, 7)):
      with self.subTest(personality=personality, setting=setting):
        distance = run_following_distance_simulation(v_lead, personality=personality, distance_setting=setting)
        self.assertAlmostEqual(distance, desired_follow_distance(v_lead, v_lead, get_T_FOLLOW(personality, setting)), delta=2.0)

  def test_no_distance_setting(self):
    self.assertEqual(get_T_FOLLOW(log.LongitudinalPersonality.standard, 0), get_T_FOLLOW(log.LongitudinalPersonality.standard))
    self.assertEqual(get_T_FOLLOW(log.LongitudinalPersonality.aggressive, 0), get_T_FOLLOW(log.LongitudinalPersonality.aggressive))
