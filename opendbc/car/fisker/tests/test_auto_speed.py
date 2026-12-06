"""
Auto set speed is held off at highway speed (auto_speed.AutoSpeedHold): no speed-limit sign the Hydra's camera reads
changes the ACC set speed while the set speed or the car is at or above 100 km/h.
"""
import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.fisker.auto_speed import AutoSpeedHold
from opendbc.car.fisker.interface import CarInterface
from opendbc.car.fisker.values import CANBUS, CAR, DBC
from opendbc.sunnypilot.car.fisker.values_ext import FiskerFlagsSP

K = CV.KPH_TO_MS


class TestAutoSpeedHold(unittest.TestCase):
  def _run(self, hold, steps):
    return [hold.update(s * K, v * K, sign * K) for s, v, sign in steps]

  def test_held_at_and_above_100(self):
    hold = AutoSpeedHold()
    # set speed, speed, sign (km/h)
    self.assertEqual(self._run(hold, [(90, 90, 90), (100, 95, 90), (100, 101, 50), (120, 115, 50)]), [False, True, True, True])
    # set 120 behind a slow car: still the highway
    self.assertEqual(self._run(AutoSpeedHold(), [(120, 70, 100)]), [True])
    # overtaking past 100 on a 90 road
    self.assertEqual(self._run(AutoSpeedHold(), [(90, 103, 90)]), [True])

  def test_handed_back_below_95_only_where_it_cant_move_the_set_speed(self):
    hold = AutoSpeedHold()
    self._run(hold, [(120, 120, 100)])
    # 98 km/h: not yet
    self.assertEqual(self._run(hold, [(100, 98, 100)]), [True])
    # sign equal to the set speed, or none: back on
    self.assertEqual(self._run(hold, [(99, 92, 100)]), [False])
    hold = AutoSpeedHold()
    self._run(hold, [(120, 120, 100)])
    self.assertEqual(self._run(hold, [(70, 80, 0)]), [False])

  def test_off_ramp_set_speed_not_pulled_back_up(self):
    hold = AutoSpeedHold()
    self._run(hold, [(120, 120, 120)])
    # the driver rolls to 80 leaving the highway; the camera still holds 120
    self.assertEqual(self._run(hold, [(80, 110, 120), (80, 94, 120), (80, 70, 120)]), [True, True, True])
    self.assertEqual(self._run(hold, [(80, 70, 70)]), [False])

  def test_acc_without_set_speed_needs_no_sign_or_a_new_one(self):
    hold = AutoSpeedHold()
    self._run(hold, [(120, 120, 100), (120, 120, 50)])
    self.assertEqual(self._run(hold, [(0, 90, 50)] * 3), [True] * 3)
    self.assertEqual(self._run(hold, [(0, 90, 70)]), [False])

  def test_highway_misread_kept_off_until_a_new_sign(self):
    hold = AutoSpeedHold()
    self._run(hold, [(120, 120, 100), (120, 120, 50)])   # misread 50 at 120: ignored
    # off the highway at 80 with the camera still holding the 50: stays off
    self.assertEqual(self._run(hold, [(80, 85, 50)] * 20), [True] * 20)
    # the next sign hands it back, whatever it says
    self.assertEqual(self._run(hold, [(80, 85, 70)]), [False])

  def test_hold_not_ended_by_slowing_alone(self):
    hold = AutoSpeedHold()
    self._run(hold, [(120, 120, 100)])
    # set speed still 120: slowing for traffic doesn't hand it back
    self.assertEqual(self._run(hold, [(120, 40, 100)] * 5), [True] * 5)


class TestAutoSpeedInTheCopy(unittest.TestCase):
  def _auto_speed_bit(self, set_kph, v_kph, flags=0):
    CP = CarInterface.get_non_essential_params(CAR.FISKER_OCEAN)
    CP_SP = CarInterface.get_non_essential_params_sp(CP, CAR.FISKER_OCEAN)
    CP_SP.flags |= flags
    CI = CarInterface(CP, CP_SP)
    CI.CS.icc_52a_seen = True
    CI.CS.icc_52a_alive = 1
    CI.CS.icc_52a_values = {"ICC_0x52ACheckSum": 0, "ICC_0x52AAliveCounter": 1}
    CI.CS.out.cruiseState.speed = set_kph * K
    CI.CS.out.vEgo = v_kph * K
    _, can_sends = CI.apply(structs.CarControl().as_reader(), structs.CarControlSP(), 0)
    data = next(d for addr, d, _ in can_sends if addr == 0x52A)
    return (data[4] >> 3) & 1   # ICCACCAutoSpdSts 35|1

  def test_off_at_highway_speed(self):
    self.assertEqual(self._auto_speed_bit(80, 80), 1)
    self.assertEqual(self._auto_speed_bit(110, 108), 0)
    self.assertEqual(self._auto_speed_bit(80, 80, FiskerFlagsSP.ACC_AUTO_SPEED_OFF.value), 0)


class TestCameraSign(unittest.TestCase):
  def test_parsed_in_its_unit(self):
    CP = CarInterface.get_non_essential_params(CAR.FISKER_OCEAN)
    CP_SP = CarInterface.get_non_essential_params_sp(CP, CAR.FISKER_OCEAN)
    CI = CarInterface(CP, CP_SP)
    packer = CANPacker(DBC[CAR.FISKER_OCEAN][Bus.pt])
    for sign, mph, want in ((50, 0, 50 * K), (30, 1, 30 * CV.MPH_TO_MS), (0, 0, 0.0), (255, 0, 0.0)):
      msg = packer.make_can_msg("ADAS_0x311", CANBUS.cam, {"ADAS_TSRSpeedLimit": sign, "ADAS_SpeedLimitUnit": mph})
      CI.update([(0, [msg])])
      self.assertAlmostEqual(CI.CS.tsr_speed_limit, want, places=4)


if __name__ == "__main__":
  unittest.main()
