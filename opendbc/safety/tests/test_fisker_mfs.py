#!/usr/bin/env python3
"""
Panda-side fix-ups of the steering-wheel buttons (MFS_0x514, bus 0 -> ADAS).

East-as-cancel:
The car ignores MFS_RiBtnEast while ACC is engaged, and North cancels ACC. A press of East that
starts while cruise and sunnypilot's MADS are both engaged is forwarded to the ADAS as a North press
for as long as it is held. With MADS off it passes untouched (sunnypilot adds steering).

South: a short press is the ADAS's follow-distance button, a long press sunnypilot's steering toggle.
The ADAS only sees a press once it has ended short, replayed frame for frame after release.

Right roller press: with ACC Active or Override it sets ACC to the dash speed, sent to the ADAS as roller
steps (1 unit = 1, 2 units = to the next multiple of 5) checked against the set speed it shows back.
"""

import unittest
from opendbc.car.structs import CarParams
from opendbc.car.fisker.fiskercan import fisker_plain_checksum
from opendbc.safety.tests.libsafety import libsafety_py

ACC_STANDBY, ACC_ACTIVE, ACC_OVERRIDE = 2, 3, 4


def _0x514(east=0, north=0, south=0, up=0, dn=0, press=0, alive=3):
  d = bytearray(8)
  d[1] = (alive & 0x0F) << 4
  d[2] = 0x11                                    # left-side buttons: untouched
  d[3] = (north & 0x03) << 5
  d[4] = ((east & 0x03) << 4) | (south & 0x03)
  d[5] = ((press & 0x03) << 6) | ((dn & 0x07) << 3) | (up & 0x07)
  d[6] = 0x40
  d[0] = fisker_plain_checksum(0x514, bytes(d))
  return bytes(d)


def _buttons(d):
  return {"east": (d[4] >> 4) & 3, "north": (d[3] >> 5) & 3, "south": d[4] & 3}


def _roller(d):
  return {"up": d[5] & 7, "dn": (d[5] >> 3) & 7, "press": (d[5] >> 6) & 3}


class TestFiskerMfs(unittest.TestCase):
  def setUp(self):
    self.safety = libsafety_py.libsafety
    self.safety.set_safety_hooks(CarParams.SafetyModel.fisker, 0)
    self.safety.init_tests()

  def _acc(self, state):
    d = bytearray(8)
    d[4] = state & 0x0F
    self.safety.safety_rx_hook(libsafety_py.make_CANPacket(0x313, 2, bytes(d)))

  def _mads(self, engaged):
    self.safety.set_heartbeat_engaged_mads(engaged)

  def _fwd(self, d, bus=0):
    pkt = libsafety_py.make_CANPacket(0x514, bus, d)
    self.assertTrue(self.safety.safety_fwd_modify_hook(pkt))
    out = bytes(pkt.data[0:8])
    self.assertEqual(out[0], fisker_plain_checksum(0x514, out), "checksum must stay valid")
    return out

  def test_east_engages_from_standby_untouched(self):
    self._acc(ACC_STANDBY)
    for east in (0, 1, 1, 2, 0):
      d = _0x514(east=east)
      self.assertEqual(self._fwd(d), d)

  def test_east_while_engaged_is_north(self):
    self._acc(ACC_ACTIVE)
    self._mads(True)
    self.assertEqual(self._fwd(_0x514()), _0x514())
    for east in (1, 1, 2):
      out = self._fwd(_0x514(east=east))
      self.assertEqual(_buttons(out), {"east": 0, "north": 1, "south": 0})
      self.assertEqual(out[1:3] + out[5:8], _0x514()[1:3] + _0x514()[5:8], "other bytes untouched")
    # ACC drops to Standby mid-press: the rest of the same press is still North
    self._acc(ACC_STANDBY)
    self.assertEqual(_buttons(self._fwd(_0x514(east=1))), {"east": 0, "north": 1, "south": 0})
    # released, then a fresh press from Standby engages as normal
    self.assertEqual(self._fwd(_0x514()), _0x514())
    self.assertEqual(self._fwd(_0x514(east=1)), _0x514(east=1))

  def test_east_with_acc_only_untouched(self):
    # ACC engaged with North, no steering: East adds steering in sunnypilot, ACC stays on
    self._acc(ACC_ACTIVE)
    self._mads(False)
    for east in (1, 2, 0):
      d = _0x514(east=east)
      self.assertEqual(self._fwd(d), d)

  def test_press_started_in_standby_stays_east(self):
    self._mads(True)
    self._acc(ACC_STANDBY)
    self.assertEqual(self._fwd(_0x514(east=1)), _0x514(east=1))
    self._acc(ACC_ACTIVE)   # ACC engages from this very press
    self.assertEqual(self._fwd(_0x514(east=1)), _0x514(east=1))
    self.assertEqual(self._fwd(_0x514()), _0x514())

  def test_north_untouched(self):
    self._acc(ACC_ACTIVE)
    self._mads(True)
    for north in (1, 2, 0):
      d = _0x514(north=north)
      self.assertEqual(self._fwd(d), d)

  def test_other_bus_untouched(self):
    self._acc(ACC_ACTIVE)
    self._mads(True)
    d = _0x514(east=1)
    self.assertEqual(self._fwd(d, bus=2), d)

  def _south_seq(self, presses):
    return [_buttons(self._fwd(_0x514(south=v)))["south"] for v in presses]

  def test_south_short_press_replayed_after_release(self):
    for n in (1, 2, 3):
      self.setUp()
      self.assertEqual(self._south_seq([0] + [1] * n + [0] * (n + 2)), [0] * (n + 1) + [1] * n + [0, 0])

  def test_south_long_press_never_reaches_adas(self):
    self.assertEqual(self._south_seq([1] * 28 + [2] * 13 + [0] * 5), [0] * 46)
    # and the next tap still works
    self.assertEqual(self._south_seq([1, 1, 0, 0, 0]), [0, 0, 1, 1, 0])

  def test_south_short_press_kept_from_adas_with_autospeed(self):
    # with Autospeed a short press is sunnypilot's following distance (carstate), not the car's ACC gap
    self.safety.set_safety_hooks(CarParams.SafetyModel.fisker, 4)
    self.safety.init_tests()
    self.assertEqual(self._south_seq([0, 1, 1, 0, 0, 0]), [0] * 6)
    self.assertEqual(self._south_seq([1] * 28 + [2] * 13 + [0] * 5), [0] * 46)

  def test_south_replay_capped(self):
    out = self._south_seq([1] * 25 + [0] * 15)
    self.assertEqual(sum(out), 10)

  def test_south_new_press_stops_replay(self):
    self.assertEqual(self._south_seq([1, 1, 1, 0, 1, 0, 0, 0]), [0, 0, 0, 1, 0, 1, 0, 0])

  def test_south_and_east_together(self):
    self._acc(ACC_ACTIVE)
    self._mads(True)
    out = self._fwd(_0x514(east=1, south=1))
    self.assertEqual(_buttons(out), {"east": 0, "north": 1, "south": 0})


class TestFiskerRollerSetCurrent(unittest.TestCase):
  def setUp(self):
    self.safety = libsafety_py.libsafety
    self.safety.set_safety_hooks(CarParams.SafetyModel.fisker, 0)
    self.safety.init_tests()
    self.set = None

  def _acc(self, state):
    d = bytearray(8)
    d[4] = state & 0x0F
    self.safety.safety_rx_hook(libsafety_py.make_CANPacket(0x313, 2, bytes(d)))

  def _dash(self, speed, mph=False):
    d = bytearray(8)
    d[5], d[6] = speed, int(mph)
    self.assertTrue(self.safety.safety_fwd_modify_hook(libsafety_py.make_CANPacket(0x531, 0, bytes(d))))

  def _show_set(self, speed):
    d = bytearray(8)
    d[2] = speed
    pkt = libsafety_py.make_CANPacket(0x31C, 2, bytes(d))
    self.assertTrue(self.safety.safety_fwd_modify_hook(pkt))
    self.assertEqual(bytes(pkt.data[0:8]), bytes(d), "0x31C is only read")
    self.set = speed

  def _fwd(self, d):
    pkt = libsafety_py.make_CANPacket(0x514, 0, d)
    self.assertTrue(self.safety.safety_fwd_modify_hook(pkt))
    out = bytes(pkt.data[0:8])
    self.assertEqual(out[0], fisker_plain_checksum(0x514, out), "checksum must stay valid")
    return out

  def _drive(self, frames, delay=3, respond=True, held=1, **driver):
    """Feed `frames` 0x514 frames (the roller pressed for the first `held`) through panda to a simulated Hydra:
    1 unit = 1, 2 units = to the next multiple of 5, counted when the value changes, shown `delay` frames later.
    Returns what reached the ADAS."""
    outs, queue, prev = [], [], (0, 0)
    for i in range(frames):
      out = self._fwd(_0x514(press=1 if i < held else 0, **(driver if i >= held else {})))
      r = _roller(out)
      outs.append(r)
      if respond and (r["up"], r["dn"]) != prev:
        s = self.set if not queue else queue[-1][1]
        if r["up"]:
          s = s + 1 if r["up"] == 1 else (s // 5 + 1) * 5
        elif r["dn"]:
          s = s - 1 if r["dn"] == 1 else ((s - 1) // 5) * 5
        queue.append((i + delay, s))
      prev = (r["up"], r["dn"])
      while queue and queue[0][0] <= i:
        self._show_set(queue.pop(0)[1])
    return outs

  def _setup(self, set_speed, dash, state=ACC_OVERRIDE, mph=False):
    self._acc(state)
    self._dash(dash, mph)
    self._show_set(set_speed)

  def test_press_sets_the_dash_speed(self):
    for set_speed, dash in ((90, 117), (90, 93), (120, 103), (101, 100), (60, 120)):
      for delay in (1, 3, 6):
        with self.subTest(set_speed=set_speed, dash=dash, delay=delay):
          self.setUp()
          self._setup(set_speed, dash)
          outs = self._drive(110, delay=delay, held=8)
          self.assertEqual(self.set, dash)
          self.assertFalse(any(r["press"] for r in outs), "the press never reaches the ADAS")
          steps = [i for i, r in enumerate(outs) if r["up"] or r["dn"]]
          self.assertTrue(all(b - a >= 2 for a, b in zip(steps, steps[1:], strict=False)), "a frame without between steps")

  def test_big_moves_in_fives(self):
    self._setup(90, 117)
    outs = self._drive(60)
    self.assertEqual([r["up"] for r in outs if r["up"]], [2, 2, 2, 2, 2, 1, 1])

  def test_same_speed_hides_the_press_only(self):
    self._setup(100, 100, state=ACC_ACTIVE)
    outs = self._drive(10, held=4)
    self.assertEqual(outs, [{"up": 0, "dn": 0, "press": 0}] * 10)

  def test_mph(self):
    self._setup(60, 72, mph=True)
    self._drive(60)
    self.assertEqual(self.set, 72)

  def test_untouched_outside_active_or_range(self):
    for state, set_speed, dash, mph in ((ACC_STANDBY, 90, 110, False), (5, 90, 110, False), (ACC_ACTIVE, 90, 25, False),
                                        (ACC_ACTIVE, 90, 145, False), (ACC_ACTIVE, 255, 110, False), (ACC_ACTIVE, 60, 90, True)):
      with self.subTest(state=state, set_speed=set_speed, dash=dash, mph=mph):
        self.setUp()
        self._setup(set_speed, dash, state=state, mph=mph)
        for press in (1, 1, 0, 0):
          d = _0x514(press=press)
          self.assertEqual(self._fwd(d), d)

  def test_press_while_rolling_untouched(self):
    self._setup(90, 117)
    d = _0x514(press=1, up=1)
    self.assertEqual(self._fwd(d), d)
    self.assertEqual(_roller(self._fwd(_0x514())), {"up": 0, "dn": 0, "press": 0})

  def test_driver_input_ends_it(self):
    for driver in ({"up": 1}, {"dn": 2}, {"north": 1}, {"east": 1}):
      with self.subTest(driver=driver):
        self.setUp()
        self._setup(80, 120)
        self._fwd(_0x514(press=1))
        self._fwd(_0x514())
        d = _0x514(**driver)
        self.assertEqual(_roller(self._fwd(d)), _roller(d), "the driver's own input goes through")
        self.assertEqual([_roller(self._fwd(_0x514())) for _ in range(20)], [{"up": 0, "dn": 0, "press": 0}] * 20)

  def test_acc_leaving_ends_it(self):
    self._setup(80, 120)
    self._fwd(_0x514(press=1))
    self._acc(7)
    self.assertEqual([_roller(self._fwd(_0x514())) for _ in range(20)], [{"up": 0, "dn": 0, "press": 0}] * 20)

  def test_no_response_gives_up(self):
    self._setup(60, 139)
    outs = self._drive(200, respond=False)
    steps = [i for i, r in enumerate(outs) if r["up"]]
    self.assertTrue(all(b - a >= 9 for a, b in zip(steps, steps[1:], strict=False)), steps)
    self.assertLess(steps[-1], 101)
    self.assertEqual(self.set, 60)

  def test_new_press_needs_a_release(self):
    self._setup(90, 117)
    outs = self._drive(40, held=40)
    self.assertEqual(self.set, 117)
    self.assertFalse(any(r["press"] for r in outs))
    # a long press doesn't start again on its own once the dash speed has moved
    self._dash(125)
    self.assertEqual(_roller(self._fwd(_0x514(press=1))), {"up": 0, "dn": 0, "press": 0})
    self.assertEqual(_roller(self._fwd(_0x514(press=1))), {"up": 0, "dn": 0, "press": 0})


if __name__ == "__main__":
  unittest.main()
