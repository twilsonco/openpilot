#!/usr/bin/env python3
import unittest

from cereal import car
from selfdrive.controls.lib import drive_helpers
from selfdrive.controls.lib.drive_helpers import update_v_cruise, set_v_cruise_offset, V_CRUISE_DELTA, V_CRUISE_MIN, V_CRUISE_MAX


def accel_release():
  b = car.CarState.ButtonEvent.new_message()
  b.type = car.CarState.ButtonEvent.Type.accelCruise
  b.pressed = False
  return b


def decel_release():
  b = car.CarState.ButtonEvent.new_message()
  b.type = car.CarState.ButtonEvent.Type.decelCruise
  b.pressed = False
  return b


def short_press(v, button, offset):
  set_v_cruise_offset(offset)
  return update_v_cruise(v, [button], True, 10.0, False, False, 0.0, 0.0,
                         False, False, v, False)


class TestUpdateVCruise(unittest.TestCase):
  def tearDown(self):
    set_v_cruise_offset(0)

  def test_short_press_snaps_to_next_grid_point(self):
    # every short accel press must land on the next 5k+offset point, never skip one
    for offset in range(0, V_CRUISE_DELTA):
      for v in range(V_CRUISE_MIN, V_CRUISE_MAX - V_CRUISE_DELTA):
        result = short_press(v, accel_release(), offset)
        expected = min(v + s for s in range(1, V_CRUISE_DELTA + 1) if (v + s) % V_CRUISE_DELTA == offset)
        self.assertEqual(result, expected, f"up: v={v} offset={offset} got {result}, want {expected}")

  def test_short_press_snaps_to_previous_grid_point(self):
    for offset in range(0, V_CRUISE_DELTA):
      for v in range(V_CRUISE_MIN + V_CRUISE_DELTA, V_CRUISE_MAX):
        result = short_press(v, decel_release(), offset)
        expected = max(v - s for s in range(1, V_CRUISE_DELTA + 1) if (v - s) % V_CRUISE_DELTA == offset)
        self.assertEqual(result, expected, f"down: v={v} offset={offset} got {result}, want {expected}")

  def test_reported_regression_21_to_23(self):
    # regression: with default offset 3, 21 kph short-press up used to jump to 28
    self.assertEqual(short_press(21, accel_release(), 3), 23)
    self.assertEqual(short_press(23, decel_release(), 3), 18)

  def test_long_press_adjusts_by_one(self):
    set_v_cruise_offset(3)
    result = drive_helpers.update_v_cruise(21, [], True, 10.0, True, False, 9.0, 0.0,
                                           True, False, 21, False)
    self.assertEqual(result, 22)


if __name__ == "__main__":
  unittest.main()
