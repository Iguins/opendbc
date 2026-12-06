"""
Auto set speed hold: no speed-limit sign changes the ACC set speed at highway speed.

With auto set speed on (ICCACCAutoSpdSts in our 0x52A copy), the Hydra sets ACC to each speed-limit sign its camera
reads (ADAS_TSRSpeedLimit), misreads included. AutoSpeedHold turns it off in the copy while the set speed or the car
is at or above values.AUTO_SPEED_MAX, so the set speed stays where the driver put it.

It hands auto set speed back once both are below AUTO_SPEED_MAX and the car is below AUTO_SPEED_RESUME, but only when
that can't move the set speed away from the driver's on the spot: the camera holds no sign, or one equal to the set
speed, or a new sign has come since. The camera keeps a sign from the highway, misread or not, after the highway; the
next sign replaces it.
"""
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.fisker.values import AUTO_SPEED_MAX, AUTO_SPEED_RESUME

SIGN_TOLERANCE = 1.5 * CV.KPH_TO_MS   # set speed and sign can be in different units (62 mph = 99.8 km/h)


class AutoSpeedHold:
  def __init__(self):
    self.held = False
    self._sign_when_below: float | None = None   # the camera's sign when the car got back below the hold speeds

  def update(self, set_speed: float, v_ego: float, sign: float) -> bool:
    """set_speed (0 when ACC shows none), v_ego and the camera's sign (0 when none), all m/s. True while held."""
    if max(set_speed, v_ego) >= AUTO_SPEED_MAX:
      self.held = True
      self._sign_when_below = None
    elif self.held and v_ego < AUTO_SPEED_RESUME:
      if self._sign_when_below is None:
        self._sign_when_below = sign
      same_as_set = set_speed > 0 and abs(sign - set_speed) <= SIGN_TOLERANCE
      if sign == 0 or same_as_set or sign != self._sign_when_below:
        self.held = False
        self._sign_when_below = None
    else:
      self._sign_when_below = None
    return self.held
