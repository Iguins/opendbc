import pytest

from opendbc.safety.tests.common import state_buffer
from opendbc.safety.tests.libsafety import libsafety_py


# sunnypilot fork: the Fisker safety tests are plain unittest classes, so they get the redundancy check of
# SafetyTestBase.tearDown here: after every test both safety copies are identical and none ever differed.
@pytest.fixture(autouse=True)
def fisker_safety_copies_agree(request):
  yield
  if request.module.__name__.rsplit(".", 1)[-1].startswith("test_fisker"):
    assert not libsafety_py.libsafety.safety_redundancy_fault
    assert state_buffer("safety_a")[:] == state_buffer("safety_b")[:]
