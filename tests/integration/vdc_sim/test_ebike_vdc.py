# SPDX-License-Identifier: Apache-2.0
#
# The e-bike build of the native_sim VDC (CONFIG_UNIMOC_EBIKE, scenario
# unimoc.app.vdc.cyphal_integration.ebike in apps/vdc/testcase.yaml), driven
# by the simulated rider and display over the unimoc.sim.pedal_* and
# unimoc.sim.display_* registers. The client plays one drive on the rear
# wheel of a bicycle (rear left, no other drive); it engages on its readiness
# like a drive. The VDC engages it on demand. The tests share one simulation
# process and run in file order; the scenario without the e-bike deselects
# them (marker `ebike`).

from __future__ import annotations

import pytest

from vdc_client import ENGAGED, LOCAL, STANDBY, VdcClient, bit, natural8_array, real

from sim_client import natural8

pytestmark = pytest.mark.ebike

NO_DRIVE = 255
REAR = 2  # WHEEL_REAR_LEFT
RIDER_REGISTERS = (
    "unimoc.sim.pedal_cadence",
    "unimoc.sim.pedal_torque",
    "unimoc.sim.display_on",
    "unimoc.sim.display_level",
    "unimoc.sim.display_max_speed",
    "unimoc.sim.display_light",
    "unimoc.sim.display_frames",
)
CADENCE = 6.0  # [rad/s], about 57 rpm
PEDAL_TORQUE = 20.0  # [N m]
TORQUE_TOLERANCE = 0.05  # float16 on the bus


@pytest.fixture(scope="module", autouse=True)
def bicycle(vdc: VdcClient):
    """The client is the drive of the rear wheel and follows its readiness."""
    vdc.write("unimoc.vehicle.drive_node_ids", natural8_array([NO_DRIVE, NO_DRIVE, LOCAL, NO_DRIVE]))
    vdc.write("unimoc.vehicle.status_timeout", real(1.0))  # wide enough for a loaded machine
    vdc.wheels_reporting = [False, False, True, False]
    vdc.follow_readiness = True
    yield
    vdc.follow_readiness = False


def rider(vdc: VdcClient, cadence: float, torque: float) -> None:
    assert vdc.write("unimoc.sim.pedal_cadence", real(cadence)) == pytest.approx(cadence)
    assert vdc.write("unimoc.sim.pedal_torque", real(torque)) == pytest.approx(torque)


def display(vdc: VdcClient, level: int, on: bool = True) -> None:
    assert vdc.write("unimoc.sim.display_level", natural8(level)) == level
    assert vdc.write("unimoc.sim.display_on", real(1.0 if on else 0.0)) == on


def released(vdc: VdcClient, timeout: float = 5.0) -> None:
    vdc.expect(vdc.readiness, lambda message: message.value == STANDBY, timeout=timeout)


def test_the_vdc_is_an_e_bike(vdc: VdcClient):
    assert vdc.read("unimoc.vehicle.role") == "ebike"
    assert vdc.read("unimoc.vehicle.engage") == 1  # the e-bike engages the drives on demand
    names = vdc.register_names()
    assert "unimoc.vehicle.ebike.display_timeout" in names
    assert not any(name.startswith("unimoc.ebike.") for name in names)


def test_rider_registers_are_volatile_with_limits(vdc: VdcClient):
    names = vdc.register_names()
    for name in RIDER_REGISTERS:
        assert name in names
        response = vdc.access(name)
        assert not response.persistent, name
        assert response.mutable == (name != "unimoc.sim.display_frames"), name
    assert vdc.read("unimoc.sim.display_on") == 0
    assert vdc.read("unimoc.sim.display_max_speed") == 25
    assert vdc.write("unimoc.sim.pedal_cadence", real(-1.0)) == pytest.approx(0.0)  # no direction
    assert vdc.write("unimoc.sim.display_level", natural8(8)) == 0  # levels 0 to 7
    assert vdc.write("unimoc.sim.display_max_speed", natural8(5)) == 25  # 10 to 63 km/h


def test_the_display_alone_does_not_engage_but_is_answered(vdc: VdcClient):
    display(vdc, 3)
    vdc.wait(0.5)
    assert vdc.read("unimoc.sim.display_frames") >= 3
    released(vdc)


def test_pedaling_engages_the_drive_with_assist(vdc: VdcClient):
    rider(vdc, CADENCE, PEDAL_TORQUE)
    vdc.expect(vdc.readiness, lambda message: message.value == ENGAGED)
    command = vdc.expect(vdc.wheel_command, lambda message: message.wheel_torque[REAR] > 1.0)
    for wheel, torque in enumerate(command.wheel_torque):
        if wheel != REAR:
            assert abs(torque) < TORQUE_TOLERANCE  # no drive on these wheels


def test_stopping_the_pedals_ends_the_assist_and_releases_the_drive(vdc: VdcClient):
    rider(vdc, 0.0, 0.0)
    vdc.expect(vdc.wheel_command, lambda message: abs(message.wheel_torque[REAR]) < TORQUE_TOLERANCE)
    released(vdc, timeout=6.0)  # after the engage hold (2 s)


def test_level_zero_gives_no_assist(vdc: VdcClient):
    display(vdc, 0)
    rider(vdc, CADENCE, PEDAL_TORQUE)
    vdc.wait(1.0)
    released(vdc)
    rider(vdc, 0.0, 0.0)


def test_a_silent_display_gives_no_assist(vdc: VdcClient):
    assert vdc.write("unimoc.sim.display_on", real(0.0)) == 0
    assert vdc.read("unimoc.sim.display_frames") == 0  # the silenced display forgets its frames
    assert vdc.write("unimoc.sim.display_level", natural8(3)) == 3  # kept for the next display_on
    vdc.wait(2.5)  # the display timeout (2 s): the last request no longer counts
    rider(vdc, CADENCE, PEDAL_TORQUE)
    vdc.wait(1.0)
    released(vdc)
    rider(vdc, 0.0, 0.0)


def test_engage_off_holds_the_drive_in_standby(vdc: VdcClient):
    assert vdc.write("unimoc.sim.display_on", real(1.0)) == 1
    vdc.write("unimoc.vehicle.engage", bit(False))
    rider(vdc, CADENCE, PEDAL_TORQUE)
    vdc.wait(1.0)
    released(vdc)
    vdc.write("unimoc.vehicle.engage", bit(True))
    vdc.expect(vdc.readiness, lambda message: message.value == ENGAGED)
    rider(vdc, 0.0, 0.0)
    released(vdc, timeout=6.0)


def test_a_drive_fault_latches_until_the_pedals_stood_still(vdc: VdcClient):
    rider(vdc, CADENCE, PEDAL_TORQUE)
    vdc.expect(vdc.readiness, lambda message: message.value == ENGAGED)
    vdc.tripped = True  # the drive trips and drops out
    released(vdc)
    vdc.tripped = False
    vdc.wait(1.5)  # the rider keeps pedaling: the e-bike stays latched
    released(vdc)
    rider(vdc, 0.0, 0.0)
    vdc.wait(1.5)  # the re-arm time (1 s)
    rider(vdc, CADENCE, PEDAL_TORQUE)
    vdc.expect(vdc.readiness, lambda message: message.value == ENGAGED)
    rider(vdc, 0.0, 0.0)
    released(vdc, timeout=6.0)


def test_the_torque_offset_is_a_volatile_register_with_limits(vdc: VdcClient):
    response = vdc.access("unimoc.vehicle.ebike.torque_offset")
    assert response.mutable and not response.persistent
    assert vdc.write("unimoc.vehicle.ebike.torque_offset", real(0.5)) == pytest.approx(0.5)
    assert vdc.write("unimoc.vehicle.ebike.torque_offset", real(20.0)) == pytest.approx(0.5)  # at most 10 N m
    assert vdc.write("unimoc.vehicle.ebike.torque_offset", real(0.0)) == pytest.approx(0.0)
