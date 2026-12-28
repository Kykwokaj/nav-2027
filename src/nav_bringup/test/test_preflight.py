from diagnostic_msgs.msg import DiagnosticStatus
from nav_bringup.preflight import (
    check_delay, check_link, check_localization, check_mount, check_rate, check_trilio)
from sentry_link_msgs.msg import LinkStatus


def test_checks():
    assert check_rate(200, 5.0, 40)[0]
    assert not check_rate(50, 5.0, 40)[0]      # the driver's own default of 10 Hz
    assert check_delay([0.02, 0.03, 0.5], 0, 0.1)[0]
    assert not check_delay([], 0, 0.1)[0]
    assert not check_delay([1.7e9], 0, 0.1)[0]
    assert not check_delay([-0.5], 0, 0.1)[0]
    assert check_trilio([DiagnosticStatus.OK])[0]
    assert not check_trilio([DiagnosticStatus.OK, DiagnosticStatus.ERROR])[0]
    assert not check_trilio([])[0]
    assert not check_mount(None)[0]
    assert not check_mount([0.1, 0.0, 0.0])[0]      # the placeholder
    assert check_mount([0.1, 0.0, 0.45])[0]
    assert not check_localization(None)[0]
    assert not check_localization('{"status": "Lost", "cause": "estimator_health"}')[0]
    assert check_localization('{"t_ns": 1, "status": "Tracking"}')[0]
    assert not check_link(None)[0]
    assert not check_link(LinkStatus(connected=True))[0]
    assert check_link(LinkStatus(connected=True, clock_synced=True))[0]
    status = LinkStatus(connected=True, clock_synced=True, ack_received=True, result=1)
    assert 'no chassis control' in check_link(status)[1]
