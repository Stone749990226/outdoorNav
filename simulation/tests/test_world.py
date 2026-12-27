import math

import pytest

from simulation.world import World, coordinates, radii, wrap


def test_commands_move_truth_and_expire_without_more_commands():
    w = World({"x": 0, "y": 0, "yaw_deg": 90})
    for i in range(100):
        now = i * 0.01
        w.command(0.4, 0, now)
        w.tick(0.01, now)
    assert abs(w.x) < 1e-8 and w.y > 0.2
    for i in range(100, 250):
        w.tick(0.01, i * 0.01)
    assert w.v == 0
    y = w.y
    w.tick(0.01, 3)
    assert w.y == y


def test_minus_sensor_y_is_forward_and_acceleration_includes_turning():
    w = World({"x": 0, "y": 0, "yaw_deg": -170})
    w.v, w.w, w.acceleration = 0.4, 0.3, 0.2
    sensor_yaw, acceleration, gyro = w.imu()
    assert wrap(sensor_yaw - math.pi / 2) == pytest.approx(w.yaw)
    # Rotate sensor acceleration by body_from_imu = Rz(+90°).
    assert (-acceleration[1], acceleration[0], acceleration[2]) == pytest.approx((0.2, 0.12, 9.80665))
    assert gyro == (0.0, 0.0, 0.3)


def test_standing_mode_and_nonfinite_commands_do_not_move():
    w = World({"x": 0, "y": 0, "yaw_deg": 0})
    w.state = 0
    w.command(0.4, 0.4, 0)
    w.tick(0.1, 0.1)
    assert w.v == 0 and w.w == 0
    w.state = 17
    w.command(float("nan"), 0.2, 0.2)
    w.tick(0.1, 0.3)
    assert w.v == 0 and w.w == 0


def test_gnss_positions_use_same_east_north_axes_as_map():
    origin = {"latitude": 30.2240679, "longitude": 120.2598139}
    lat, lon = coordinates(12, -7, origin)
    east, north = radii(origin["latitude"])
    assert math.radians(lon - origin["longitude"]) * east == pytest.approx(12, abs=1e-8)
    assert math.radians(lat - origin["latitude"]) * north == pytest.approx(-7, abs=1e-8)


def test_delayed_first_order_response_waits_then_responds():
    w = World({"x": 0, "y": 0, "yaw_deg": 0}, response={
        "command_delay_s": 0.7, "chassis_delay_s": 0.2,
        "first_order_tau_s": 0.2, "gain": 0.953631217,
    })
    for i in range(50):
        now = i * 0.01
        w.command(0.4, 0.4, now)
        w.tick(0.01, now)
    assert w.v == 0 and w.w == 0 and w.x == 0
    for i in range(50, 120):
        now = i * 0.01
        w.command(0.4, 0.4, now)
        w.tick(0.01, now)
    assert w.v > 0 and w.w > 0
    assert w.w < 0.4 * 0.953631217


def test_delayed_response_stops_on_stale_commands():
    w = World({"x": 0, "y": 0, "yaw_deg": 0}, response={
        "command_delay_s": 0.7, "chassis_delay_s": 0.2,
        "first_order_tau_s": 0.2, "gain": 0.953631217,
    })
    for i in range(200):
        now = i * 0.01
        w.command(0.4, 0.4, now)
        w.tick(0.01, now)
    for i in range(200, 330):
        w.tick(0.01, i * 0.01)
    assert w.v == 0 and abs(w.w) < 0.02


@pytest.mark.parametrize('mode, expected', [('rtk', 'gnss_antenna'), ('eskf', 'base_link'), ('legacy', 'base_link')])
def test_generated_map_matches_localization(tmp_path, monkeypatch, mode, expected):
    import json
    from pathlib import Path
    sys_path = Path(__file__).parents[2] / 'robonix/services/mapping_outdoor'
    monkeypatch.syspath_prepend(str(sys_path))
    from simulation.launch import configurations, dependencies, prepare_map
    cfg = json.loads((Path(__file__).parents[1] / 'config/default.json').read_text())
    cfg['estimator_mode'] = mode
    paths = dependencies(Path(__file__).parents[2] / 'robonix')
    result = prepare_map(tmp_path, cfg)
    mapping = configurations(paths, cfg, tmp_path)['outdoor_mapping']
    assert result['reference_point'] == mapping['reference_point'] == expected
    assert result['origin_wgs84'] == mapping['origin_wgs84']
    assert result['network']['roads']


def test_motion_between_snapshots_is_detected_even_for_a_turn_in_place():
    w = World({'x': 0, 'y': 0, 'yaw_deg': 0})
    before = w.snapshot()
    w.command(0., .2, 0.)
    for i in range(100):
        w.tick(.01, i*.01)
    after = w.snapshot()
    assert before['stopped'] and after['stopped']
    assert after['distance_m'] == 0 and after['motion_ticks'] > before['motion_ticks']
