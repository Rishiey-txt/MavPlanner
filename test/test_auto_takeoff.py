from types import SimpleNamespace

from mavplanner.app import Window


def test_ground_auto_enables_takeoff_option_even_when_already_armed():
    calls = []
    node = SimpleNamespace(set_param=lambda *args: calls.append(args))
    window = SimpleNamespace(
        fc_params={}, snapshot={'armed': True}, auto_option_write_pending=False,
        worker=SimpleNamespace(node=node),
        confirm=lambda *args: True,
    )
    result = SimpleNamespace(values=[SimpleNamespace(type=2, integer_value=0)])

    Window._start_auto_option_read(window, result, None)

    assert window.auto_option_write_pending
    assert calls[0][:3] == ('AUTO_OPTIONS', 2, True)


def test_verified_ground_auto_starts_without_guided_takeoff():
    calls = []
    window = SimpleNamespace(
        fc_params={}, snapshot={'armed': True}, auto_option_write_pending=False,
        connected_now=lambda: True,
        _confirm_start_auto=lambda: calls.append('AUTO'),
    )
    result = SimpleNamespace(values=[SimpleNamespace(type=2, integer_value=2)])

    Window._start_auto_option_read(window, result, None)

    assert calls == ['AUTO']
