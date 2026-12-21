import pytest

from mavplanner.mission import Point
from mavplanner.rescue import response_namespaces, survey_mark


def test_response_namespaces_are_distinct_from_each_other_and_from_survey():
    assert response_namespaces(['one/mavros', '/two/mavros/'], '/mavros') == [
        '/one/mavros', '/two/mavros']
    for names in (['mavros'], ['one', '/one/'], ['one//two'], ['']):
        with pytest.raises(ValueError):
            response_namespaces(names, '/mavros')


def test_trigger_uses_current_survey_fix_and_rejects_outdated_or_inactive_data():
    point = Point(12.95, 80.05)
    active = dict(connected=True, armed=True, mode='AUTO', landed=2, mission=[object()],
                  fix_type=3, last_fix=99, last_state=99, position=point)
    assert survey_mark(active, 100) == point
    for key, invalid in [('last_fix', 96), ('last_state', 96), ('armed', False),
                         ('landed', 1), ('mode', 'GUIDED'), ('mission', []), ('fix_type', 2)]:
        assert survey_mark(dict(active, **{key: invalid}), 100) is None
