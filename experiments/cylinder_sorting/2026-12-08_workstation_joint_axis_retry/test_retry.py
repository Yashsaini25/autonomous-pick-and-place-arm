"""Offline checks for the stationary joint-axis readback retry."""

from pathlib import Path
import sys
from unittest.mock import Mock
from xml.etree import ElementTree as ET

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.with_name('2026-12-03_batch18b')))
from runtime_profile import (
    ARM_JOINTS, AXIS_COMPONENT, GAZEBO_SOURCE, NAME_COMPONENT, SOURCE,
    Axis, SerializedStepMap, actuator, apply_velocity, mass, verify_gazebo,
)


def approved_xml(path):
    return apply_velocity(actuator(mass(path.read_text(), 'realistic'), 'provisional'), 'velocity-1')


@pytest.fixture
def state():
    response = SerializedStepMap()
    xml = ET.fromstring(approved_xml(GAZEBO_SOURCE))
    for number, name in enumerate(ARM_JOINTS, 1):
        joint = xml.find(f"joint[@name='{name}']")
        limit = joint.find('limit')
        axis = Axis()
        axis.xyz.x, axis.xyz.y, axis.xyz.z = map(float, joint.find('axis').get('xyz').split())
        for key in ('lower', 'upper', 'effort', 'velocity'):
            setattr(axis, f'limit_{key}', float(limit.get(key)))
        entity = response.state.entities[number]
        entity.components[NAME_COMPONENT].component = name.encode()
        entity.components[AXIS_COMPONENT].component = axis.SerializeToString()
    return response


def test_retry_then_accept_all_five(state):
    client = Mock()
    client.request_raw.side_effect = [(False, b''), (True, state.SerializeToString())]
    events = []
    check = Mock()
    result = verify_gazebo(approved_xml(SOURCE), client, audit=events.append, check=check)
    assert set(result) == set(ARM_JOINTS)
    assert result['joint_5']['xyz'] == (1., 0., 0.)
    assert client.request_raw.call_count == 2 and check.call_count == 3
    assert client.request_raw.call_args_list[0] == client.request_raw.call_args_list[1]
    first, second = [event for event in events if event['event'] == 'result']
    assert first['retry'] and first['response_bytes'] == 0
    assert second['response_bytes'] > 0 and len(second['sha256']) == 64
    assert first['end_monotonic_ns'] <= second['start_monotonic_ns']
    assert second['timeout_ms'] == 4000 and events[-1]['event'] == 'validated'


@pytest.mark.parametrize(('change', 'error'), [
    ('missing', 'incomplete: joint_2'),
    ('duplicate', 'Duplicate Gazebo arm joint name: joint_2'),
    ('missing_component', 'Missing Gazebo joint-axis component: joint_2'),
    ('limit', 'joint_2 velocity limit mismatch'),
    ('nonfinite', 'joint_2 velocity limit mismatch'),
    ('direction', 'joint_2 axis direction mismatch'),
    ('empty', 'incomplete'),
])
def test_response_validation_failure_stops_without_retry(state, change, error):
    if change == 'missing':
        del state.state.entities[2]
    elif change == 'duplicate':
        state.state.entities[10].CopyFrom(state.state.entities[2])
    elif change == 'missing_component':
        del state.state.entities[2].components[AXIS_COMPONENT]
    elif change == 'empty':
        state.Clear()
    else:
        component = state.state.entities[2].components[AXIS_COMPONENT]
        axis = Axis.FromString(component.component)
        if change == 'direction':
            axis.xyz.z = -1.
        else:
            axis.limit_velocity = float('nan') if change == 'nonfinite' else axis.limit_velocity + 1.
        component.component = axis.SerializeToString()
    client = Mock()
    client.request_raw.return_value = (True, state.SerializeToString())
    events = []
    with pytest.raises(RuntimeError, match=error):
        verify_gazebo(approved_xml(SOURCE), client, audit=events.append, check=lambda: None)
    assert client.request_raw.call_count == 1
    assert events[-1]['event'] == 'validation_failed'


def test_two_failed_requests_end_readback():
    client = Mock()
    client.request_raw.return_value = (False, b'')
    with pytest.raises(RuntimeError, match='Gazebo runtime joint-axis readback unavailable'):
        verify_gazebo(approved_xml(SOURCE), client, audit=lambda _: None, check=lambda: None)
    assert client.request_raw.call_count == 2


def test_failed_response_with_payload_does_not_retry():
    client = Mock()
    client.request_raw.return_value = (False, b'response bytes')
    with pytest.raises(RuntimeError, match='Gazebo runtime joint-axis readback unavailable'):
        verify_gazebo(approved_xml(SOURCE), client, audit=lambda _: None, check=lambda: None)
    assert client.request_raw.call_count == 1


def test_guard_is_rechecked_before_retry():
    client = Mock()
    client.request_raw.return_value = (False, b'')
    check = Mock(side_effect=[None, RuntimeError('guard latched')])
    events = []
    with pytest.raises(RuntimeError, match='guard latched'):
        verify_gazebo(approved_xml(SOURCE), client, audit=events.append, check=check)
    assert client.request_raw.call_count == 1
    assert events[-1]['event'] == 'guard_check_failed' and events[-1]['attempt'] == 2
