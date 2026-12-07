"""base_teleop.yaml: the Steam Deck mapping of lekiwi_ros2, with the speed limits of Waveshare's own teleop."""
from pathlib import Path

import yaml

SOURCE = Path(__file__).resolve().parents[1]
TELEOP = yaml.safe_load((SOURCE / 'config/base_teleop.yaml').read_text())['/**/joy_teleop']['ros__parameters']


def _buttons():
    return {name: entry['buttons'] for name, entry in TELEOP.items()
            if isinstance(entry, dict) and 'buttons' in entry}


def test_drive_axes_are_the_left_and_right_sticks():
    mappings = TELEOP['teleop']['axis_mappings']
    assert mappings['twist-linear-x']['axis'] == 1 and mappings['twist-angular-z']['axis'] == 2


def test_speed_limits_are_waveshares():
    mappings = TELEOP['teleop']['axis_mappings']
    assert mappings['twist-linear-x']['scale'] == 0.5 and mappings['twist-angular-z']['scale'] == 1.0


def test_the_tracks_cannot_move_sideways():
    assert 'twist-linear-y' not in TELEOP['teleop']['axis_mappings']


def test_a_deadman_button_is_required():
    assert TELEOP['teleop']['deadman_buttons'] == [9]


def test_publishes_stamped_twists_for_the_twist_switch():
    assert TELEOP['teleop']['interface_type'] == 'geometry_msgs/msg/TwistStamped'
    switch = yaml.safe_load((SOURCE / 'config/twist_switch.yaml').read_text())['/**/twist_switch_node']
    assert switch['ros__parameters']['input_topic_default'] == TELEOP['teleop']['topic_name']


def test_buttons_are_distinct_and_free_of_the_deadman_and_collision_buttons():
    pressed = [b for buttons in _buttons().values() for b in buttons]
    assert len(pressed) == len(set(pressed))
    collision = yaml.safe_load((SOURCE / 'config/collision_toggle.yaml').read_text())
    reserved = {*TELEOP['teleop']['deadman_buttons'], collision['/**/collision_toggle_node']['ros__parameters']['button']}
    assert not reserved & set(pressed)


def test_buttons_exist_on_a_steam_deck():
    assert all(0 <= b <= 11 for buttons in _buttons().values() for b in buttons)


def test_every_toggle_service_has_a_button():
    toggles = yaml.safe_load((SOURCE / 'config/toggles.yaml').read_text())['/**/bool_toggle_node']['ros__parameters']
    for name in toggles['toggles']:
        assert any(entry.get('service_name') == toggles[name]['trigger_service']
                   for entry in TELEOP.values() if isinstance(entry, dict)), name
