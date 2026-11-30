"""Tests for the Foxglove layout foxglove/pilsbot.json."""
import json
from pathlib import Path

import yaml

PACKAGE = Path(__file__).resolve().parents[1]


def layout():
    return json.loads((PACKAGE / 'foxglove' / 'pilsbot.json').read_text())


def map_panel():
    [config] = [c for panel, c in layout()['configById'].items() if panel.startswith('map!')]
    return config


def panels_in(node):
    """Panel ids placed in the layout tree (strings are leaves)."""
    if isinstance(node, str):
        return [node]
    return panels_in(node['first']) + panels_in(node['second'])


def recorded_topics():
    config = yaml.safe_load((PACKAGE / 'config' / 'recording.yaml').read_text())
    return {t for topics in config['groups'].values() for t in topics}


def test_every_configured_panel_is_placed_in_the_layout():
    assert sorted(panels_in(layout()['layout'])) == sorted(layout()['configById'])


def test_map_shows_raw_fix_and_filtered_position():
    config = map_panel()
    for topic in ('/fix', '/gps/filtered'):
        assert topic not in config['disabledTopics']
        assert topic in config['topicColors']


def test_map_draws_raw_fix_and_filtered_position_in_different_colours():
    colours = map_panel()['topicColors']
    assert colours['/fix'].lower() != colours['/gps/filtered'].lower()


def test_map_follows_the_raw_fix_which_exists_without_localization():
    assert map_panel()['followTopic'] == '/fix'


def test_map_topics_are_recorded():
    assert set(map_panel()['topicColors']) <= recorded_topics()
