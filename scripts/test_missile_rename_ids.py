"""A missile file the game renamed is one missile: old names resolve, and a compiled profile comes before a kept one."""
import json
import unittest
from unittest.mock import patch

import missile_launch_aircraft as launch_aircraft
import missile_service as flights
from missile_inputs import directory
from missile_names import display_name


def clear():
    flights.metadata.cache_clear(); flights.refusals.cache_clear()


def listed():
    clear()
    return {m['id']: m for m in flights.metadata()['missiles']}


def same_name_pair():
    """Two listable profiles sharing a display name: the one the list shows, and another."""
    shown = listed(); inputs = directory()
    names = {}
    for row in json.loads((inputs / 'launch-profiles/index.json').read_text())['profiles']:
        key = row['path'].removesuffix('.json')
        if 'default' in key.lower().split('_'): continue
        rocket = json.loads((inputs / 'launch-profiles' / row['path']).read_text())['properties']['rocket']
        names.setdefault(display_name(key, rocket).strip().casefold(), []).append(key)
    for group in names.values():
        winner = next((key for key in group if key in shown), None)
        if winner and len(group) > 1: return winner, next(key for key in group if key != winner)
    raise unittest.SkipTest('No two profiles share a display name')


class RenamedMissiles(unittest.TestCase):
    def setUp(self): self.addCleanup(clear)

    def test_names_resolve_through_every_recorded_rename(self):
        with patch.object(flights, 'input_build', lambda: dict(renames=dict(missiles=dict(a='b', b='c', x='y')))):
            self.assertEqual(flights.served_id('a'), 'c'); self.assertEqual(flights.served_id('c'), 'c')
            self.assertEqual(flights.served_id('other'), 'other'); self.assertIsNone(flights.served_id(None))
            self.assertEqual(flights.former_ids('c'), ['b', 'a']); self.assertEqual(flights.former_ids('a'), [])
            request = dict(missile='a', duration=1)
            self.assertEqual(flights.served(request), dict(missile='c', duration=1)); self.assertEqual(request['missile'], 'a')
            same = dict(missile='c'); self.assertIs(flights.served(same), same)
            self.assertEqual(flights.served('not a request'), 'not a request')
        with patch.object(flights, 'input_build', lambda: {}):
            self.assertEqual(flights.served_id('a'), 'a')

    def test_a_request_under_an_old_name_runs_the_missile_and_the_list_names_its_earlier_files(self):
        current = next(iter(listed()))
        finding = dict(status='reviewed under the old name')
        catalog = dict(launch_aircraft.catalog(), availability={'old_file': finding})
        with patch.object(flights, 'input_build', lambda: dict(renames=dict(missiles={'old_file': current}))), \
             patch.object(launch_aircraft, 'catalog', lambda: catalog):
            entry = listed()[current]
            self.assertEqual(entry['former_ids'], ['old_file'])
            self.assertEqual(entry['launcher_availability'], finding)
            self.assertNotIn('former_ids', next(m for key, m in listed().items() if key != current))
            self.assertEqual(flights.served(dict(missile='old_file'))['missile'], current)
            with patch.object(flights.WORKER, 'submit', lambda *a, **k: None):
                defaults = flights.metadata()['defaults']
                key = flights.start(dict(missile='old_file', duration=1, launcher=dict(defaults['launcher']), target=dict(defaults['target'])))
            self.assertEqual(flights.get(key)['status'], 'queued'); flights.cancel(key)

    def test_a_profile_this_build_compiled_is_listed_before_a_kept_one_of_the_same_name(self):
        winner, other = same_name_pair()
        with patch.object(flights, 'input_build', lambda: dict(fallbacks=dict(missiles={winner: '1.0.0.1'}))):
            shown = listed()
            self.assertIn(other, shown); self.assertNotIn(winner, shown)
            self.assertNotIn('data_version_used', shown[other])
        # Without a compiled profile of that name the kept one is still listed, and says so.
        with patch.object(flights, 'input_build', lambda: dict(fallbacks=dict(missiles={winner: '1.0.0.1', other: '1.0.0.1'}))):
            self.assertEqual(listed()[winner]['data_version_used'], '1.0.0.1')
        self.assertIn(winner, listed())


if __name__ == '__main__':
    unittest.main()
