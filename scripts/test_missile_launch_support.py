"""The catalog offers a missile only when the launch model can start it."""
from copy import deepcopy
import json
from pathlib import Path
import unittest
from unittest.mock import patch

import missile_launch_support as support

PROFILES = Path(__file__).with_name('missile_model') / 'launch-profiles'


def profile(name):
    return json.loads((PROFILES / (name + '.json')).read_text(encoding='utf-8'))


class LaunchSupport(unittest.TestCase):
    def test_every_packaged_profile_can_start(self):
        index = json.loads((PROFILES / 'index.json').read_text(encoding='utf-8'))
        refused = {row['path']: support.refusal(json.loads((PROFILES / row['path']).read_text(encoding='utf-8')))
                   for row in index['profiles']}
        self.assertEqual({path: reason for path, reason in refused.items() if reason}, {})

    def test_model_refusal_is_reported_not_raised(self):
        loal = profile('us_aim9l_sidewinder')
        loal['properties']['rocket']['guidance'].update(lockAfterLaunch=True, inertialNavigation=True)
        self.assertEqual(support.refusal(loal)['kind'], 'not_modelled')
        broken = profile('us_aim9l_sidewinder')
        del broken['properties']['guidance']['seeker']
        self.assertEqual(support.refusal(broken)['kind'], 'setup_failed')
        other = deepcopy(profile('us_aim9l_sidewinder')); other['family'] = 'beam'
        self.assertEqual(support.refusal(other)['kind'], 'not_modelled')

    def test_services_do_not_offer_or_start_it(self):
        import missile_service as flights
        import missile_envelope_service as envelopes
        refused = dict(kind='not_modelled', detail='x')
        def clear(): flights.metadata.cache_clear(); flights.refusals.cache_clear()
        clear()
        try:
            with patch.object(support, 'refusal', lambda p: refused if p['asset'] == 'us_aim9l_sidewinder.blkx' else None):
                data = flights.metadata()
                self.assertNotIn('us_aim9l_sidewinder', {m['id'] for m in data['missiles']})
                self.assertEqual([m['id'] for m in data['unsupported']], ['us_aim9l_sidewinder'])
                self.assertIn('us_aim9m_sidewinder', {m['id'] for m in data['missiles']})
                shot = dict(missile='us_aim9l_sidewinder', launcher=dict(data['defaults']['launcher']),
                            target=dict(data['defaults']['target']))
                with self.assertRaisesRegex(ValueError, 'not modelled'): flights.start(shot)
                with self.assertRaisesRegex(ValueError, 'not modelled'):
                    envelopes.start(dict(missile='us_aim9l_sidewinder', frame='target', quality='quick', layers_m=[4000],
                                         launcher=dict(platform='ground', speed_mps=0), target=dict(speed_mps=300)))
                self.assertIsNone(flights.require_modelled('us_aim9m_sidewinder'))
                self.assertIsNone(flights.require_modelled('../index'))
        finally: clear()

    def test_page_text_for_a_refusal_reached_in_flight(self):
        self.assertEqual(support.public_error('NotImplementedError: Designation notification remains separate'),
                         support.NOT_MODELLED)
        self.assertEqual(support.public_error('ValueError: Duration'), 'ValueError: Duration')


if __name__ == '__main__':
    unittest.main()
