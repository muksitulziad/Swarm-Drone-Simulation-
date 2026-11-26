import json
import tempfile
import unittest
import urllib.request
from pathlib import Path
from swarm_search.base import BaseStation
from swarm_search.radio import Channel, Packet


class BaseTests(unittest.TestCase):
    def test_rejected_report_leaves_log_and_dashboard_empty(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / 'events.jsonl'
            with BaseStation(path) as base:
                for location in ('unknown', {'x': 1, 'y': 2, 'z': 0}):
                    packet = Packet('id', 'sender', {'location': location}, 1, 0)
                    with self.assertRaises(ValueError):
                        base.receive(packet, 1 if isinstance(location, str) else float('nan'))
                    self.assertEqual(base.snapshot()['estimated_target_clusters'], 0)
                    self.assertEqual(base.snapshot()['reports'], [])
                    self.assertEqual(path.read_text(), '')

    def test_base_receives_only_delivered_packets_and_keeps_observer_time(self):
        with tempfile.TemporaryDirectory() as d:
            base = BaseStation(Path(d) / 'events.jsonl')
            c = Channel()
            c.register('drone_1', lambda p, t: None)
            c.register('base', base.receive)
            c.send('drone_1', {'event_id': 'd1:1', 'observer_stamp': 0.0,
                              'location': None, 'drone_id': 'drone_1'}, 1)
            self.assertEqual(base.snapshot()['reports'], [])
            c.tick(10)
            snap = base.snapshot()
            self.assertEqual(snap['reports'][0]['observer_stamp'], 0)
            self.assertGreater(snap['reports'][0]['receipt_stamp'], 1)
            self.assertIsNone(snap['unique_humans'])
            self.assertEqual(len((Path(d) / 'events.jsonl').read_text().splitlines()), 1)
            base.close()

    def test_unknown_locations_never_claim_two_humans_and_http_reads_status(self):
        with tempfile.TemporaryDirectory() as d:
            with BaseStation(Path(d) / 'events.jsonl') as base:
                c = Channel()
                c.register('drone_1', lambda p, t: None)
                c.register('base', base.receive)
                for i in range(2):
                    c.send('drone_1', {'event_id': str(i), 'observer_stamp': i,
                                      'location': None}, i)
                c.tick(10)
                self.assertIsNone(base.snapshot()['unique_humans'])
                url = base.start_http('127.0.0.1', 0)
                with urllib.request.urlopen(url + '/status', timeout=2) as r:
                    self.assertEqual(len(json.load(r)['reports']), 2)

    def test_spatial_association_is_explicit_estimates_not_identity(self):
        with tempfile.TemporaryDirectory() as d:
            with BaseStation(Path(d) / 'events.jsonl', association_m=2) as base:
                c = Channel()
                c.register('a', lambda p, t: None)
                c.register('base', base.receive)
                for i, x in enumerate((1, 2, 12)):
                    c.send('a', {'event_id': str(i), 'observer_stamp': i,
                                 'location': {'x': x, 'y': 1, 'z': 0}}, i)
                c.tick(10)
                self.assertEqual(base.snapshot()['estimated_target_clusters'], 2)
                self.assertIsNone(base.snapshot()['unique_humans'])


if __name__ == '__main__':
    unittest.main()
