import unittest
from swarm_search.radio import Channel, RadioConfig, airtime


class RadioTests(unittest.TestCase):
    def test_delivery_is_delayed_and_duplicate_attempts_are_suppressed(self):
        c = Channel(RadioConfig(seed=7, retries=2))
        got = []
        for name in ('drone_1', 'drone_2', 'base'):
            c.register(name, lambda p, t: got.append((p.id, t)))
        p = c.send('drone_1', {'hello': 'world'}, 0)
        self.assertEqual(got, [])
        c.tick(10)
        self.assertEqual([x[0] for x in got], [p.id, p.id])
        self.assertGreater(got[0][1], 0)
        self.assertGreater(airtime(30, RadioConfig(sf=12)), airtime(30, RadioConfig(sf=7)))

    def test_overlap_including_transmitting_receiver_drops_both(self):
        c = Channel(RadioConfig(retries=0))
        got = []
        for n in ('drone_1', 'drone_2', 'base'):
            c.register(n, lambda p, t: got.append(p))
        c.send('drone_1', {'a': 1}, 0)
        c.send('base', {'b': 2}, 0.001)
        c.tick(10)
        self.assertEqual(got, [])
        self.assertEqual(c.metrics['exhausted'], 2)
        self.assertEqual(c.metrics['half_duplex'], 2)
        self.assertEqual(c.metrics['collisions'], 2)

    def test_distance_loss_and_retry_budget(self):
        c = Channel(RadioConfig(range_m=5, retries=2))
        got = []
        c.register('a', lambda p, t: None, lambda: (0, 0, 0))
        c.register('b', lambda p, t: got.append(p), lambda: (20, 0, 0))
        c.send('a', {'a': 1}, 0)
        c.tick(100)
        self.assertEqual(got, [])
        self.assertEqual(c.metrics['transmissions'], 3)
        self.assertEqual(c.pending, 0)
        with self.assertRaises(ValueError):
            c.tick(0)

    def test_partial_delivery_deduplicates_retries_and_queue_is_bounded(self):
        c = Channel(RadioConfig(range_m=5, retries=2, max_pending=1))
        got = []
        c.register('a', lambda p, t: None, lambda: (0, 0, 0))
        c.register('b', lambda p, t: got.append(p.id), lambda: (1, 0, 0))
        c.register('base', lambda p, t: self.fail('out of range delivery'), lambda: (50, 0, 0))
        c.send('a', {'x': 1}, 0)
        with self.assertRaises(BufferError):
            c.send('a', {'x': 2}, 0)
        c.tick(100)
        self.assertEqual(len(got), 1)
        self.assertEqual(c.metrics['duplicates'], 2)
        self.assertEqual(c.metrics['exhausted'], 1)

    def test_nonfinite_modulation_is_rejected(self):
        for params in ({'bandwidth': float('nan')}, {'backoff': float('inf')}):
            with self.assertRaises(ValueError):
                RadioConfig(**params)

    def test_seeded_retry_recovers_collision(self):
        def run():
            c = Channel(RadioConfig(seed=12, retries=4))
            got = []
            for n in ('a', 'b', 'base'):
                c.register(n, lambda p, t: got.append((p.id, t)))
            c.send('a', {'x': 1}, 0)
            c.send('b', {'x': 2}, 0)
            c.tick(100)
            return got, c.metrics
        a, b = run(), run()
        self.assertEqual(a, b)
        self.assertEqual(len(a[0]), 4)
        self.assertGreater(a[1]['transmissions'], 2)


if __name__ == '__main__':
    unittest.main()
