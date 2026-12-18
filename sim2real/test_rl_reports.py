import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from rl_reports import catalog, handle, read_report


class ReportTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.folder = self.root / 'ppo-100k-test'
        self.folder.mkdir()
        self.report = {'schema': 'car-nav-smoke-v0', 'source': 'SIM_SMOKE', 'real_motion': False}
        (self.folder / 'compare-v2.json').write_text(json.dumps(self.report))
        (self.folder / 'metadata.json').write_text('{}')
        (self.folder / 'compare-link.json').symlink_to(self.folder / 'metadata.json')
        self.key = 'ppo-100k-test/compare-v2.json'

    def test_catalog(self):
        self.assertEqual([r[1] for r in catalog(self.root)], [self.key])
        self.assertEqual(catalog(self.root / 'missing'), [])

    def test_read(self):
        self.assertEqual(read_report(self.root, self.key), self.report)

    def test_escape(self):
        for key in ('../metadata.json', str(self.folder / 'compare-v2.json'), 'ppo-100k-test/compare-link.json'):
            with self.assertRaises(FileNotFoundError):
                read_report(self.root, key)

    def request(self, path, peer='127.0.0.1', host='127.0.0.1:8080', origin=None):
        responses = []
        h = SimpleNamespace(path=path, client_address=(peer, 1234), headers={'Host': host, **({'Origin': origin} if origin else {})},
                            respond_json=lambda code, body: responses.append((code, body)))
        self.assertTrue(handle(h, self.root))
        return responses[0]

    def test_local(self):
        self.assertEqual(self.request('/api/rl/reports')[1]['reports'][0]['id'], self.key)
        self.assertEqual(self.request('/api/rl/report?id=' + self.key), (200, self.report))
        self.assertEqual(self.request('/api/rl/reports', host='car.localhost:8081')[0], 200)

    def test_deny_remote_and_host(self):
        self.assertEqual(self.request('/api/rl/reports', peer='192.168.0.1')[0], 403)
        self.assertEqual(self.request('/api/rl/reports', host='example.com')[0], 403)
        self.assertEqual(self.request('/api/rl/reports', origin='http://example.com')[0], 403)

    def test_invalid(self):
        self.assertEqual(self.request('/api/rl/report?id=../metadata.json')[0], 404)
        (self.folder / 'compare-v2.json').write_text('{')
        self.assertEqual(self.request('/api/rl/report?id=' + self.key)[0], 400)


if __name__ == '__main__':
    unittest.main()
