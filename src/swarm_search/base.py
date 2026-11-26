"""Delivered-only event ledger and localhost dashboard (stdlib)."""
import json
import math
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path


class BaseStation:
    def __init__(self, log_path, association_m=2.0):
        if not math.isfinite(association_m) or association_m <= 0:
            raise ValueError('association_m must be positive')
        self.association_m = association_m
        self.lock = threading.RLock()
        self.reports = []
        self.ids = set()
        self.clusters = []
        self.server = None
        self.thread = None
        path = Path(log_path)
        path.parent.mkdir(parents=True, exist_ok=True)
        self.log = path.open('a', encoding='utf8', buffering=1)

    def receive(self, packet, receipt_stamp):
        report = dict(packet.payload)
        event_id = report.get('event_id', packet.id)
        with self.lock:
            if event_id in self.ids:
                return
            report.update(packet_id=packet.id, receipt_stamp=receipt_stamp,
                          sender=packet.sender)
            loc = report.get('location')
            point = None
            if loc is not None:
                if not isinstance(loc, dict):
                    raise ValueError('invalid estimated location')
                try:
                    point = tuple(float(loc[k]) for k in ('x', 'y', 'z'))
                except (KeyError, TypeError, ValueError) as exc:
                    raise ValueError('invalid estimated location') from exc
                if not all(math.isfinite(x) for x in point):
                    raise ValueError('location must be finite')
            cluster = None
            if point is not None:
                # Complete-link threshold: avoid chaining distant observations.
                for i, points in enumerate(self.clusters):
                    if all(math.dist(point, p) <= self.association_m for p in points):
                        cluster = i
                        break
                if cluster is None:
                    cluster = len(self.clusters)
            report['estimated_cluster'] = cluster
            self.log.write(json.dumps(report, allow_nan=False) + '\n')
            self.log.flush()
            if cluster is not None:
                if cluster == len(self.clusters):
                    self.clusters.append([point])
                else:
                    self.clusters[cluster].append(point)
            self.ids.add(event_id)
            self.reports.append(report)

    def snapshot(self):
        with self.lock:
            return json.loads(json.dumps({
                'reports': self.reports,
                'estimated_target_clusters': len(self.clusters),
                'unlocated_reports': sum(r.get('location') is None for r in self.reports),
                'unique_humans': None,
                'note': 'Spatial clusters are estimates, not verified identities. Unknown locations cannot establish target count.'
            }))

    def start_http(self, host='127.0.0.1', port=8080):
        if self.server is not None:
            raise RuntimeError('dashboard already running')
        station = self

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):
                if self.path == '/status':
                    body = json.dumps(station.snapshot()).encode()
                    content_type = 'application/json'
                elif self.path == '/':
                    body = (b'<!doctype html><title>Swarm base</title><h1>Delivered radio sightings</h1>'
                            b'<p>Estimates only; unknown locations do not establish unique humans.</p>'
                            b'<pre id="s"></pre><script>async function update(){'
                            b'document.getElementById("s").textContent=JSON.stringify(await '
                            b'(await fetch("/status")).json(),null,2)}update();setInterval(update,1000)</script>')
                    content_type = 'text/html; charset=utf-8'
                else:
                    self.send_error(404)
                    return
                self.send_response(200)
                self.send_header('Content-Type', content_type)
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def log_message(self, fmt, *args):
                # HTTP access is not a sighting; do not pollute JSONL.
                return

        self.server = ThreadingHTTPServer((host, port), Handler)
        self.server.daemon_threads = True
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        return 'http://%s:%s' % self.server.server_address[:2]

    def close(self):
        if self.server:
            self.server.shutdown()
            self.server.server_close()
            self.thread.join(timeout=3)
            self.server = None
        self.log.close()

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()
