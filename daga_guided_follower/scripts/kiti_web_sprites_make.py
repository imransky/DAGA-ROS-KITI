#!/usr/bin/env python3
"""
kiti_web_sprites_make.py - pictures of the KITI 3D model from 72 directions, for browsers
that cannot draw 3D (no WebGL, e.g. Chrome in a virtual machine without a graphics card).

Draws meshes/kiti_web.bin (made by kiti_web_model_make.py) with the same three.js scene the live
map uses, once for every 5 degrees of compass heading and for both views (tilted, top), and
writes all pictures into ONE file: meshes/kiti_web_sprites.png.  DISPLAY ONLY.

Layout of the file: 12 columns x 12 rows of square pictures (FRAME pixels each, see-through
background). Rows 0-5: tilted view, rows 6-11: top view. Picture k of a view (k = 0..71, row by
row) shows compass heading 5*k degrees. Each picture covers SPAN_M x SPAN_M metres with the
rover's base_link origin in its middle.

It runs Google Chrome headless with its software 3D drawing switched on, and needs the internet
once (three.js from unpkg.com).

Use:  rosrun daga_guided_follower kiti_web_sprites_make.py     (or python3 scripts/...)
"""
import argparse
import base64
import os
import re
import shutil
import subprocess
import tempfile
import threading
from http.server import BaseHTTPRequestHandler, HTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
FRAME, COLS, STEP_DEG, SPAN_M, TILT_DEG = 200, 12, 5, 2.2, 40

PAGE = r"""<!doctype html><html><head><meta charset="utf-8"></head><body><pre id="out">WAIT</pre>
<script type="module">
try {
  const THREE = await import('https://unpkg.com/three@0.160.0/build/three.module.js');
  const buf = await (await fetch('/kiti3d.bin')).arrayBuffer();
  const dv = new DataView(buf), nv = dv.getUint32(8, true), ni = dv.getUint32(12, true);
  const lo = [0, 1, 2].map(i => dv.getFloat32(16 + 4 * i, true)), st = [0, 1, 2].map(i => dv.getFloat32(28 + 4 * i, true));
  const pad = n => n + (4 - n % 4) % 4;
  let o = 40;
  const q = new Uint16Array(buf, o, nv * 3); o += pad(nv * 6);
  const c8 = new Uint8Array(buf, o, nv * 3); o += pad(nv * 3);
  const idx = new Uint32Array(buf, o, ni);
  const pos = new Float32Array(nv * 3), col = new Float32Array(nv * 3);
  for (let i = 0; i < nv * 3; i++) { pos[i] = lo[i % 3] + st[i % 3] * q[i]; col[i] = Math.pow(c8[i] / 255, 2.2); }
  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.BufferAttribute(pos, 3));
  geo.setAttribute('color', new THREE.BufferAttribute(col, 3));
  geo.setIndex(new THREE.BufferAttribute(idx, 1));
  const F = __FRAME__, COLS = __COLS__, N = 360 / __STEP__, ROWS = Math.ceil(N / COLS), SPAN = __SPAN__;
  const canvas = document.createElement('canvas');
  const renderer = new THREE.WebGLRenderer({canvas, alpha: true, antialias: true, preserveDrawingBuffer: true});
  renderer.setPixelRatio(1); renderer.setSize(F, F, false); renderer.setClearColor(0x000000, 0);
  // the same scene as the live map page (daga_simulation/scripts/live_map.py)
  const scene = new THREE.Scene();
  scene.add(new THREE.AmbientLight(0xffffff, 1.0));
  const sun = new THREE.DirectionalLight(0xffffff, 1.5); sun.position.set(-0.5, -0.7, 1.2); scene.add(sun);
  const tilt = new THREE.Group(), yaw = new THREE.Group();
  scene.add(tilt); tilt.add(yaw);
  yaw.add(new THREE.Mesh(geo, new THREE.MeshLambertMaterial({vertexColors: true, flatShading: true, side: THREE.DoubleSide})));
  const shadow = new THREE.Mesh(new THREE.PlaneGeometry(0.70, 0.62),
    new THREE.MeshBasicMaterial({color: 0x000000, transparent: true, opacity: 0.30, depthWrite: false}));
  shadow.position.set(0.006, 0, 0.001); yaw.add(shadow);
  const cam = new THREE.OrthographicCamera(-SPAN / 2, SPAN / 2, SPAN / 2, -SPAN / 2, -50, 50);
  const atlas = document.createElement('canvas'); atlas.width = F * COLS; atlas.height = F * ROWS * 2;
  const ctx = atlas.getContext('2d');
  [-__TILT__ * Math.PI / 180, 0].forEach((t, v) => {
    tilt.rotation.x = t;
    for (let k = 0; k < N; k++) {
      yaw.rotation.z = (90 - k * __STEP__) * Math.PI / 180;
      renderer.render(scene, cam);
      ctx.drawImage(canvas, (k % COLS) * F, (v * ROWS + Math.floor(k / COLS)) * F);
    }
  });
  document.getElementById('out').textContent = 'PNG:' + atlas.toDataURL('image/png');
} catch (e) { document.getElementById('out').textContent = 'ERROR:' + e; }
</script></body></html>"""


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--model', default=os.path.join(PKG, 'meshes', 'kiti_web.bin'))
    ap.add_argument('--out', default=os.path.join(PKG, 'meshes', 'kiti_web_sprites.png'))
    ap.add_argument('--chrome', default=shutil.which('google-chrome') or shutil.which('chromium-browser') or 'google-chrome')
    ap.add_argument('--timeout', type=float, default=300.0)
    a = ap.parse_args()
    with open(a.model, 'rb') as f:
        model = f.read()
    page = PAGE
    for k, v in (('__FRAME__', FRAME), ('__COLS__', COLS), ('__STEP__', STEP_DEG), ('__SPAN__', SPAN_M), ('__TILT__', TILT_DEG)):
        page = page.replace(k, str(v))

    class H(BaseHTTPRequestHandler):
        def do_GET(self):
            body, ctype = (model, 'application/octet-stream') if self.path.startswith('/kiti3d.bin') else (page.encode(), 'text/html')
            self.send_response(200)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *args):
            pass

    srv = HTTPServer(('127.0.0.1', 0), H)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    prof = tempfile.mkdtemp(prefix='kiti_sprites_')
    try:
        out = subprocess.run([a.chrome, '--headless=new', '--no-sandbox', '--user-data-dir=' + prof,
                              '--enable-unsafe-swiftshader', '--ignore-gpu-blocklist', '--virtual-time-budget=60000',
                              '--dump-dom', 'http://127.0.0.1:%d/' % srv.server_address[1]],
                             stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, timeout=a.timeout).stdout.decode('utf-8', 'replace')
    finally:
        srv.shutdown()
        shutil.rmtree(prof, ignore_errors=True)
    m = re.search(r'PNG:data:image/png;base64,([A-Za-z0-9+/=]+)', out)
    if not m:
        err = re.search(r'<pre id="out">([^<]*)', out)
        raise SystemExit('no picture came back from the browser: %s' % (err.group(1)[:300] if err else out[:300]))
    with open(a.out, 'wb') as f:
        f.write(base64.b64decode(m.group(1)))
    print('written %s (%d bytes): %d pictures of %d px, %g m each, every %d degrees, views tilted + top'
          % (a.out, os.path.getsize(a.out), 2 * 360 // STEP_DEG, FRAME, SPAN_M, STEP_DEG))


if __name__ == '__main__':
    main()
