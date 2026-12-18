#!/usr/bin/env python3
"""
live_map.py - READ-ONLY live satellite map of a DAGA mission of the Jackal (simulated or real).

Serves one web page (Leaflet, Google satellite (live) / OpenStreetMap) on
http://<ROS_IP>:<port>/ and a JSON state at /state, polled every 0.5 s.
Open it in Firefox on the VM or in any browser on the Windows PC.

Shows ONLY THE CURRENT MISSION: PLANNED path (MATLAB/DAGA initial route + every
reroute route), EXECUTED path (rover GPS track), remaining Pixhawk mission,
obstacle estimates from the 8-value reroute requests (with the DAGA radius
circle), goal, the operator's enable of the Jackal, the rover's ground speed (m/s and km/h, from the
Pixhawk's own estimate), DAGA status strings and the LiDAR front_min.
A new mission (new initial route or ALREADY_AT_GOAL) clears all of it; older
missions are kept in the 'previous missions' layer (off by default).

Only subscribes to topics. It never calls a MAVROS service and sends nothing
to the vehicle.
"""
import json
import gzip
import hashlib
import os
import re
import math
import threading
import time
import socketserver
from http.server import BaseHTTPRequestHandler, HTTPServer

import rospy
from geometry_msgs.msg import TwistStamped
from mavros_msgs.msg import State, WaypointList
from sensor_msgs.msg import LaserScan, NavSatFix
from std_msgs.msg import Float64, Float64MultiArray, String

LOCK = threading.Lock()
S = dict(rover=None, hdg=None, trail=[], initial=None, reroutes=[], requests=[], epoch=0, field_wps=[],
         goal=None, goal_status='', mission=[], mission_seq=0, mode='', armed=False, connected=False, enable='', status={}, front_min=None)
HIST = []                      # previous missions: dict(id, initial, reroutes, trail)
WP = dict(last=None, seq=0, hidden=None)   # last FCU mission seen; 'hidden' = old mission not shown
VEL = dict(v=None, t=0.0)      # ground speed (m/s) and when it arrived (time.monotonic)
SPEED_STALE_S = 3.0            # no velocity message for this long: the page shows '-', not an old number


def new_mission(initial, goal):
    """Start a new mission view: archive the current one and clear every layer."""
    if S['initial'] or S['trail']:
        HIST.append(dict(id=S['initial']['id'] if S['initial'] else None,
                         initial=S['initial']['pts'] if S['initial'] else [],
                         reroutes=[r['pts'] for r in S['reroutes']], trail=list(S['trail'])))
        del HIST[:-20]
    S['epoch'] += 1
    S['initial'], S['reroutes'], S['requests'], S['goal'] = initial, [], [], goal
    S['trail'] = [S['rover']] if S['rover'] else []
    S['mission'], S['mission_seq'] = [], 0
    WP['hidden'] = WP['last']      # the FCU still holds the old mission until the new upload


def route_from(data):
    """v2.2 layout: [mission_id, N, lat1, lon1, ..., latN, lonN]."""
    d = list(data)
    if len(d) < 2:
        return None
    rid, n = int(round(d[0])), int(round(d[1]))
    if n < 1 or len(d) < 2 + 2 * n:
        return None
    return dict(id=rid, pts=[[d[2 + 2 * i], d[3 + 2 * i]] for i in range(n)])


def fix_cb(m):
    if not (math.isfinite(m.latitude) and math.isfinite(m.longitude)):
        return
    with LOCK:
        S['rover'] = [m.latitude, m.longitude]
        t = S['trail']
        if not t or abs(t[-1][0] - m.latitude) + abs(t[-1][1] - m.longitude) > 2e-6:
            t.append([m.latitude, m.longitude])
            del t[:-5000]


def hdg_cb(m):
    with LOCK:
        S['hdg'] = m.data


def vel_cb(m):
    """/mavros/local_position/velocity_local (EKF, east / north / up): horizontal ground speed."""
    v = math.hypot(m.twist.linear.x, m.twist.linear.y)
    if math.isfinite(v):
        with LOCK:
            VEL['v'], VEL['t'] = v, time.monotonic()


def speed_now():
    """Ground speed for the page (m/s), or None when the vehicle sends none. Call with LOCK held."""
    if VEL['v'] is None or time.monotonic() - VEL['t'] > SPEED_STALE_S:
        return None
    return round(VEL['v'], 3)


def state_cb(m):
    with LOCK:
        S['mode'], S['armed'], S['connected'] = m.mode, m.armed, m.connected


def enable_cb(m):
    with LOCK:
        S['enable'] = m.data


def initial_cb(m):
    r = route_from(m.data)
    if r:
        with LOCK:
            cur = S['initial']
            if cur and cur['id'] == r['id'] and cur['pts'] == r['pts'] and \
                    S['goal_status'].startswith(('EN_ROUTE', 'REROUTING')):
                return                         # same route re-published while it is running
            new_mission(r, r['pts'][-1])


def goal_check_cb(m):
    if m.data.startswith('ALREADY_AT_GOAL'):
        with LOCK:
            new_mission(None, S['rover'])


def field_wps_cb(m):
    """/field_recorder/waypoints: [0, N, lat1, lon1, ...] (field route recorder)."""
    r = route_from(m.data)
    with LOCK:
        S['field_wps'] = r['pts'] if r else []


def reroute_cb(m):
    r = route_from(m.data)
    if r:
        with LOCK:
            S['reroutes'].append(r)
            S['goal'] = r['pts'][-1]


def request_cb(m):
    """8 values: [id, cur_lat, cur_lon, goal_lat, goal_lon, obs_lat, obs_lon, radius_m]."""
    d = list(m.data)
    if len(d) >= 8:
        with LOCK:
            S['requests'].append(dict(id=int(round(d[0])), cur=[d[1], d[2]], obs=[d[5], d[6]],
                                      radius=d[7]))


def wps_cb(m):
    """Mission that is really loaded in the FCU (item 0 = home is skipped)."""
    pts = [[w.x_lat, w.y_long] for w in m.waypoints[1:] if w.command == 16]
    with LOCK:
        WP['last'], WP['seq'] = pts, m.current_seq
        if WP['hidden'] is not None and pts == WP['hidden']:
            return                             # old mission of a previous DAGA mission
        WP['hidden'] = None
        S['mission'], S['mission_seq'] = pts, m.current_seq
        if pts and S['goal'] is None:
            S['goal'] = pts[-1]


def goal_status_cb(m):
    with LOCK:
        S['goal_status'] = m.data


def status_cb(name):
    def cb(m):
        with LOCK:
            S['status'][name] = m.data
            if name == 'initial' and m.data.startswith('INITIAL_UPLOADED') and WP['hidden'] is not None:
                WP['hidden'] = None            # new upload (may be identical to the old one)
                if WP['last'] is not None:
                    S['mission'], S['mission_seq'] = WP['last'], WP['seq']
    return cb


def scan_cb(m):
    best = float('inf')
    a = m.angle_min
    lim = math.radians(35)
    for r in m.ranges:
        if abs(a) <= lim and m.range_min <= r <= m.range_max:
            best = min(best, r)
        a += m.angle_increment
    with LOCK:
        S['front_min'] = None if best == float('inf') else round(best, 2)


PAGE = r"""<!DOCTYPE html>
<html><head><meta charset="utf-8"><title>DAGA live map</title>
<meta name="viewport" content="width=device-width, initial-scale=1">
<link rel="stylesheet" href="https://unpkg.com/leaflet@1.9.4/dist/leaflet.css">
<script src="https://unpkg.com/leaflet@1.9.4/dist/leaflet.js"></script>
__GOOGLE_TAGS__<style>html,body,#map{height:100%;margin:0}
#panel{position:absolute;top:10px;left:50px;z-index:1000;background:rgba(255,255,255,.92);
padding:8px 12px;border-radius:6px;font:13px/1.45 system-ui,sans-serif;min-width:260px}
#goalbanner{display:none;position:absolute;top:10px;left:50%;transform:translateX(-50%);z-index:1001;
background:#1b5e20;color:#fff;padding:10px 22px;border-radius:8px;font:bold 18px system-ui,sans-serif;
box-shadow:0 2px 10px rgba(0,0,0,.5)}
#speed{font-size:24px;font-weight:700;line-height:1.25}#speed small{font-size:15px;font-weight:600;color:#444}
#panel b{display:inline-block;min-width:92px}.legend span{display:inline-block;width:18px;height:4px;
margin-right:6px;vertical-align:middle}
#kiti3d{position:absolute;left:0;top:0;width:100%;height:100%;z-index:650;pointer-events:none}</style></head>
<body><div id="map"></div><canvas id="kiti3d"></canvas><div id="panel">loading…</div><div id="goalbanner"></div>
<script>
const osm = L.tileLayer('https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png',
  {maxZoom: 21, maxNativeZoom: 19, attribution: '&copy; OpenStreetMap'});
// Google's live satellite map (Maps JavaScript API, the user's own key, see google_maps_key()):
// the background the DAGA maps were cut from. Esri World Imagery was taken out on 2026-12-17 (the
// user's word): its picture lies several metres off the DAGA maps here. Without a key the page
// shows OpenStreetMap.
const gsat = (window.google && google.maps && L.gridLayer.googleMutant)
  ? L.gridLayer.googleMutant({type: 'satellite', maxZoom: 21}) : null;
const map = L.map('map', {layers: [gsat || osm], maxZoom: 21}).setView([__LAT__, __LON__], 19);
const bases = {'OpenStreetMap': osm};
L.control.layers(gsat ? Object.assign({'Satellite (Google, live)': gsat}, bases) : bases).addTo(map);
// The picture the DAGA map was drawn from (maps/mapN_raw.png, cut from Google Earth), laid at
// the map's own corner coordinates (imageBounds): the grid fits it by construction.
const RAW = __RAW__;
map.createPane('raw'); map.getPane('raw').style.zIndex = 350;      // above the tiles, below the drawings
const rawLayer = RAW ? L.imageOverlay('/raw.png', RAW, {pane: 'raw', attribution: 'map picture: Google Earth'}) : null;   // OFF by default
L.control.scale({imperial: false}).addTo(map);
const COLORS = ['#ff9800', '#e040fb', '#00e5ff', '#ffeb3b', '#76ff03', '#ff5252'];
const trail = L.polyline([], {color: '#c6ff00', weight: 3, opacity: .95}).addTo(map);
const initial = L.polyline([], {color: '#2196f3', weight: 4, dashArray: '8 6'}).addTo(map);
const mission = L.polyline([], {color: '#ffffff', weight: 2, dashArray: '2 6', opacity: .9}).addTo(map);
const rerouteLayer = L.layerGroup().addTo(map), obsLayer = L.layerGroup().addTo(map);
const mapLayer = L.layerGroup().addTo(map); let mapDrawn = false;
const prevLayer = L.layerGroup();          // previous missions: OFF by default
const fieldLayer = L.layerGroup().addTo(map); let nField = -1;
const overlays = {'DAGA map (blocked cells)': mapLayer, 'previous missions': prevLayer};
if (rawLayer) overlays['map picture (maps/mapN_raw.png)'] = rawLayer;
L.control.layers(null, overlays, {collapsed: false, position: 'bottomright'}).addTo(map);
let goal = null, rover = null, follow = true, nRe = -1, nReq = -1, epoch = -1;
async function drawHistory() {
  prevLayer.clearLayers();
  try { (await (await fetch('/history')).json()).forEach(h => {
    if (h.initial.length) L.polyline(h.initial, {color: '#90a4ae', weight: 2, dashArray: '6 6'})
      .bindTooltip('previous mission ' + h.id + ' planned').addTo(prevLayer);
    h.reroutes.forEach(r => L.polyline(r, {color: '#bcaaa4', weight: 2}).addTo(prevLayer));
    if (h.trail.length) L.polyline(h.trail, {color: '#cfd8dc', weight: 2, opacity: .7})
      .bindTooltip('previous mission ' + h.id + ' executed').addTo(prevLayer);
  }); } catch (e) {}
}
map.on('dragstart', () => follow = false);
function roverIcon(h) {
  return L.divIcon({className: '', iconSize: [28, 28], iconAnchor: [14, 14], html:
   `<svg width="28" height="28" viewBox="-14 -14 28 28" style="transform:rotate(${h || 0}deg)">
    <polygon points="0,-12 8,10 0,5 -8,10" fill="#00e676" stroke="#000" stroke-width="1.5"/></svg>`});
}
async function tick() {
  let s;
  try { s = await (await fetch(mapDrawn ? '/state' : '/state?full=1')).json(); } catch (e) { setTimeout(tick, 1000); return; }
  if (!mapDrawn && s.map_cells) { mapDrawn = true;
    s.map_cells.forEach(q => L.polygon(q, {color: '#ff1744', weight: 0.5, fillOpacity: 0.18}).addTo(mapLayer)); }
  if (s.rover) {
    if (!rover) { rover = L.marker(s.rover, {icon: roverIcon(s.hdg)}).addTo(map); map.setView(s.rover, 19); }
    rover.setLatLng(s.rover); rover.setIcon(roverIcon(s.hdg));
    // the KITI 3D model (module script below) replaces the arrow while it is shown
    const k3 = window.KITI3D && KITI3D.update(s.rover, s.hdg);
    rover.setOpacity(k3 ? 0 : 1);
    if (follow) map.panTo(s.rover, {animate: false});
  }
  if (s.epoch !== epoch) {                 // new mission: clear everything of the old one
    epoch = s.epoch; initial.setLatLngs(s.initial ? s.initial.pts : []);
    rerouteLayer.clearLayers(); obsLayer.clearLayers(); nRe = -1; nReq = -1;
    if (goal && !s.goal) { goal.remove(); goal = null; }
    drawHistory();
  }
  trail.setLatLngs(s.trail);
  const fk = JSON.stringify(s.field_wps);
  if (fk !== nField) { nField = fk; fieldLayer.clearLayers();
    if (s.field_wps.length) {
      L.polyline(s.field_wps, {color: '#e040fb', weight: 2}).addTo(fieldLayer);
      s.field_wps.forEach((p, i) => L.circleMarker(p, {radius: 5, color: '#e040fb', fillOpacity: .9})
        .bindTooltip('field wp ' + (i + 1)).addTo(fieldLayer));
    } }
  mission.setLatLngs(s.rover && s.mission.length ? [s.rover].concat(s.mission.slice(Math.max(0, s.mission_seq - 1))) : s.mission);
  if (s.reroutes.length !== nRe) {
    nRe = s.reroutes.length; rerouteLayer.clearLayers();
    s.reroutes.forEach((r, i) => {
      const c = COLORS[i % COLORS.length];
      L.polyline(r.pts, {color: c, weight: 4}).bindTooltip('planned reroute ' + (i + 1) + ' (MATLAB)').addTo(rerouteLayer);
      r.pts.forEach(p => L.circleMarker(p, {radius: 3, color: c}).addTo(rerouteLayer));
    });
  }
  if (s.requests.length !== nReq) {
    nReq = s.requests.length; obsLayer.clearLayers();
    s.requests.forEach(q => {
      L.circle(q.obs, {radius: q.radius, color: '#f44336', fillOpacity: .25}).addTo(obsLayer);
      L.circleMarker(q.obs, {radius: 5, color: '#f44336', fillOpacity: 1})
        .bindTooltip('obstacle (request ' + q.id + ')').addTo(obsLayer);
    });
  }
  if (s.goal) { if (!goal) goal = L.marker(s.goal).bindTooltip('GOAL').addTo(map); goal.setLatLng(s.goal); }
  const gb = document.getElementById('goalbanner');
  if (s.goal_status.startsWith('GOAL_REACHED')) {
    const kv = Object.fromEntries(s.goal_status.split(' ').slice(1).map(x => x.split('=')));
    gb.style.background = '#1b5e20';
    gb.innerHTML = '&#10004; GOAL REACHED &nbsp;·&nbsp; ' + kv.dist + ' from goal &nbsp;·&nbsp; ' + kv.time +
      ' &nbsp;·&nbsp; reroutes ' + kv.reroutes; gb.style.display = 'block';
  } else if (s.goal_status.startsWith('GOAL_BLOCKED')) {
    const kv = Object.fromEntries(s.goal_status.split(' ').slice(1).map(x => x.split('=')));
    gb.innerHTML = '&#9888; GOAL BLOCKED by an obstacle &nbsp;·&nbsp; stopped ' + kv.dist + ' from goal (stopped, no reroute)';
    gb.style.background = '#e65100'; gb.style.display = 'block';
  } else if (s.goal_status.startsWith('ALREADY_AT_GOAL')) {
    const kv = Object.fromEntries(s.goal_status.split(' ').slice(1).map(x => x.split('=')));
    gb.style.background = '#1b5e20';
    gb.innerHTML = '&#10004; ALREADY AT GOAL &nbsp;·&nbsp; ' + kv.dist + ' from goal (no route needed)';
    gb.style.display = 'block';
  } else gb.style.display = 'none';
  const st = s.status;
  document.getElementById('panel').innerHTML =
    `<div><b>speed</b><span id="speed">${s.speed != null ? s.speed.toFixed(2) + ' m/s <small>(' + (s.speed * 3.6).toFixed(1) + ' km/h)</small>' : '-'}</span></div>` +
    `<b>enable</b>${s.enable || '-'} ${s.connected ? '' : ' &nbsp; Pixhawk (position) NOT connected'}<br>` +
    `<b>position</b>${s.rover ? s.rover[0].toFixed(7) + ', ' + s.rover[1].toFixed(7) : '-'}<br>` +
    `<b>heading</b>${s.hdg != null ? s.hdg.toFixed(0) + '°' : '-'} &nbsp; <b style="min-width:0">front_min</b> ${s.front_min ?? '-'} m<br>` +
    `<b>initial</b>${st.initial || '-'}<br><b>jetson</b>${st.jetson || '-'}<br><b>MATLAB</b>${st.matlab || '-'}<br>` +
    `<b>goal</b>${s.goal_status || '-'}<br><b>reroutes</b>${s.reroutes.length} &nbsp; <b style="min-width:0">requests</b> ${s.requests.length}<br>` +
    `<div class="legend"><b style="min-width:0">current mission only</b><br>` +
    `<span style="background:#2196f3"></span>Planned path (MATLAB initial)<br>` +
    `<span style="background:#ff9800"></span>Planned reroutes (MATLAB)<br>` +
    `<span style="background:#c6ff00"></span>Executed path (rover GPS)<br>` +
    `<span style="background:#fff;border:1px solid #888"></span>remaining mission in Pixhawk<br>` +
    `<span style="background:#f44336"></span>obstacle (reroute request)` +
    (s.field_wps.length ? `<br><span style="background:#e040fb"></span>field recorder waypoints (${s.field_wps.length})` : '') +
    `</div>` +
    `<a href="#" onclick="follow=true;return false">follow rover</a>` +
    (window.KITI3D ? ` &nbsp; <a href="#" onclick="KITI3D.next();return false">KITI 3D: ${KITI3D.label()}</a>` : '');
  setTimeout(tick, 500);
}
tick();
</script>
<script type="module">
// ---- the KITI 3D model on the map (display only) ------------------------------------------------
// The same look as in Gazebo and RViz, at the rover's GPS position, turned by its compass heading.
//  * With WebGL: the model itself (/kiti3d.bin, made by daga_jackal/scripts/
//    kiti_web_model_make.py) drawn live with three.js on a see-through canvas over the map.
//  * Without WebGL (e.g. Chrome in a virtual machine without a graphics card): pictures of the
//    same model drawn beforehand from 72 directions (/kiti3d_sprites.png, made by
//    kiti_web_sprites_make.py); the one for the heading is shown.
// True size on this map is only a few pixels (9 at the closest zoom), so the model is drawn
// ENLARGE times larger at every zoom: it grows and shrinks with the map like a real thing. Only
// far out, where it would fall under MIN_PX, it stays that small size. The panel says the factor. Views: tilted (seen a little from the south, so the sides show), top,
// off. The map itself stays flat. With neither file the green arrow stays.
const MODEL = __KITI3D__, SPRITES = __KITI3D_SPRITES__;
const LENGTH = 0.64, ENLARGE = 4, MIN_PX = 10, VIEWS = ['tilted', 'top', 'off'], TILT = 40 * Math.PI / 180;
let view = VIEWS.indexOf(localStorage.getItem('kiti3d_view')); if (view < 0) view = 0;
let ll = null, hdg = 0, factor = 1, how = '';
function scale() {                                   // pixels per metre the model is drawn with
  const ppm = 256 * Math.pow(2, map.getZoom()) / (40075016.686 * Math.cos(ll[0] * Math.PI / 180));
  factor = Math.max(ENLARGE, MIN_PX / (LENGTH * ppm));
  return ppm * factor;
}
async function webgl() {
  const THREE = await import('https://unpkg.com/three@0.160.0/build/three.module.js');
  const buf = await (await fetch(MODEL)).arrayBuffer();
  const dv = new DataView(buf);
  if (new TextDecoder().decode(new Uint8Array(buf, 0, 7)) !== 'KITI3D1') throw new Error('not a KITI model file');
  const nv = dv.getUint32(8, true), ni = dv.getUint32(12, true);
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
  const canvas = document.getElementById('kiti3d');
  const renderer = new THREE.WebGLRenderer({canvas, alpha: true, antialias: true});
  renderer.setClearColor(0x000000, 0);
  // the same scene is in daga_jackal/scripts/kiti_web_sprites_make.py: keep them alike
  const scene = new THREE.Scene();
  scene.add(new THREE.AmbientLight(0xffffff, 1.0));
  const sun = new THREE.DirectionalLight(0xffffff, 1.5); sun.position.set(-0.5, -0.7, 1.2); scene.add(sun);
  const tilt = new THREE.Group(), yaw = new THREE.Group();           // screen <- tilt <- heading <- base_link
  scene.add(tilt); tilt.add(yaw);
  yaw.add(new THREE.Mesh(geo, new THREE.MeshLambertMaterial({vertexColors: true, flatShading: true, side: THREE.DoubleSide})));
  const shadow = new THREE.Mesh(new THREE.PlaneGeometry(0.70, 0.62),
    new THREE.MeshBasicMaterial({color: 0x000000, transparent: true, opacity: 0.30, depthWrite: false}));
  shadow.position.set(0.006, 0, 0.001); yaw.add(shadow);
  const cam = new THREE.OrthographicCamera(-1, 1, 1, -1, -5000, 5000);
  how = 'live 3D';
  return () => {
    const W = canvas.clientWidth, H = canvas.clientHeight;
    if (canvas.width !== Math.round(W * devicePixelRatio) || canvas.height !== Math.round(H * devicePixelRatio)) {
      renderer.setPixelRatio(devicePixelRatio); renderer.setSize(W, H, false); }
    if (!ll || VIEWS[view] === 'off') { renderer.clear(); return; }
    const p = map.latLngToContainerPoint(ll);
    cam.left = -p.x; cam.right = W - p.x; cam.top = p.y; cam.bottom = p.y - H; cam.updateProjectionMatrix();
    tilt.scale.setScalar(scale());
    tilt.rotation.x = VIEWS[view] === 'tilted' ? -TILT : 0;          // up (+Z) leans to the top of the screen
    yaw.rotation.z = (90 - (hdg || 0)) * Math.PI / 180;              // compass heading -> turn from east
    renderer.render(scene, cam);
  };
}
async function sprites() {
  // 12 x 12 square pictures: rows 0-5 tilted view, rows 6-11 top view; picture k of a view shows
  // compass heading 5*k degrees and covers SPAN x SPAN metres round the rover's origin.
  const COLS = 12, ROWS = 6, STEP = 5, SPAN = 2.2;
  await new Promise((ok, bad) => { const im = new Image(); im.onload = ok; im.onerror = () => bad(new Error('no picture file')); im.src = SPRITES; });
  const el = document.createElement('div');
  el.style.cssText = 'position:absolute;z-index:650;pointer-events:none;display:none;background-repeat:no-repeat;background-image:url(' + SPRITES + ')';
  document.body.appendChild(el);
  how = 'pictures';
  return () => {
    if (!ll || VIEWS[view] === 'off') { el.style.display = 'none'; return; }
    const p = map.latLngToContainerPoint(ll), S = SPAN * scale();
    const k = ((Math.round((hdg || 0) / STEP) % (360 / STEP)) + 360 / STEP) % (360 / STEP);
    const row = (VIEWS[view] === 'top' ? ROWS : 0) + Math.floor(k / COLS);
    el.style.display = 'block';
    el.style.left = (p.x - S / 2) + 'px'; el.style.top = (p.y - S / 2) + 'px';
    el.style.width = el.style.height = S + 'px';
    el.style.backgroundSize = (COLS * S) + 'px ' + (2 * ROWS * S) + 'px';
    el.style.backgroundPosition = (-(k % COLS) * S) + 'px ' + (-row * S) + 'px';
  };
}
(async () => {
  let draw = null;
  if (MODEL) try { draw = await webgl(); } catch (e) { console.warn('KITI 3D: no live 3D drawing here (' + e + ')'); }
  if (!draw && SPRITES) try { draw = await sprites(); } catch (e) { console.warn('KITI 3D: no pictures either (' + e + ')'); }
  if (!draw) return;                                  // the arrow stays
  map.on('move zoom zoomend viewreset resize', draw);
  window.addEventListener('resize', draw);
  window.KITI3D = {
    update(latlng, h) { ll = latlng; hdg = h; draw(); return VIEWS[view] !== 'off'; },
    next() { view = (view + 1) % VIEWS.length; localStorage.setItem('kiti3d_view', VIEWS[view]); draw(); },
    label() { return VIEWS[view] + (VIEWS[view] === 'off' ? '' : ' (' + how + (factor > 1.05 ? ', drawn x' + factor.toFixed(1) : ', true size') + ')'); }
  };
})();
</script></body></html>
"""


class ThreadingHTTPServer(socketserver.ThreadingMixIn, HTTPServer):
    """One thread per request. Python 3.7+ has this class in http.server; it is spelled out
    here so the live map also runs on Python 3.6 (Ubuntu 18.04, ROS Melodic)."""
    daemon_threads = True


class Handler(BaseHTTPRequestHandler):
    page = b''
    raw = b''            # maps/mapN_raw.png, the picture the DAGA map was drawn from
    model = b''          # the KITI 3D model for the page, gzip-compressed (see kiti_model())
    model_tag = ''       # its fingerprint: part of its address, so the browser may keep it for good
    sprites = b''        # pictures of that model from 72 directions (PNG), for browsers without WebGL
    sprites_tag = ''

    def do_GET(self):
        if self.path.startswith('/history'):
            with LOCK:
                body = json.dumps(HIST).encode()
            ctype = 'application/json'
        elif self.path.startswith('/state'):
            with LOCK:
                d = dict(S) if 'full=1' in self.path else {k: v for k, v in S.items() if k != 'map_cells'}
                d['speed'] = speed_now()
                body = json.dumps(d).encode()
            ctype = 'application/json'
        elif self.path in ('/', '/index.html'):
            body, ctype = self.page, 'text/html; charset=utf-8'
        elif self.path.startswith('/raw.png') and self.raw:
            body, ctype = self.raw, 'image/png'
        elif ((self.path.startswith('/kiti3d.bin') and self.model)
              or (self.path.startswith('/kiti3d_sprites.png') and self.sprites)):
            # The address carries the file's fingerprint (?v=...), so the browser keeps the file
            # in its cache and does not ask again; a rebuilt file gets a new address.
            png = self.path.startswith('/kiti3d_sprites.png')
            body, tag = (self.sprites, self.sprites_tag) if png else (self.model, self.model_tag)
            etag = '"%s"' % tag
            fresh = self.headers.get('If-None-Match') == etag
            self.send_response(304 if fresh else 200)
            self.send_header('ETag', etag)
            self.send_header('Cache-Control', 'public, max-age=31536000, immutable')
            if not fresh:
                self.send_header('Content-Type', 'image/png' if png else 'application/octet-stream')
                if not png:
                    self.send_header('Content-Encoding', 'gzip')
                self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            if not fresh:
                self.wfile.write(body)
            return
        else:
            self.send_error(404)
            return
        self.send_response(200)
        self.send_header('Content-Type', ctype)
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, *a):
        pass


def map_cells(map_id):
    """DAGA map blocked cells as lat/lon quads (same calibration as MATLAB/Gazebo)."""
    try:
        from daga_jackal import daga_geo as geo
        cfg = geo.map_config(map_id)
        cal = geo.compute_calibration(cfg)
        G = geo.load_binary_map(cfg)
        quads = []
        for r in range(len(G)):
            for c in range(len(G[0])):
                if G[r][c]:
                    q = []
                    for dr, dc in ((-.5, -.5), (-.5, .5), (.5, .5), (.5, -.5)):
                        e, n = geo.grid_to_enu(r + 1 + dr, c + 1 + dc, cfg, cal)
                        q.append(list(geo.local_enu_to_wgs84(cfg['refGps'][0], cfg['refGps'][1], e, n)))
                    quads.append(q)
        return quads
    except Exception as e:  # map overlay is optional
        rospy.logwarn('live_map: no DAGA map overlay (%s)', e)
        return []


GOOGLE_TAGS = ('<script src="https://maps.googleapis.com/maps/api/js?key=%s&v=weekly"></script>\n'
               '<script src="https://unpkg.com/leaflet.gridlayer.googlemutant@0.16.0/dist/Leaflet.GoogleMutant.js"></script>\n')


def google_maps_key():
    """The user's Google Maps JavaScript API key, or ''. It is read from a file outside the
    workspace (~google_maps_key_file, default ~/.daga_google_maps_key) so that it never gets into
    the code, a zip or a log. Restrict the key in the Google Cloud console to this page's address
    (http://<VM IP>:<port>/*) and to the Maps JavaScript API."""
    path = os.path.expanduser(rospy.get_param('~google_maps_key_file', '~/.daga_google_maps_key'))
    try:
        with open(path) as f:
            key = f.read().strip()
    except (IOError, OSError):
        return ''
    if not re.match(r'^[A-Za-z0-9_-]{20,80}$', key):
        rospy.logwarn('live_map: %s does not hold a Google Maps key (ignored)', path)
        return ''
    return key


def raw_picture(map_id):
    """(PNG bytes, [[south, west], [north, east]]) of maps/mapN_raw.png, or (b'', None)."""
    try:
        from daga_jackal import daga_geo as geo
        cfg = geo.map_config(map_id)
        path = cfg['mapFile'][:-len('.png')] + '_raw.png'
        north, south, west, east = cfg['imageBounds']
        with open(path, 'rb') as f:
            return f.read(), [[south, west], [north, east]]
    except Exception as e:  # the picture is optional
        rospy.loginfo('live_map: no map picture under the grid (%s)', e)
        return b'', None


def kiti_model():
    """(gzip bytes, fingerprint) of the KITI 3D model for the page, or (b'', ''). The file is
    ~rover_model_file, default meshes/kiti_web.bin of the package daga_jackal (made by its
    scripts/kiti_web_model_make.py). Display only; without it the page shows the arrow."""
    path = rospy.get_param('~rover_model_file', '')
    try:
        if not path:
            import rospkg
            path = os.path.join(rospkg.RosPack().get_path('daga_jackal'), 'meshes', 'kiti_web.bin')
        with open(os.path.expanduser(path), 'rb') as f:
            data = f.read()
        if data[:7] != b'KITI3D1':
            raise ValueError('not a KITI model file')
        return gzip.compress(data, 9), hashlib.sha1(data).hexdigest()[:16]
    except Exception as e:  # the model is optional
        rospy.loginfo('live_map: no KITI 3D model, the rover is an arrow (%s)', e)
        return b'', ''


def kiti_sprites():
    """(PNG bytes, fingerprint) of the pictures of the KITI 3D model from 72 directions, or
    (b'', ''). ~rover_sprites_file, default meshes/kiti_web_sprites.png of daga_jackal
    (made by its scripts/kiti_web_sprites_make.py). Shown where the browser has no WebGL."""
    path = rospy.get_param('~rover_sprites_file', '')
    try:
        if not path:
            import rospkg
            path = os.path.join(rospkg.RosPack().get_path('daga_jackal'), 'meshes', 'kiti_web_sprites.png')
        with open(os.path.expanduser(path), 'rb') as f:
            data = f.read()
        if data[:8] != b'\x89PNG\r\n\x1a\n':
            raise ValueError('not a PNG file')
        return data, hashlib.sha1(data).hexdigest()[:16]
    except Exception as e:  # optional
        rospy.loginfo('live_map: no KITI pictures for browsers without WebGL (%s)', e)
        return b'', ''


def main():
    rospy.init_node('live_map')
    port = int(rospy.get_param('~port', 8080))
    lat0 = float(rospy.get_param('~center_lat', 23.876769444))
    lon0 = float(rospy.get_param('~center_lon', 90.320416667))
    S['map_cells'] = map_cells(int(rospy.get_param('~map_id', 1)))
    map_id = int(rospy.get_param('~map_id', 1))
    Handler.raw, raw_bounds = raw_picture(map_id) if rospy.get_param('~map_picture', True) else (b'', None)
    key = google_maps_key() if rospy.get_param('~google_satellite', True) else ''
    if rospy.get_param('~rover_model', False):     # no 3D web model of the Jackal in this package: an arrow
        Handler.model, Handler.model_tag = kiti_model()
        Handler.sprites, Handler.sprites_tag = kiti_sprites()
    rospy.loginfo('live_map: rover = %s', 'KITI 3D model (%d kB), pictures for browsers without WebGL (%d kB)'
                  % (len(Handler.model) // 1024, len(Handler.sprites) // 1024) if Handler.model or Handler.sprites else 'arrow')
    rospy.loginfo('live_map: background = %s', 'Google satellite (live)' if key else 'OpenStreetMap (no Google key)')
    Handler.page = (PAGE.replace('__LAT__', repr(lat0)).replace('__LON__', repr(lon0))
                    .replace('__RAW__', json.dumps(raw_bounds))
                    .replace('__KITI3D__', json.dumps('/kiti3d.bin?v=' + Handler.model_tag if Handler.model else None))
                    .replace('__KITI3D_SPRITES__', json.dumps('/kiti3d_sprites.png?v=' + Handler.sprites_tag if Handler.sprites else None))
                    .replace('__GOOGLE_TAGS__', GOOGLE_TAGS % key if key else '').encode())
    rospy.Subscriber('/mavros/global_position/global', NavSatFix, fix_cb, queue_size=1)
    rospy.Subscriber('/mavros/global_position/compass_hdg', Float64, hdg_cb, queue_size=1)
    rospy.Subscriber('/mavros/local_position/velocity_local', TwistStamped, vel_cb, queue_size=1)
    rospy.Subscriber('/mavros/state', State, state_cb, queue_size=1)
    rospy.Subscriber(rospy.get_param('~enable_state_topic', '/jackal_base_bridge/state'), String, enable_cb,
                     queue_size=5)
    rospy.Subscriber('/daga/initial/route', Float64MultiArray, initial_cb, queue_size=5)
    rospy.Subscriber('/daga/initial/goal_check', String, goal_check_cb, queue_size=5)
    rospy.Subscriber('/field_recorder/waypoints', Float64MultiArray, field_wps_cb, queue_size=1)
    rospy.Subscriber('/daga/reroute/route', Float64MultiArray, reroute_cb, queue_size=5)
    rospy.Subscriber('/daga/reroute/request', Float64MultiArray, request_cb, queue_size=5)
    rospy.Subscriber('/mavros/mission/waypoints', WaypointList, wps_cb, queue_size=1)
    rospy.Subscriber('/daga/initial/status', String, status_cb('initial'), queue_size=5)
    rospy.Subscriber('/jackal_sim/goal_status', String, goal_status_cb, queue_size=5)
    rospy.Subscriber('/daga/reroute/jetson_status', String, status_cb('jetson'), queue_size=5)
    rospy.Subscriber('/daga/reroute/matlab_status', String, status_cb('matlab'), queue_size=5)
    rospy.Subscriber('/scan', LaserScan, scan_cb, queue_size=1)
    srv = ThreadingHTTPServer(('0.0.0.0', port), Handler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    import os
    host = os.environ.get('ROS_IP') or os.environ.get('ROS_HOSTNAME') or 'localhost'
    rospy.logwarn('DAGA live map (read-only): open http://%s:%d  (VM Firefox or Windows browser)', host, port)
    rospy.spin()
    srv.shutdown()


if __name__ == '__main__':
    main()
