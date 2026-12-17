"""Dark-by-default screens, readable controls and isolated console layout."""
from __future__ import annotations

import json
import re
import shutil
import subprocess
from pathlib import Path

import pytest

from conftest import login

ROOT = Path(__file__).resolve().parents[1]
GUI = ROOT / 'slam_gui'


def test_dark_palette_and_console_layout_are_not_os_dependent():
    css = (GUI / 'styles.css').read_text()
    root = re.search(r':root\s*\{([^}]+)\}', css).group(1)
    assert '--bg:#000000' in root and '--text:#f4f4f6' in root
    assert 'prefers-color-scheme' not in css
    assert 'body.light {' in css and 'color-scheme:light' in css
    # Fixed console sidebar/header must not leak into /navigation and /scan.
    assert '.app > aside{position:fixed' in css
    assert '.app > main{margin-left:252px' in css
    assert '.app > main > header{position:sticky' in css
    assert not re.search(r'(?m)^\s*(?:aside|main|header)\s*\{', css)
    assert 'body.dark > .app > main > header' in css
    assert 'body.dark .csl-bar-fill.csl-red' in css


def test_map_theme_remains_separate_and_nav_controls_stay_readable():
    for name in ('map.html', 'navigation.html', 'scan.html', 'autonomy.html', 'delivery.html'):
        html = (GUI / name).read_text()
        assert 'kiosk_map_theme' in html, name
    css = (GUI / 'navigation.css').read_text()
    assert re.search(r'\.navscreen-side\s*\{[^}]*color:\s*var\(--text', css)
    assert ':root[data-map-theme="light"]' in (GUI / 'map.css').read_text()


def test_named_default_theme_consistent_across_home_and_service():
    base = (ROOT / 'robot_control/templates/base.html').read_text()
    service = (ROOT / 'robot_control/templates/service.html').read_text()
    css = (ROOT / 'robot_control/static/css/style.css').read_text()
    assert "{id:'red'" in base and "{id:'red'" in service
    assert 'if (id === "bw") id = "red"' in base
    assert 'body[data-theme="red"]' in css
    assert 'body[data-theme="light"] { color-scheme:light' in css


@pytest.mark.skipif(not shutil.which('node'), reason='requires Node.js')
def test_console_theme_toggle_and_storage_failure(tmp_path):
    # Execute the real theme controller with a minimal DOM, not a rewritten copy.
    script = (GUI / 'app.js').read_text()
    start = script.index('function applyTheme(dark) {')
    end = script.index('document.getElementById("btn-refresh")', start)
    real = script[start:end]
    harness = r'''
const vm = require('vm');
const code = process.argv[1], initial = process.argv[2], blocked = process.argv[3] === 'yes';
const classes = new Set(['dark']);
const button = {textContent:'', addEventListener(event, cb) { this.click = cb; }};
const context = {document:{body:{classList:{
  toggle(name,on){if(on) classes.add(name); else classes.delete(name)},
  contains(name){return classes.has(name)}
}},getElementById(id){return id === 'btn-theme' ? button : null}},
localStorage:{value:initial,getItem(){if(blocked)throw Error(); return this.value},
setItem(k,v){if(blocked)throw Error(); this.value=v}}};
vm.runInNewContext(code, context);
const first = {classes:[...classes].sort(), text:button.textContent, stored:context.localStorage.value};
button.click();
console.log(JSON.stringify({first, after:{classes:[...classes].sort(), text:button.textContent, stored:context.localStorage.value}}));
'''
    def run(initial, blocked=False):
        result = subprocess.run(['node', '-e', harness, real, initial, 'yes' if blocked else 'no'],
                                check=True, capture_output=True, text=True, timeout=10)
        return json.loads(result.stdout)
    dark = run('dark')
    assert dark['first']['classes'] == ['dark'] and dark['first']['text'] == 'Светлая'
    assert dark['after']['classes'] == ['light'] and dark['after']['stored'] == 'light'
    light = run('light')
    assert light['first']['classes'] == ['light'] and light['first']['text'] == 'Тёмная'
    assert light['after']['classes'] == ['dark'] and light['after']['stored'] == 'dark'
    assert run('', blocked=True)['first']['classes'] == ['dark']


def test_pages_and_styles_are_served_on_both_surfaces(client, kiosk_client, operator):
    login(client)
    for web in (client, kiosk_client):
        for path in ('/devices', '/sensors', '/map', '/scan',
                     '/navigation', '/delivery', '/autonomy'):
            response = web.get(path)
            assert response.status_code == 200, (path, response.status_code)
        response = web.get('/styles.css')
        assert response.status_code == 200
        assert '--bg:#000000' in response.text
    assert client.get('/connections').status_code == 200  # remote-only screen
    console = client.get('/console')
    assert console.status_code == 200 and '<body class="dark">' in console.text


def test_optional_real_browser_theme_and_layout(app, operator):
    import os
    import threading
    from flask import Flask, send_from_directory
    from werkzeug.serving import make_server

    modules = os.environ.get('ZAPRET_THEME_NODE_MODULES')
    executable = os.environ.get('ZAPRET_THEME_CHROMIUM')
    if not modules or not executable or not shutil.which('node'):
        pytest.skip('set ZAPRET_THEME_NODE_MODULES and ZAPRET_THEME_CHROMIUM for Chromium check')
    application = Flask(__name__)
    @application.get('/<path:name>')
    def assets(name):
        return send_from_directory(GUI, name)
    server = make_server('127.0.0.1', 0, application, threaded=True)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    remote = make_server('127.0.0.1', 0, app, threaded=True)
    remote_thread = threading.Thread(target=remote.serve_forever, daemon=True)
    thread.start()
    remote_thread.start()
    try:
        result = subprocess.run(['node', str(ROOT / 'tests/js/dark_theme_browser.cjs'),
                                 f'http://127.0.0.1:{server.server_port}',
                                 f'http://127.0.0.1:{remote.server_port}'],
                                capture_output=True, text=True, timeout=90)
        assert result.returncode == 0, result.stdout + result.stderr
    finally:
        server.shutdown()
        remote.shutdown()
        thread.join(timeout=5)
        remote_thread.join(timeout=5)
