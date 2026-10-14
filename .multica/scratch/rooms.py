"""Capture one screenshot per room using the viewer's room presets."""
import sys
from playwright.sync_api import sync_playwright

rooms = sys.argv[1].split(',') if len(sys.argv) > 1 else [
    'living', 'kitchen', 'bath_a', 'bath_b', 'bed_a', 'bed_b', 'bed_c']
prefix = sys.argv[2] if len(sys.argv) > 2 else 'room'
with sync_playwright() as p:
    b = p.chromium.launch(executable_path='/usr/bin/google-chrome', headless=True,
                          args=['--no-sandbox', '--use-angle=swiftshader', '--enable-unsafe-swiftshader'])
    pg = b.new_page(viewport={'width': 1400, 'height': 950})
    pg.goto('http://127.0.0.1:8098/web/')
    pg.wait_for_function('!!window.__home', timeout=240000)
    pg.evaluate('__home.pause(true)')
    for room in rooms:
        pg.evaluate(f"__home.viz.preset({room!r})")
        pg.wait_for_timeout(1200)
        pg.screenshot(path=f'evidence/{prefix}-{room}.png')
        print('shot', room, flush=True)
    b.close()
