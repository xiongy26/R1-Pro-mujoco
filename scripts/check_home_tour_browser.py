#!/usr/bin/env python3
"""Run after python3 serve_web.py --port 8097; verify apartment UI and real tour."""
from pathlib import Path
import json
from playwright.sync_api import sync_playwright

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / 'evidence/home-tour'
OUT.mkdir(parents=True, exist_ok=True)
with sync_playwright() as p:
    browser = p.chromium.launch(executable_path='/usr/bin/google-chrome', headless=True,
                               args=['--no-sandbox', '--use-angle=swiftshader', '--enable-unsafe-swiftshader'])
    page = browser.new_page(viewport={'width': 1600, 'height': 1100})
    errors = []
    page.on('pageerror', lambda e: errors.append(str(e)))
    page.goto('http://127.0.0.1:8097/web/')
    page.wait_for_function('!!window.__home', timeout=120000)
    page.evaluate('__home.pause(true)')
    page.screenshot(path=str(OUT / 'apartment.png'))
    assert page.locator('.room-picker button').count() == 8
    for room in ('kitchen', 'bed_c', 'balcony'):
        page.click(f'[data-view="{room}"]')
        page.wait_for_timeout(300)
        page.screenshot(path=str(OUT / f'{room}.png'))
    page.click('[data-task="tour"]')
    page.click('#start')
    page.evaluate('__home.pause(true)')
    for count in (2, 4, 7, 8):
        state = page.evaluate('''count => {
          const s=__home.sim;
          for(let i=0;i<400000 && s.state.running && (count===8 || s.state.visitedRooms.length<count);i++)s.step();
          __home.drive(0);return s.state;
        }''', count)
        print('TOUR', len(state['visitedRooms']), state['status'], state['error'], flush=True)
        assert not state['error'], state
    assert state['status'] == '完成' and len(set(state['visitedRooms'])) == 8
    page.click('[data-view="overview"]')
    page.wait_for_timeout(300)
    page.screenshot(path=str(OUT / 'tour-complete.png'))
    page.click('#reset')
    page.evaluate('__home.pause(true)')
    assert page.evaluate('__home.sim.state.visitedRooms.length') == 0
    page.click('[data-task="sweep"]')
    page.click('#start')
    page.evaluate('__home.pause(true)')
    sweep = page.evaluate('''()=>{
      const s=__home.sim;
      for(let i=0;i<200000 && s.state.running && s.state.twoHandSweep.dualGripSeconds<2;i++)s.step();
      __home.drive(0);return s.state;
    }''')
    assert not sweep['error'] and sweep['twoHandSweep']['dualGripSeconds'] >= 2, sweep
    page.wait_for_timeout(300)
    page.screenshot(path=str(ROOT / 'evidence/two-hand-sweep/sweeping.png'))
    page.set_viewport_size({'width': 390, 'height': 844})
    page.wait_for_timeout(300)
    assert page.evaluate('document.documentElement.scrollWidth<=innerWidth')
    page.screenshot(path=str(OUT / 'mobile.png'), full_page=True)
    assert not errors, errors
    (OUT / 'browser.json').write_text(json.dumps({'tour': state, 'sweep': sweep, 'errors': errors}, ensure_ascii=False, indent=2))
    browser.close()
    print('PASS: complete eight-area browser tour, dual-hand sweep rendering, room views, reset, mobile and no page errors')
