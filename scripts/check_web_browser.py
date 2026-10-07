#!/usr/bin/env python3
"""浏览器完整家务验收；先运行 python3 serve_web.py --port 8097。"""
import json
from pathlib import Path
from playwright.sync_api import sync_playwright

OUT = Path(__file__).resolve().parent.parent / 'evidence/cleaning'
OUT.mkdir(parents=True, exist_ok=True)
with sync_playwright() as p:
    browser = p.chromium.launch(executable_path='/usr/bin/google-chrome', headless=True,
                               args=['--no-sandbox', '--disable-dev-shm-usage', '--use-angle=swiftshader', '--enable-unsafe-swiftshader'])
    page = browser.new_page(viewport={'width': 1440, 'height': 1000})
    errors = []
    page.on('pageerror', lambda e: errors.append(str(e)))
    page.goto('http://127.0.0.1:8097/web/')
    page.wait_for_function('!!window.__home', timeout=120000)
    page.evaluate('__home.pause(true)')
    before = page.evaluate('__home.sim.data.time')
    page.wait_for_timeout(250)
    assert page.evaluate('__home.sim.data.time') == before
    page.screenshot(path=str(OUT / 'messy-home.png'))
    page.click('[data-task="all"]')
    page.click('#start')
    page.evaluate('__home.pause(true)')
    page.click('[data-view="sweep"]')
    result = page.evaluate('__home.drive(32)')
    assert result['toolLocked'] and not result['error'], result
    page.screenshot(path=str(OUT / 'sweeping.png'))
    result = page.evaluate('__home.drive(77)')
    assert result['cleaned'] >= 8 and not result['toolLocked'] and not result['error'], result
    page.screenshot(path=str(OUT / 'floor-cleaned.png'))
    print('FLOOR', result['cleaned'], flush=True)
    page.click('[data-view="table"]')
    page.evaluate('__home.drive(19)')
    page.screenshot(path=str(OUT / 'table-carry.png'))
    result = page.evaluate('__home.drive(107)')
    assert result['organized'] >= 3 and not result['error'], result
    page.screenshot(path=str(OUT / 'table-organized.png'))
    print('DESK', result['organized'], flush=True)
    page.click('[data-view="sofa"]')
    page.evaluate('__home.drive(31)')
    page.screenshot(path=str(OUT / 'sofa-carry.png'))
    result = page.evaluate('__home.drive(137)')
    assert result['status'] == '完成' and result['organized'] == 6 and result['cleaned'] >= 8, result
    page.screenshot(path=str(OUT / 'sofa-organized.png'))
    page.click('[data-view="overview"]')
    page.wait_for_timeout(150)
    page.screenshot(path=str(OUT / 'clean-home.png'))
    print('COMPLETE', result, flush=True)
    page.click('#reset')
    page.evaluate('__home.pause(true)')
    restored = page.evaluate('__home.sim.state')
    assert restored['organized'] == 0 and restored['cleaned'] == 0
    for name in ('sweep', 'table', 'sofa', 'overview'):
        page.click(f'[data-view="{name}"]')
        assert page.locator(f'[data-view="{name}"]').evaluate('(el)=>el.classList.contains("active")')
    page.set_viewport_size({'width': 390, 'height': 844})
    page.wait_for_timeout(150)
    assert page.evaluate('document.documentElement.scrollWidth <= innerWidth')
    page.screenshot(path=str(OUT / 'mobile.png'), full_page=True)
    assert not errors, errors
    (OUT / 'browser-result.json').write_text(json.dumps({'task': result, 'reset': restored, 'errors': errors}, ensure_ascii=False, indent=2))
    browser.close()
    print('PASS: 完整家务、前后截图、暂停、重置、四个视角、手机布局、零页面错误')
