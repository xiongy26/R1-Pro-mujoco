#!/usr/bin/env python3
"""Check expanded room views and physically executed household chores in Chrome."""
from pathlib import Path
import json
from playwright.sync_api import sync_playwright
ROOT=Path(__file__).resolve().parent.parent
OUT=ROOT/'evidence/home-chores';OUT.mkdir(parents=True,exist_ok=True)
with sync_playwright() as p:
    browser=p.chromium.launch(executable_path='/usr/bin/google-chrome',headless=True,args=['--no-sandbox','--use-angle=swiftshader','--enable-unsafe-swiftshader'])
    page=browser.new_page(viewport={'width':1600,'height':1100});errors=[]
    page.on('pageerror',lambda e:errors.append(str(e)))
    page.goto('http://127.0.0.1:8127/web/');page.wait_for_function('!!window.__home',timeout=120000);page.evaluate('__home.pause(true)')
    page.screenshot(path=str(OUT/'apartment.png'))
    for room in ('kitchen','bed_a','bath_a'):
        page.click(f'[data-view="{room}"]');page.wait_for_timeout(300);page.screenshot(path=str(OUT/f'{room}.png'))
    assert page.locator('[data-task="home"]').get_attribute('class').find('selected')>=0
    page.click('#start');page.evaluate('__home.pause(true)')
    for count in range(1,8):
        state=page.evaluate('''count=>{const s=__home.sim;for(let i=0;i<200000&&s.state.running&&(count===7||s.state.organized<count);i++)s.step();__home.drive(0);return s.state;}''',count)
        print(state['organized'],state['status'],state['error'],flush=True);assert not state['error'],state
        page.wait_for_timeout(100);page.screenshot(path=str(OUT/f'chores-{count}.png'))
    assert state['status']=='完成' and state['organized']==6
    assert len([c for c in state['checks'] if c.get('grip') and all(f>.05 for f in c['forces'])])==6
    assert len([c for c in state['checks'] if c.get('lift',0)>.05 and c['hold']>=1])==6
    assert len([c for c in state['checks'] if c.get('destination') and c['stable'] and c.get('upright') and c.get('supportForce',0)>.05])==6
    page.click('#reset');page.evaluate('__home.pause(true)');assert page.evaluate('__home.sim.state.organized')==0
    page.set_viewport_size({'width':390,'height':844});page.wait_for_timeout(300)
    assert page.evaluate('document.documentElement.scrollWidth<=innerWidth')
    page.screenshot(path=str(OUT/'mobile.png'),full_page=True);assert not errors,errors
    (OUT/'browser.json').write_text(json.dumps({'state':state,'errors':errors},ensure_ascii=False,indent=2))
    browser.close();print('PASS: actual chores in six rooms, views, reset, mobile, no browser errors')
