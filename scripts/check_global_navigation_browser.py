#!/usr/bin/env python3
"""Verify interactive whole-home navigation and, unless requested otherwise, complete cleaning."""
from pathlib import Path
import json,sys
from playwright.sync_api import sync_playwright
ROOT=Path(__file__).resolve().parent.parent
OUT=ROOT/'evidence/global-navigation';OUT.mkdir(parents=True,exist_ok=True)
with sync_playwright() as p:
    browser=p.chromium.launch(executable_path='/usr/bin/google-chrome',headless=True,args=['--no-sandbox','--use-angle=swiftshader','--enable-unsafe-swiftshader'])
    page=browser.new_page(viewport={'width':1600,'height':1100});errors=[]
    page.on('pageerror',lambda e:errors.append(str(e)))
    page.goto('http://127.0.0.1:8097/web/');page.wait_for_function('!!window.__home',timeout=120000);page.evaluate('__home.pause(true)')
    assert page.locator('#navigation-target option').count()==9
    page.click('[data-map-expand]');page.wait_for_timeout(200)
    assert page.locator('.navigation-minimap').evaluate('(el)=>el.classList.contains("expanded")')
    page.screenshot(path=str(OUT/'whole-home-map.png'))
    def map_point(x,y):
        return page.evaluate('''p=>{const r=document.querySelector('#minimap-canvas').getBoundingClientRect(),b=__home.sim.config.layout.bounds,s=Math.min((r.width-28)/(b[1]-b[0]),(r.height-30)/(b[3]-b[2])),ox=(r.width-s*(b[1]-b[0]))/2,oy=(r.height-s*(b[3]-b[2]))/2;return [r.left+ox+(p[0]-b[0])*s,r.top+oy+(b[3]-p[1])*s];}''',[x,y])
    before=page.evaluate('Array.from(__home.sim.data.qpos)')
    page.mouse.click(*map_point(-.25,9.15))
    assert page.locator('#navigation-feedback').evaluate('(el)=>el.classList.contains("error")')
    assert page.evaluate('Array.from(__home.sim.data.qpos)')==before
    page.select_option('#navigation-target','kitchen');page.click('#navigate');page.evaluate('__home.pause(true)')
    assert page.locator('#navigate').is_disabled()
    state=page.evaluate('''()=>{const s=__home.sim;for(let i=0;i<160000&&s.running;i++)s.step();__home.drive(0);return s.state;}''')
    assert not state['error'] and state['currentRoom']=='厨房',state
    time=page.evaluate('__home.sim.data.time')
    page.mouse.click(*map_point(10.8,6));page.evaluate('__home.pause(true)')
    state=page.evaluate('''()=>{const s=__home.sim;for(let i=0;i<160000&&s.running;i++)s.step();__home.drive(0);return s.state;}''')
    assert not state['error'] and state['currentRoom']=='客卧',state
    assert page.evaluate('__home.sim.data.time')>time
    page.screenshot(path=str(OUT/'map-navigation.png'))
    if '--navigation-only' not in sys.argv:
        page.click('[data-map-expand]');time=page.evaluate('__home.sim.data.time');base=page.evaluate('__home.sim.state.planning.base');page.click('[data-task="sweep"]');assert page.evaluate('__home.sim.data.time')>=time;assert page.evaluate('__home.sim.state.planning.base')==base;page.click('#start');page.evaluate('__home.pause(true)');assert page.evaluate('__home.sim.data.time')>=time
        for phase in ('sweeping','returning','finished'):
            state=page.evaluate('''phase=>{const s=__home.sim;const reached=()=>phase==='sweeping'?s.status.includes('第 1 遍清扫'):phase==='returning'?s.status==='将扫帚送回固定收纳架':!s.running;for(let i=0;i<350000&&s.running&&!reached();i++)s.step();__home.drive(0);return s.state;}''',phase)
            print(phase,state['status'],state['cleaned'],state['error'],flush=True);assert not state['error'],state
            assert ('第 1 遍清扫' in state['status'] if phase=='sweeping' else state['status']=='将扫帚送回固定收纳架' if phase=='returning' else state['status']=='完成'),state
            page.wait_for_timeout(600);page.screenshot(path=str(OUT/f'cleaning-{phase}.png'))
        assert state['status']=='完成' and state['toolsReturned'] and state['cleaned']==state['debrisTotal']
        assert not state['panLocked'] and not state['toolLocked'] and not state['twoHandSweep']['leftSupporting']
        time=page.evaluate('__home.sim.data.time');positions=state['toolPositions']
        page.select_option('#navigation-target','station');page.click('#navigate');page.evaluate('__home.pause(true)')
        nav=page.evaluate('''()=>{const s=__home.sim;for(let i=0;i<100000&&s.running;i++)s.step();__home.drive(0);return s.state;}''')
        assert not nav['error'] and nav['toolsReturned'] and nav['cleaned']==nav['debrisTotal'] and page.evaluate('__home.sim.data.time')>time
        for tool in positions:
            assert sum((a-b)**2 for a,b in zip(positions[tool],nav['toolPositions'][tool]))<.002**2
    page.set_viewport_size({'width':390,'height':844});page.wait_for_timeout(200)
    assert page.evaluate('document.documentElement.scrollWidth<=innerWidth')
    page.screenshot(path=str(OUT/'mobile.png'),full_page=True);assert not errors,errors
    (OUT/('navigation-browser.json' if '--navigation-only' in sys.argv else 'browser.json')).write_text(json.dumps({'state':state,'errors':errors},ensure_ascii=False,indent=2))
    browser.close();print('PASS: interactive map/room navigation, persistent state, mobile'+(' and cleaning/tool storage' if '--navigation-only' not in sys.argv else ''))
