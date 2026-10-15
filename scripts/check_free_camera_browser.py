#!/usr/bin/env python3
"""Check actual mouse gestures escape following and preserve free camera across navigation."""
from pathlib import Path
import json
from playwright.sync_api import sync_playwright
OUT=Path(__file__).resolve().parent.parent/'evidence/free-camera';OUT.mkdir(parents=True,exist_ok=True)
with sync_playwright() as p:
    browser=p.chromium.launch(executable_path='/usr/bin/google-chrome',headless=True,args=['--no-sandbox','--use-angle=swiftshader','--enable-unsafe-swiftshader'])
    page=browser.new_page(viewport={'width':1600,'height':1100});errors=[]
    page.on('pageerror',lambda e:errors.append(str(e)))
    page.goto('http://127.0.0.1:8097/web/');page.wait_for_function('!!window.__home',timeout=120000);page.evaluate('__home.pause(true)')
    def pose():
        page.evaluate('()=>{for(let i=0;i<240;i++)__home.viz.controls.update();}')
        return page.evaluate('({position:__home.viz.camera.position.toArray(),target:__home.viz.controls.target.toArray(),mode:__home.viz.cameraMode})')
    def changed(a,b,key):
        return sum((x-y)**2 for x,y in zip(a[key],b[key]))>.0001
    page.click('[data-view="follow"]');page.wait_for_timeout(1000);before=pose()
    rect=page.locator('#viewport').bounding_box();x=rect['x']+rect['width']*.4;y=rect['y']+rect['height']*.5
    page.mouse.move(x,y);page.mouse.down();page.mouse.move(x+120,y+45,steps=12);page.mouse.up();page.wait_for_timeout(1000);rotated=pose()
    assert rotated['mode']=='free' and changed(before,rotated,'position')
    assert page.locator('[data-view="free"]').evaluate('(el)=>el.classList.contains("active")')
    page.wait_for_timeout(1000);stable=pose();assert not changed(rotated,stable,'position')
    page.mouse.wheel(0,-300);page.wait_for_timeout(1000);zoomed=pose();assert changed(stable,zoomed,'position') and zoomed['mode']=='free'
    page.mouse.move(x,y);page.mouse.down(button='right');page.mouse.move(x+65,y+35,steps=10);page.mouse.up(button='right');page.wait_for_timeout(1000);panned=pose();assert changed(zoomed,panned,'target')
    page.select_option('#navigation-target','kitchen');page.click('#navigate');page.evaluate('__home.pause(true)');page.wait_for_timeout(500);assert pose()['mode']=='free' and not changed(panned,pose(),'position')
    page.click('[data-view="follow"]');page.wait_for_timeout(1000);assert pose()['mode']=='follow' and changed(panned,pose(),'position')
    page.click('[data-view="free"]');free=pose();page.wait_for_timeout(600);assert not changed(free,pose(),'position')
    page.screenshot(path=str(OUT/'desktop.png'))
    page.set_viewport_size({'width':390,'height':844});page.wait_for_timeout(300);assert page.evaluate('document.documentElement.scrollWidth<=innerWidth');assert page.locator('[data-view="free"]').is_visible()
    page.click('[data-view="follow"]');rect=page.locator('#viewport').bounding_box();client=page.context.new_cdp_session(page);x=rect['x']+80;y=rect['y']+220
    client.send('Input.dispatchTouchEvent',{'type':'touchStart','touchPoints':[{'x':x,'y':y}]})
    client.send('Input.dispatchTouchEvent',{'type':'touchMove','touchPoints':[{'x':x+60,'y':y+30}]})
    client.send('Input.dispatchTouchEvent',{'type':'touchEnd','touchPoints':[]});page.wait_for_timeout(500);assert pose()['mode']=='free'
    page.screenshot(path=str(OUT/'mobile.png'));assert not errors,errors
    (OUT/'browser.json').write_text(json.dumps({'mouseRotate':True,'mouseZoom':True,'mousePan':True,'navigationPreservesFree':True,'followResumes':True,'touchRotate':True,'errors':errors},indent=2));browser.close()
    print('PASS: free camera mouse/touch controls, navigation persistence, explicit follow, mobile layout')
