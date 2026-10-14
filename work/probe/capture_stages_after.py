#!/usr/bin/env python3
"""真实 web 仿真：跑 home 任务（六房间杯子归位），逐阶段近景截图厨房杯的抓取前动作。"""
import json
from pathlib import Path

from playwright.sync_api import sync_playwright

ROOT = Path(__file__).resolve().parents[2]
OUT = Path(__file__).parent / "stages_after"
OUT.mkdir(exist_ok=True)

JS_BURST = '''label=>{const s=__home.sim;let changed=false;for(let i=0;i<40000;i++){if(!s.state.running)break;s.step();const st=s.state.status;if(st!==label){changed=true;break;}}__home.drive(0);return {status:s.state.status,running:s.state.running,organized:s.state.organized,error:s.state.error,base:s.state.planning.base,idx:s.state.index};}'''
JS_CAM = '''b=>{const v=__home.viz;v.preset('free');v.controls.target.set(b[0],b[1],0.85);v.camera.position.set(b[0]+1.7,b[1]-2.0,1.45);v.controls.update();__home.drive(0);}'''

with sync_playwright() as p:
    browser = p.chromium.launch(executable_path='/usr/bin/google-chrome', headless=True,
                                args=['--no-sandbox', '--use-angle=swiftshader', '--enable-unsafe-swiftshader'])
    page = browser.new_page(viewport={'width': 1100, 'height': 850})
    page.goto('http://127.0.0.1:8098/web/')
    page.wait_for_function('!!window.__home', timeout=240000)
    page.evaluate('__home.pause(true)')
    page.click('[data-task="home"]')
    page.click('#start')
    seen = {}
    idx_prev = -1
    for _ in range(4000):
        state = page.evaluate(JS_BURST, page.evaluate('__home.sim.state.status'))
        label = state['status']
        if state['error']:
            print('ERROR:', state['error']); break
        if label not in seen or state['idx'] != idx_prev:
            seen[label] = True
            idx_prev = state['idx']
            # 半程快照：再推进半段时长后拍
            page.evaluate(JS_CAM, state['base'])
            page.screenshot(path=str(OUT / f"{state['idx']:03d}_{label[:18].replace(' ','_').replace('/','_')}.png"))
            print(f"{state['idx']:3d}  {label}")
        if state['organized'] >= 1 or not state['running']:
            break
    print(json.dumps({'seen': list(seen), 'final': state}, ensure_ascii=False, indent=1))
    browser.close()
