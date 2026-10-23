#!/usr/bin/env python3
"""验证大型打印机、打印/取件/安装，以及已有置物架时跳过打印。"""
import json
from pathlib import Path
from playwright.sync_api import sync_playwright
OUT = Path(__file__).resolve().parent.parent / 'evidence/printer'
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
    page.click('[data-task="print"]'); page.click('#start'); page.evaluate('__home.pause(true)')
    def until(checkpoint):
        result = page.evaluate("""(checkpoint) => {
          const sim=__home.sim;
          const reached=()=>{
            const s=sim.state;
            if(checkpoint==='printing') return s.printer.phase==='打印中';
            if(checkpoint==='lifted') return s.lifted>.05;
            return s.status==='完成' && s.printer.shelfAvailable;
          };
          for(let i=0;i<400000 && sim.state.running && !reached();i++) sim.step();
          __home.drive(0);return sim.state;
        }""", checkpoint)
        assert not result['error'], result
        return result
    until('printing')
    assert abs(page.evaluate('__home.viz.printerModel.update(__home.sim.state.printer,__home.sim.data.time).doorAngle')) < .01
    page.screenshot(path=str(OUT/'printing.png'))
    lifted = until('lifted')
    assert lifted['lifted'] > .05, lifted
    assert abs(page.evaluate('__home.viz.printerModel.update(__home.sim.state.printer,__home.sim.data.time).doorAngle')) > 1
    page.screenshot(path=str(OUT/'open-door-takeout.png'))
    result = until('complete')
    print('SHELF',page.evaluate("({position:__home.sim.bodyPosition('printed_shelf'), matrix:Array.from(__home.sim.data.xmat.slice(__home.sim.bodies.printed_shelf*9,__home.sim.bodies.printed_shelf*9+9)),checks:__home.sim.state.checks})"),flush=True)
    assert result['status'] == '完成' and result['printer']['shelfAvailable'], result
    page.click('[data-view="table"]')
    page.screenshot(path=str(OUT/'installed-shelf.png'))
    page.click('[data-view="overview"]')
    page.screenshot(path=str(OUT/'home-with-printer.png'))
    page.check('#shelf-available'); page.click('#start'); page.evaluate('__home.pause(true)')
    skipped = page.evaluate('__home.drive(3)')
    assert skipped['status'] == '完成' and skipped['printer']['phase'] == '已有置物架', skipped
    page.uncheck('#shelf-available'); page.click('#reset')
    reset = page.evaluate('__home.sim.state')
    assert reset['printer']['progress'] == 0 and not reset['printer']['shelfAvailable']
    page.set_viewport_size({'width':390,'height':844}); page.wait_for_timeout(200)
    assert page.evaluate('document.documentElement.scrollWidth <= innerWidth')
    assert not errors, errors
    (OUT/'browser-result.json').write_text(json.dumps({'printed':result,'takeout':lifted,'skipped':skipped,'reset':reset,'errors':errors},ensure_ascii=False,indent=2))
    browser.close()
    print('PASS: 打印、实际夹持取件、安装、已有架跳过、重置、手机布局、零页面错误')
