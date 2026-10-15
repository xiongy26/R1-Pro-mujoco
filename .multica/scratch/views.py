import sys
from playwright.sync_api import sync_playwright
prefix = sys.argv[1]
views = sys.argv[2].split(',')
with sync_playwright() as p:
    b = p.chromium.launch(executable_path='/usr/bin/google-chrome', headless=True,
                          args=['--no-sandbox', '--use-angle=swiftshader', '--enable-unsafe-swiftshader'])
    pg = b.new_page(viewport={'width': 1600, 'height': 1000})
    pg.goto('http://127.0.0.1:8097/web/')
    pg.wait_for_function("() => !document.body.innerText.includes('加载机器人网格') && !document.body.innerText.includes('准备居家清洁场景')", timeout=240000)
    pg.wait_for_timeout(2000)
    for v in views:
        btns = pg.get_by_role('button', name=v, exact=True)
        print(v, 'count', btns.count(), flush=True)
        if btns.count():
            btns.first.click()
            pg.wait_for_timeout(2500)
        pg.screenshot(path=f'evidence/{prefix}-{v}.png')
    b.close()
