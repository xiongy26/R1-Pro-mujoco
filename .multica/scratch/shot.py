import sys
from playwright.sync_api import sync_playwright
out = sys.argv[1]
with sync_playwright() as p:
    b = p.chromium.launch(executable_path='/usr/bin/google-chrome', headless=True,
                          args=['--no-sandbox', '--use-angle=swiftshader', '--enable-unsafe-swiftshader'])
    pg = b.new_page(viewport={'width': 1600, 'height': 1000})
    pg.goto('http://127.0.0.1:8097/web/')
    pg.wait_for_function("() => !document.body.innerText.includes('加载机器人网格') && !document.body.innerText.includes('准备居家清洁场景')", timeout=240000)
    pg.wait_for_timeout(3000)
    pg.screenshot(path=out)
    print(pg.evaluate("() => document.body.innerText.slice(0,200)"))
    b.close()
