"""Local synthetic browser/API regression, not field validation or CPU profiling.
Run from evidence/: python browser_export_regression.py
Requires locally installed Playwright and Chromium (no runtime downloads).
References: https://playwright.dev/python/docs/downloads
https://playwright.dev/python/docs/api/class-route
Prepared 2026-12-18; target-PC execution pending.
"""
import asyncio
import hashlib
import json
import threading
from http.server import ThreadingHTTPServer
from server import Handler

B = b"asset_id,measurement,reference,measurement_sigma,reference_sigma,coverage\nreplacement,10,10,.1,.1,1\n"

async def check(base):
    from playwright.async_api import async_playwright, expect
    async with async_playwright() as p:
        browser = await p.chromium.launch(args=["--disable-gpu"])
        try:
            for viewport in ({"width":1280,"height":720},{"width":390,"height":844}):
                page = await browser.new_page(viewport=viewport, accept_downloads=True)
                page.set_default_timeout(10000)
                await page.goto(base)
                run, download = page.locator("#run"), page.locator("#download")
                result = page.locator("#result")
                async def cleared():
                    await expect(download).to_be_disabled()
                    await expect(result).to_have_text("")
                await page.locator("#sample").click()
                await run.click()
                await expect(download).to_be_enabled()
                await page.locator("#tol").fill("3")
                await cleared()
                # Delay a genuine server response until the inputs have changed.
                arrived, release, finished = asyncio.Event(), asyncio.Event(), asyncio.Event()
                async def hold(route):
                    try:
                        response = await route.fetch()
                        arrived.set()
                        await asyncio.wait_for(release.wait(), 10)
                        await route.fulfill(response=response)
                    finally:
                        finished.set()
                await page.route("**/verify?*", hold, times=1)
                await run.click()
                await asyncio.wait_for(arrived.wait(), 10)
                await page.locator("#cov").fill("0.8")
                await page.locator("#file").set_input_files({
                    "name":"replacement.csv","mimeType":"text/csv","buffer":B})
                await cleared()
                release.set()
                await asyncio.wait_for(finished.wait(), 10)
                await expect(run).to_be_enabled()
                await cleared()
                await run.click()
                await expect(download).to_be_enabled()
                async with page.expect_download() as event:
                    await download.click()
                artifact = await event.value
                exported = json.loads((await artifact.path()).read_bytes())
                assert exported["input_sha256"] == hashlib.sha256(B).hexdigest()
                assert exported["policy"] == {"tolerance":3,"min_coverage":0.8}
                assert exported["results"][0]["asset_id"] == "replacement"
                assert json.loads(await result.inner_text()) == exported
                await page.locator("#sample").click()
                await cleared()
                await page.close()
        finally:
            await browser.close()

def main():
    server = ThreadingHTTPServer(("127.0.0.1",0),Handler)
    thread = threading.Thread(target=server.serve_forever,daemon=True)
    thread.start()
    try:
        asyncio.run(check("http://127.0.0.1:"+str(server.server_port)))
    finally:
        server.shutdown()
        server.server_close()
        thread.join()
    print("Synthetic browser export regression passed; not field or hardware validation.")

if __name__ == "__main__":
    main()
