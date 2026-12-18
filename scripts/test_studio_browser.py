"""Real, loopback-only Chromium smoke for the shared Studio. Never starts a job or motor."""
import argparse
import os
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import time
from urllib.error import URLError
from urllib.request import urlopen

from playwright.sync_api import expect, sync_playwright

ROOT = Path(__file__).resolve().parents[1]
ROUTES = ("/sim", "/test", "/real", "/keyboard", "/rl",
          "/rl_compare.html", "/bluetooth.html")


def check_browser(base, output):
    errors, forbidden_requests, blocked_stops, preview_responses = [], [], [], []
    with sync_playwright() as playwright:
        browser = playwright.chromium.launch(headless=True)
        context = browser.new_context(viewport={"width": 1440, "height": 900})
        def local_read_only(route):
            req = route.request
            if not req.url.startswith(base + "/"):
                route.abort()
            elif req.method not in ("GET", "HEAD", "OPTIONS"):
                try:
                    payload = req.post_data_json
                except Exception:
                    payload = None
                if (req.method == "POST" and req.url == base + "/api/test/stm32_fsm_lab"
                        and isinstance(payload, dict)
                        and payload.get("action") == "preview"
                        and set(payload) == {"action", "blocked_cells", "blocked_roads"}):
                    # TEST preview computes geometry and reads status. No task start or mutation.
                    route.continue_()
                    return
                if (req.method == "POST" and req.url == base + "/api/keyboard/intent"
                        and isinstance(payload, dict) and payload.get("action") == "stop"
                        and set(payload) == {"action", "client_seq"}):
                    # Browser blur/pagehide emits STOP; block even this neutral intent.
                    blocked_stops.append(payload["client_seq"])
                else:
                    forbidden_requests.append((req.method, req.url, payload))
                route.abort()
            else:
                route.continue_()
        context.route("**/*", local_read_only)
        page = context.new_page()
        page.on("pageerror", lambda error: errors.append(str(error)))
        page.on("response", lambda response: preview_responses.append(response.status)
                if response.url == base + "/api/test/stm32_fsm_lab" and response.request.method == "POST" else None)
        for path in ROUTES:
            response = page.goto(base + path, wait_until="domcontentloaded")
            assert response is not None and response.status == 200, path
            rail = page.locator(".cs-rail")
            expect(rail).to_have_count(1)
            expect(rail.locator(".cs-links a")).to_have_count(7)
            expect(rail.locator('a[aria-current="page"]')).to_have_attribute("href", path)
            if path == "/sim":
                # Original map is visible by default; ROS canvas is in a folded details panel.
                expect(page.locator("#fieldSvg")).to_be_visible()
                page.screenshot(path=str(output / "sim.png"))
                page.locator("#rosPanel > summary").click()
                expect(page.locator("#rosCanvas")).to_be_visible()
                page.locator("#rosPanel > summary").click()
        # Use the actual shared navigation, not a second server or standalone UI.
        page.locator('.cs-rail a[href="/rl"]').click()
        page.wait_for_url(base + "/rl")
        expect(page.locator("#state")).to_have_text("IDLE")
        scene = page.locator("#scene")
        expect(scene).to_be_visible()
        expect(page.locator("#field2d")).to_have_attribute("aria-pressed", "true")
        assert page.locator("#fieldMap").count() == 0
        page.locator("#fieldOverview").click()
        expect(page.locator("#fieldOverview")).to_have_attribute("aria-pressed", "true")
        assert scene.evaluate("(c) => c.width > 0 && c.height > 0")
        page.screenshot(path=str(output / "rl-3d.png"))
        page.locator("#field2d").click()
        expect(page.locator("#field2d")).to_have_attribute("aria-pressed", "true")
        page.screenshot(path=str(output / "rl-2d.png"))
        for name in ("train", "eval", "bench", "model", "stm32", "runs", "logs"):
            page.locator(f'#rlNav button[data-page="{name}"]').click()
            expect(page.locator(f"#{name}")).to_be_visible()
            assert page.locator(".rl-workspace .page:visible").count() == 1, name
        expect(page.locator("#state")).to_have_text("IDLE")
        context.close()
        browser.close()
    assert not errors, errors
    assert not forbidden_requests, forbidden_requests
    assert preview_responses and all(status == 200 for status in preview_responses), preview_responses
    print(f"PASS: seven real Studio routes, shared sidebar, 2D/3D scene, seven RL tabs; "
          f"{len(preview_responses)} read-only TEST previews; {len(blocked_stops)} blocked STOPs; "
          "no motion/job/state-mutating request sent")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    output = args.out.resolve()
    output.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="car-studio-browser-") as temp:
        with socket.socket() as sock:
            sock.bind(("127.0.0.1", 0))
            port = sock.getsockname()[1]
        base = f"http://127.0.0.1:{port}"
        env = dict(os.environ, CAR_KEYBOARD_AUTOSTART="0")
        with (output / "server.log").open("w", encoding="utf-8") as log:
            proc = subprocess.Popen([sys.executable, str(ROOT / "sim2real/server.py"),
                                     "--host", "127.0.0.1", "--port", str(port),
                                     "--enable-rl", "--rl-out", str(Path(temp) / "rl")],
                                    cwd=ROOT, env=env, stdout=log, stderr=subprocess.STDOUT)
            try:
                for _ in range(100):
                    if proc.poll() is not None:
                        raise RuntimeError("Studio server exited early")
                    try:
                        with urlopen(base + "/api/build", timeout=0.4) as response:
                            if response.status == 200:
                                break
                    except (URLError, TimeoutError, ConnectionError):
                        time.sleep(0.1)
                else:
                    raise RuntimeError("Studio server did not start")
                check_browser(base, output)
            finally:
                proc.terminate()
                try:
                    proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()


if __name__ == "__main__":
    main()
