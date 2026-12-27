"""Makes the moving pictures of the README. Needs: pip install playwright, Google Chrome or Chromium, and ffmpeg.

Nothing is drawn by hand. The first picture runs the real C controller (as WebAssembly, from docs/demo.html),
the second one shows the saved results, the third one a recorded run of the ROS 2 robot (both from docs/tour.html).
"""
import base64
import subprocess
import tempfile
from pathlib import Path

from playwright.sync_api import sync_playwright

from brakeguard.config import PROJECT_ROOT

DOCS = PROJECT_ROOT / "docs"
IMAGES = DOCS / "images"

COMPARE = r"""
size.disconnect();
window.playReady = () => !!wasm;
window.playStart = () => { stop(); $('case').value = 'stop'; $('speed').value = 50; $('gap').value = 60;
  canvas.style.cssText = 'width:960px;height:212px'; canvas.width = 960; canvas.height = 212; W = 960; H = 212; g.setTransform(1, 0, 0, 1, 0, 0);
  const copy = () => { const c = document.createElement('canvas'); c.width = 960; c.height = 212; c.getContext('2d').drawImage(canvas, 0, 0); return c; };
  // One after the other: the C controller has one memory, so two tests at the same time would disturb each other.
  window.films = [false, true].map(on => { $('enabled').checked = on; const s = sim = make(), film = [];
    for (let t = 1; ; t += 1 / 15) { while (s.now / 1000 < t && !s.done) s.step(); show();
      film.push({ picture: copy(), done: s.done, impact: s.impact, closest: s.closest, speed: Math.round(s.egoV * 3.6), decision: s.decision }); if (s.done) return film; } });
  window.out = document.createElement('canvas'); out.width = 960; out.height = 520; return Math.max(...films.map(f => f.length)); };
window.playFrame = k => { const c = out.getContext('2d');
  films.forEach((film, i) => { const s = film[Math.min(k, film.length - 1)], y = i * 260, crash = s.done && s.impact > 0, stopped = s.done && !crash;
    c.drawImage(s.picture, 0, y + 48); c.fillStyle = crash ? '#c8201c' : stopped ? '#ffcc00' : '#141414'; c.fillRect(0, y, 960, 48);
    c.fillStyle = stopped ? '#141414' : '#fff'; c.textBaseline = 'middle'; c.font = '700 22px Inter,Arial,sans-serif'; c.textAlign = 'left';
    c.fillText(i ? 'WITH emergency braking' : 'WITHOUT emergency braking', 18, y + 25); c.textAlign = 'right';
    c.fillText(crash ? `CRASH at ${Math.round(s.impact)} km/h` : stopped ? `STOPPED ${s.closest.toFixed(1)} m before the car` : `${s.speed} km/h`, 942, y + 25);
    if (i && !s.done && s.decision) { const text = s.decision === 2 ? 'BRAKE' : 'WARNING', w = c.measureText(text).width + 24;
      c.fillStyle = s.decision === 2 ? '#c8201c' : '#ffcc00'; c.fillRect(820 - w, y + 8, w, 32); c.fillStyle = s.decision === 2 ? '#fff' : '#141414'; c.fillText(text, 808, y + 25); } });
  return out.toDataURL('image/png'); };
"""
RESULTS = r"""
window.level = (n, i) => { const marks = $('dots').children; order.forEach((d, k) => marks[d].classList.toggle('ok', k < n)); press($('versions'), i);
  $('count').textContent = `${n} of ${total}`; $('count-text').textContent = `crashes prevented. ${V[i].text}`; };
window.levels = V.map(v => v.prevented);
"""
ROBOT = r"""
window.robotAt = t => { playing = false; clock = t; drawFloor(); const h = canvas.height, w = canvas.width, o = document.createElement('canvas'), c = o.getContext('2d');
  o.width = w; o.height = h + 72; c.drawImage(canvas, 0, 72); const state = $('r-state').textContent, stop = /stop|blocked/.test(state);
  c.fillStyle = stop ? '#c8201c' : '#141414'; c.fillRect(0, 0, w, 72); c.fillStyle = '#fff'; c.font = '700 32px Inter,Arial,sans-serif'; c.textBaseline = 'middle';
  c.fillText('ROS 2 robot, a person steps in', 26, 37); c.textAlign = 'right'; c.fillText(state.toUpperCase() + '   ' + $('r-speed').textContent, w - 26, 37); return o.toDataURL('image/png'); };
"""


def with_hook(page: str, hook: str, folder: Path) -> str:
    """A copy of the page that can be moved frame by frame. The page itself stays as it is."""
    text = (DOCS / page).read_text(encoding="utf-8")
    start, end = text[:text.rindex("}")], text[text.rindex("}"):]
    file = folder / page
    file.write_text(start + hook + end, encoding="utf-8")
    return file.as_uri()


def save(frames: list[bytes], name: str, fps: int, width: int, colours: int = 96) -> None:
    with tempfile.TemporaryDirectory() as folder:
        for i, frame in enumerate(frames):
            Path(folder, f"{i:04d}.png").write_bytes(frame)
        look = f"scale={width}:-2:flags=lanczos,split[a][b];[a]palettegen=max_colors={colours}:stats_mode=full[p];[b][p]paletteuse=dither=none:diff_mode=rectangle"
        subprocess.run(["ffmpeg", "-v", "error", "-y", "-framerate", str(fps), "-i", f"{folder}/%04d.png",
                        "-filter_complex", look, "-loop", "0", str(IMAGES / name)], check=True)
    print(f"{name}: {len(frames)} pictures, {(IMAGES / name).stat().st_size / 1e6:.1f} MB")


def main() -> None:
    IMAGES.mkdir(exist_ok=True)
    with sync_playwright() as p, tempfile.TemporaryDirectory() as folder:
        browser = p.chromium.launch()
        page = browser.new_page(viewport={"width": 1280, "height": 800}, color_scheme="light", reduced_motion="reduce")

        page.goto(with_hook("demo.html", COMPARE, Path(folder)))
        page.wait_for_function("window.playReady && playReady()")
        page.wait_for_timeout(500)
        length = page.evaluate("playStart()")
        frames = [base64.b64decode(page.evaluate("k => playFrame(k)", k).split(",")[1]) for k in range(length)]
        save(frames + [frames[-1]] * 38, "with_and_without.gif", 15, 960)

        page.goto(with_hook("tour.html", RESULTS + ROBOT, Path(folder)))
        page.wait_for_timeout(800)
        part, frames, levels = page.locator("#start"), [], page.evaluate("levels")
        for i, goal in enumerate(levels):
            begin = levels[i - 1] if i else 0
            steps = 10 if i else 1
            for k in range(1, steps + 1):
                page.evaluate("([n, i]) => level(n, i)", [round(begin + (goal - begin) * k / steps), i])
                frames.append(part.screenshot())
            frames += [frames[-1]] * (30 if i == len(levels) - 1 else 13)
        save(frames, "progress.gif", 10, 960, 64)

        page.locator("#rooms button").nth(1).click()
        frames = [base64.b64decode(page.evaluate("t => robotAt(t)", 0.6 + k / 12).split(",")[1]) for k in range(50)]
        save(frames, "robot.gif", 12, 720, 64)
        browser.close()


if __name__ == "__main__":
    main()
