"""Makes docs/images/tour.png for the README from docs/tour.html. Needs: pip install playwright, and Google Chrome or Chromium.

It also writes down which numbers are in the picture, so that a test notices when the picture is old.
"""
import json

from playwright.sync_api import sync_playwright

from brakeguard.config import PROJECT_ROOT
from scripts.build_tour import collect

IMAGES = PROJECT_ROOT / "docs" / "images"


def main() -> None:
    IMAGES.mkdir(exist_ok=True)
    with sync_playwright() as p:
        browser = p.chromium.launch()
        page = browser.new_page(viewport={"width": 1280, "height": 800}, color_scheme="light")
        page.goto((PROJECT_ROOT / "docs" / "tour.html").as_uri())
        page.wait_for_timeout(1500)
        page.locator("#start").screenshot(path=str(IMAGES / "tour.png"))
        browser.close()
    data = collect()
    (IMAGES / "numbers.json").write_text(json.dumps(dict(crashes=data["crashes"], prevented=data["versions"][-1]["prevented"])), encoding="utf-8")


if __name__ == "__main__":
    main()
