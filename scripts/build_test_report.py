"""Makes docs/test_report.xml (JUnit format) from the saved results. run_bench.py does this too."""
import xml.etree.ElementTree as ET

from brakeguard.bench.junit import from_saved_results
from brakeguard.config import PROJECT_ROOT


def main() -> None:
    report = from_saved_results()
    (PROJECT_ROOT / "docs" / "test_report.xml").write_bytes(report)
    root = ET.fromstring(report)
    print(f"docs/test_report.xml: {root.get('tests')} tests, {root.get('failures')} failed, {root.get('skipped')} known gaps")


if __name__ == "__main__":
    main()
