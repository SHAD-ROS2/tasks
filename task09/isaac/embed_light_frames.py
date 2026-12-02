"""Refresh the offline viewer's embedded PNGs from the camera fixture."""

import base64
import json
from pathlib import Path


here = Path(__file__).resolve().parent
folder = here / "fixture"
manifest = json.loads((folder / "manifest.json").read_text())
frames = {}
for frame in manifest["frames"]:
    frames[frame["condition"]] = {
        key: base64.b64encode((folder / frame[key]).read_bytes()).decode("ascii")
        for key in ("rgb", "mask")
    }

payload = {"width": manifest["width"], "height": manifest["height"], "frames": frames}
page = here / "light-demo.html"
html = page.read_text()
marker = '<script id="fixture" type="application/json">'
start = html.index(marker) + len(marker)
end = html.index("</script>", start)
page.write_text(html[:start] + json.dumps(payload, separators=(",", ":")) + html[end:])
