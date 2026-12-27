#!/usr/bin/env python3
"""Temporary: puts the pictures of the app's screens into check runs of the commit, where they can be read without the logs."""
import base64
import json
import os
import subprocess
import sys
from pathlib import Path

for picture in sorted(Path(sys.argv[1]).glob("*.jpg")):
    small = picture.with_name(picture.stem + "-small.jpeg")
    for quality in (55, 40, 25):
        subprocess.run(["sips", "-s", "format", "jpeg", "-s", "formatOptions", str(quality), "-Z", "1500", str(picture), "--out", str(small)], check=True, stdout=subprocess.DEVNULL)
        text = base64.b64encode(small.read_bytes()).decode()
        if len(text) < 120000:
            break
    body = {"name": f"screen {picture.stem}", "head_sha": os.environ["GITHUB_SHA"], "status": "completed", "conclusion": "neutral",
            "output": {"title": f"{len(text)}", "summary": text[:60000], "text": text[60000:] or "-"}}
    r = subprocess.run(["gh", "api", "--method", "POST", f"repos/{os.environ['GITHUB_REPOSITORY']}/check-runs", "--input", "-"], input=json.dumps(body), text=True, capture_output=True)
    print(picture.name, len(text), r.returncode, r.stderr[-300:])
