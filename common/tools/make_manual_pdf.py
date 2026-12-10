#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""make_manual_pdf.py -- docs/wavpack_fpga_reference.md -> docs/wavpack_fpga_reference.pdf (A4).
Needs pandoc and Python's playwright with its Chromium (pip install playwright; python -m playwright install chromium).
Run from anywhere: python3 common/tools/make_manual_pdf.py"""
import os, subprocess, tempfile
from playwright.sync_api import sync_playwright

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
MD = os.path.join(ROOT, "docs", "wavpack_fpga_reference.md")
PDF = os.path.join(ROOT, "docs", "wavpack_fpga_reference.pdf")
CSS = """
body { font-family: "DejaVu Sans", Arial, sans-serif; font-size: 9.5pt; line-height: 1.38; color: #111; margin: 0; }
header#title-block-header { text-align: center; margin: 6em 0 4em; page-break-after: always; }
h1.title { font-size: 24pt; margin-bottom: 0.3em; } p.subtitle { font-size: 13pt; color: #333; } p.date { color: #555; }
nav#TOC { page-break-after: always; font-size: 9pt; } nav#TOC ul { list-style: none; padding-left: 1.2em; }
h1 { font-size: 16pt; page-break-before: always; border-bottom: 1px solid #999; padding-bottom: 3px; }
h2 { font-size: 12.5pt; margin-top: 1.3em; } h3 { font-size: 10.5pt; }
h2, h3 { page-break-after: avoid; }
table { border-collapse: collapse; margin: 0.8em 0; font-size: 8.3pt; width: 100%; page-break-inside: auto; }
tr { page-break-inside: avoid; }
th, td { border: 1px solid #bbb; padding: 3px 5px; vertical-align: top; text-align: left; }
th { background: #eee; }
code { font-family: "DejaVu Sans Mono", monospace; font-size: 8.4pt; }
pre { background: #f5f5f5; border: 1px solid #ddd; padding: 6px 8px; font-size: 8pt; white-space: pre-wrap; page-break-inside: avoid; }
a { color: #124; text-decoration: none; }
"""

with tempfile.TemporaryDirectory() as t:
    css = os.path.join(t, "m.css"); open(css, "w").write(CSS)
    html = os.path.join(t, "m.html")
    subprocess.run(["pandoc", MD, "-s", "--toc", "--toc-depth=2", "--metadata", "pagetitle=WavPack-FPGA reference manual",
                    "-c", css, "--embed-resources", "-o", html], check=True)
    with sync_playwright() as p:
        b = p.chromium.launch()
        pg = b.new_page()
        pg.goto("file://" + html)
        foot = ('<div style="font-size:7pt;width:100%;text-align:center;color:#666">'
                'WavPack-FPGA reference manual &middot; <span class="pageNumber"></span> / <span class="totalPages"></span></div>')
        pg.pdf(path=PDF, format="A4", margin={"top": "16mm", "bottom": "16mm", "left": "15mm", "right": "15mm"},
               display_header_footer=True, header_template="<div></div>", footer_template=foot, print_background=True)
        b.close()
print("wrote", PDF)
