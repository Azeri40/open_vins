#!/usr/bin/env python3
"""Build a self-contained HTML slide deck from docs/po_msckf/slides.md.

Figures are embedded as base64 data URIs, so the deck is one file that can be
emailed or opened offline. Print to PDF from the browser (landscape, no
margins) for one slide per page.

Slide source format:
  %%TITLE            marks the next slide as the title slide
  %%FIGURE name.png  embeds a figure from reports/final_benchmark/figures
  ---                slide separator

Reuses the Markdown renderer from render_report.py for slide bodies.

Usage:
  python3 tools/build_slides.py [--input FILE] [--output FILE]
"""

import argparse
import base64
import html
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from render_report import render  # noqa: E402

FIGURE_DIRECTIVE = re.compile(r"^%%FIGURE\s+(\S+)\s*$", re.M)

STYLE = """
:root { --ink:#16202b; --muted:#5b6470; --rule:#d8dde3; --accent:#0b5fa5;
        --bg:#fff; --code-bg:#f4f7f9; }
* { box-sizing: border-box; }
html { color-scheme: only light; background: #e9edf1; }
body { margin: 0; padding: 24px; background: #e9edf1; color: var(--ink);
       font-family: "Helvetica Neue", Helvetica, Arial, sans-serif; }
.slide { position: relative; width: 1120px; height: 630px; margin: 0 auto 24px;
         background: var(--bg); padding: 46px 60px 58px; overflow: hidden;
         box-shadow: 0 2px 14px rgba(20,30,45,.16); border-radius: 4px;
         display: flex; flex-direction: column; }
.slide h2 { font-size: 30px; margin: 0 0 18px; line-height: 1.15;
            border-bottom: 3px solid var(--accent); padding-bottom: 12px; }
.slide h3 { font-size: 20px; color: var(--muted); margin: 14px 0 8px; }
.slide p { font-size: 17px; line-height: 1.5; margin: 9px 0; }
.slide ul, .slide ol { font-size: 17px; line-height: 1.5; margin: 8px 0;
                       padding-left: 22px; }
.slide li { margin: 5px 0; }
.slide table { border-collapse: collapse; width: 100%; margin: 10px 0;
               font-size: 14.5px; }
.slide th, .slide td { border: 1px solid var(--rule); padding: 6px 9px;
                       text-align: left; }
.slide th { background: var(--code-bg); font-weight: 600; }
.slide tr:nth-child(even) td { background: #fafbfc; }
.slide code { font-family: "SF Mono", Menlo, Consolas, monospace;
              font-size: .88em; background: var(--code-bg);
              padding: .08em .3em; border-radius: 3px; }
.slide blockquote { margin: 12px 0; padding: 8px 16px; font-size: 16px;
                    border-left: 4px solid var(--accent); background: #f5f9fd;
                    color: var(--muted); }
.slide blockquote p { margin: 3px 0; font-size: 16px; }
.slide strong { color: #08304f; }
.slide small { font-size: 13px; color: var(--muted); }
.figure { flex: 1; display: flex; align-items: center; justify-content: center;
          min-height: 0; margin: 6px 0; }
.figure img { max-width: 100%; max-height: 100%; object-fit: contain; }
.num { text-align: right; }
.slide-number { position: absolute; bottom: 18px; right: 26px;
                font-size: 13px; color: var(--muted); }
.footer { position: absolute; bottom: 18px; left: 60px; font-size: 12px;
          color: var(--muted); }
.title-slide { justify-content: center; text-align: center;
               background: linear-gradient(160deg,#fff 0%,#eef4fa 100%); }
.title-slide h1 { font-size: 46px; margin: 0 0 10px; line-height: 1.12; }
.title-slide h2 { font-size: 25px; border: none; color: var(--muted);
                  font-weight: 400; padding: 0; margin: 0 0 26px; }
.title-slide p { font-size: 18px; margin: 4px 0; color: var(--muted); }
.refs p { font-size: 13.5px; margin: 5px 0; line-height: 1.4; }
@media print {
  body { background: #fff; padding: 0; }
  @page { size: 297mm 167mm; margin: 0; }
  .slide { margin: 0; box-shadow: none; border-radius: 0;
           page-break-after: always; width: 100%; height: 100vh; }
}
"""


def embed_figure(path):
    with open(path, "rb") as handle:
        payload = base64.b64encode(handle.read()).decode("ascii")
    return "data:image/png;base64,%s" % payload


def main():
    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--input", default=os.path.join(here, "docs", "po_msckf", "slides.md")
    )
    parser.add_argument("--output", default=None)
    parser.add_argument(
        "--figures",
        default=os.path.expanduser(
            "~/po_openvins/reports/final_benchmark/figures"
        ),
    )
    args = parser.parse_args()

    if not os.path.isfile(args.input):
        print("FAIL: %s not found" % args.input, file=sys.stderr)
        return 1

    output = args.output or os.path.splitext(args.input)[0] + ".html"

    with open(args.input, "r", encoding="utf-8") as handle:
        source = handle.read()

    raw_slides = [part.strip() for part in re.split(r"^---\s*$", source, flags=re.M)]
    raw_slides = [part for part in raw_slides if part]

    missing = 0
    rendered = []

    for index, slide in enumerate(raw_slides, start=1):
        is_title = slide.startswith("%%TITLE")
        slide = slide.replace("%%TITLE", "", 1).strip()

        figure_html = ""
        match = FIGURE_DIRECTIVE.search(slide)
        if match:
            name = match.group(1)
            path = os.path.join(args.figures, name)
            slide = FIGURE_DIRECTIVE.sub("", slide).strip()
            if os.path.isfile(path):
                figure_html = (
                    '<div class="figure"><img alt="%s" src="%s"></div>'
                    % (html.escape(name), embed_figure(path))
                )
            else:
                print("WARN: figure not found: %s" % path, file=sys.stderr)
                missing += 1
                figure_html = (
                    '<div class="figure"><p><em>missing figure: %s</em></p></div>'
                    % html.escape(name)
                )

        body = render(slide.split("\n"))

        # On slides the leading heading is the slide title; promote h1 to h2
        # so the deck has one visual hierarchy.
        if not is_title:
            body = body.replace("<h1>", "<h2>").replace("</h1>", "</h2>", 1)

        classes = "slide"
        if is_title:
            classes += " title-slide"
        if "References" in slide[:40]:
            classes += " refs"

        # Insert the figure after the heading rather than at the end.
        if figure_html:
            heading_end = body.find("</h2>")
            if heading_end != -1:
                cut = heading_end + len("</h2>")
                body = body[:cut] + figure_html + body[cut:]
            else:
                body = figure_html + body

        footer = "" if is_title else (
            '<div class="footer">Pose-Only OpenVINS · PO-KF Technical Challenge</div>'
            '<div class="slide-number">%d</div>' % index
        )

        rendered.append('<section class="%s">%s%s</section>' % (classes, body, footer))

    document = (
        "<!doctype html>\n<html lang=\"en\">\n<head>\n"
        '<meta charset="utf-8">\n'
        '<meta name="viewport" content="width=device-width, initial-scale=1">\n'
        "<title>Pose-Only Theory in OpenVINS — Slides</title>\n"
        "<style>%s</style>\n</head>\n<body>\n%s\n</body>\n</html>\n"
    ) % (STYLE, "\n".join(rendered))

    with open(output, "w", encoding="utf-8") as handle:
        handle.write(document)

    print("wrote %s" % output)
    print("slides: %d" % len(rendered))
    print("missing figures: %d" % missing)
    print("print to PDF: landscape, margins none, background graphics on")
    return 1 if missing else 0


if __name__ == "__main__":
    sys.exit(main())
