#!/usr/bin/env python3
"""Render the technical report to a print-ready, self-contained HTML file.

Pandoc and LaTeX are not installed on the benchmark machine, so this uses
only the standard library. Open the output in a browser and print to PDF
(Ctrl+P, "Save as PDF"); the print stylesheet sets A4 margins, keeps tables
off page breaks where possible, and drops link underlines.

Supports the subset of Markdown the report uses: YAML front matter, ATX
headings, pipe tables, fenced code, block quotes, ordered and unordered
lists, horizontal rules, and inline code/bold/italic/links.

Usage:
  python3 tools/render_report.py [--input FILE] [--output FILE]
"""

import argparse
import html
import os
import re
import sys

INLINE_CODE = re.compile(r"`([^`]+)`")
BOLD = re.compile(r"\*\*([^*]+)\*\*")
ITALIC = re.compile(r"(?<!\*)\*([^*\n]+)\*(?!\*)")
LINK = re.compile(r"\[([^\]]+)\]\(([^)]+)\)")

STYLE = """
:root { --ink:#1a1a1a; --muted:#5b6470; --rule:#d8dde3; --accent:#0b5fa5;
        --code-bg:#f5f7f9; }
* { box-sizing: border-box; }
/* The document is a print artifact, so pin it to a light surface. Without
   this the viewer's dark theme leaves dark ink on a dark background. */
html { color-scheme: only light; background: #fff; }
body { font-family: Georgia, "Times New Roman", serif; color: var(--ink);
       background: #fff;
       line-height: 1.55; max-width: 46em; margin: 0 auto; padding: 3em 2em;
       font-size: 11.5pt; }
h1, h2, h3, h4 { font-family: "Helvetica Neue", Arial, sans-serif;
                 line-height: 1.25; margin: 1.8em 0 0.6em; }
h1 { font-size: 1.9em; border-bottom: 2px solid var(--rule);
     padding-bottom: 0.3em; }
h2 { font-size: 1.35em; margin-top: 2.2em; }
h3 { font-size: 1.1em; color: var(--muted); }
p { margin: 0.8em 0; }
a { color: var(--accent); }
code { font-family: "SF Mono", Menlo, Consolas, monospace; font-size: 0.87em;
       background: var(--code-bg); padding: 0.1em 0.35em; border-radius: 3px; }
pre { background: var(--code-bg); border: 1px solid var(--rule);
      border-radius: 4px; padding: 0.9em 1.1em; overflow-x: auto;
      font-size: 0.85em; line-height: 1.45; }
pre code { background: none; padding: 0; }
table { border-collapse: collapse; width: 100%; margin: 1.2em 0;
        font-family: "Helvetica Neue", Arial, sans-serif; font-size: 0.85em; }
th, td { border: 1px solid var(--rule); padding: 0.45em 0.7em;
         text-align: left; vertical-align: top; }
th { background: var(--code-bg); font-weight: 600; }
td.num, th.num { text-align: right; font-variant-numeric: tabular-nums; }
tr:nth-child(even) td { background: #fbfcfd; }
blockquote { margin: 1.2em 0; padding: 0.6em 1.2em; border-left: 3px solid
             var(--accent); background: #f7fafd; color: var(--muted); }
blockquote p { margin: 0.4em 0; }
hr { border: none; border-top: 1px solid var(--rule); margin: 2.5em 0; }
ul, ol { margin: 0.8em 0; padding-left: 1.6em; }
li { margin: 0.35em 0; }
.title-block { text-align: center; margin-bottom: 3em;
               border-bottom: 2px solid var(--rule); padding-bottom: 1.5em; }
.title-block .title { font-size: 2em; font-weight: 700; line-height: 1.2;
                      font-family: "Helvetica Neue", Arial, sans-serif; }
.title-block .subtitle { font-size: 1.15em; color: var(--muted);
                         margin-top: 0.4em; }
.title-block .meta { margin-top: 1.2em; color: var(--muted); font-size: 0.95em; }
@media print {
  body { padding: 0; font-size: 10.5pt; max-width: none; }
  @page { size: A4; margin: 18mm 16mm; }
  h1, h2, h3 { page-break-after: avoid; }
  table, pre, blockquote { page-break-inside: avoid; }
  a { color: var(--ink); text-decoration: none; }
  .title-block { page-break-after: always; padding-top: 6em; }
}
"""


def inline(text):
    """Escape, then apply inline markup. Code spans are protected first."""
    slots = []

    def stash(match):
        slots.append(match.group(1))
        return "\x00%d\x00" % (len(slots) - 1)

    text = INLINE_CODE.sub(stash, text)
    text = html.escape(text, quote=False)
    text = BOLD.sub(r"<strong>\1</strong>", text)
    text = ITALIC.sub(r"<em>\1</em>", text)
    text = LINK.sub(r'<a href="\2">\1</a>', text)

    for index, code in enumerate(slots):
        text = text.replace(
            "\x00%d\x00" % index,
            "<code>%s</code>" % html.escape(code, quote=False),
        )
    return text


def parse_front_matter(lines):
    """Return (metadata, remaining_lines)."""
    if not lines or lines[0].strip() != "---":
        return {}, lines

    meta = {}
    for index in range(1, len(lines)):
        if lines[index].strip() == "---":
            return meta, lines[index + 1:]
        if ":" in lines[index]:
            key, _, value = lines[index].partition(":")
            meta[key.strip()] = value.strip().strip('"')
    return {}, lines


def is_table_row(line):
    return line.strip().startswith("|") and line.strip().endswith("|")


def split_row(line):
    return [cell.strip() for cell in line.strip().strip("|").split("|")]


def render(lines):
    out = []
    index = 0
    total = len(lines)

    while index < total:
        line = lines[index]
        stripped = line.strip()

        if not stripped:
            index += 1
            continue

        # Fenced code
        if stripped.startswith("```"):
            index += 1
            body = []
            while index < total and not lines[index].strip().startswith("```"):
                body.append(lines[index])
                index += 1
            index += 1
            out.append(
                "<pre><code>%s</code></pre>"
                % html.escape("\n".join(body), quote=False)
            )
            continue

        # Horizontal rule
        if re.fullmatch(r"-{3,}|\*{3,}|_{3,}", stripped):
            out.append("<hr>")
            index += 1
            continue

        # Heading
        heading = re.match(r"^(#{1,6})\s+(.*)$", stripped)
        if heading:
            level = len(heading.group(1))
            out.append("<h%d>%s</h%d>" % (level, inline(heading.group(2)), level))
            index += 1
            continue

        # Table: header row, alignment row, then body
        if (
            is_table_row(line)
            and index + 1 < total
            and re.fullmatch(r"[|\s:-]+", lines[index + 1].strip())
            and "-" in lines[index + 1]
        ):
            header = split_row(line)
            aligns = [
                "num" if cell.strip().endswith(":") else ""
                for cell in split_row(lines[index + 1])
            ]
            index += 2

            rows = []
            while index < total and is_table_row(lines[index]):
                rows.append(split_row(lines[index]))
                index += 1

            head = "".join(
                '<th class="%s">%s</th>' % (aligns[i] if i < len(aligns) else "",
                                            inline(cell))
                for i, cell in enumerate(header)
            )
            body = "".join(
                "<tr>%s</tr>" % "".join(
                    '<td class="%s">%s</td>'
                    % (aligns[i] if i < len(aligns) else "", inline(cell))
                    for i, cell in enumerate(row)
                )
                for row in rows
            )
            out.append(
                "<table><thead><tr>%s</tr></thead><tbody>%s</tbody></table>"
                % (head, body)
            )
            continue

        # Block quote
        if stripped.startswith(">"):
            body = []
            while index < total and lines[index].strip().startswith(">"):
                body.append(lines[index].strip().lstrip(">").strip())
                index += 1
            paragraphs = "\n".join(body).split("\n\n")
            out.append(
                "<blockquote>%s</blockquote>"
                % "".join(
                    "<p>%s</p>" % inline(part.replace("\n", " ").strip())
                    for part in paragraphs
                    if part.strip()
                )
            )
            continue

        # Lists
        list_match = re.match(r"^(\s*)([-*+]|\d+\.)\s+(.*)$", line)
        if list_match:
            ordered = bool(re.match(r"\d+\.", list_match.group(2)))
            items = []
            while index < total:
                item = re.match(r"^(\s*)([-*+]|\d+\.)\s+(.*)$", lines[index])
                if not item:
                    # continuation line of the previous item
                    if items and lines[index].strip() and lines[index].startswith(" "):
                        items[-1] += " " + lines[index].strip()
                        index += 1
                        continue
                    break
                items.append(item.group(3).strip())
                index += 1
            tag = "ol" if ordered else "ul"
            out.append(
                "<%s>%s</%s>"
                % (tag, "".join("<li>%s</li>" % inline(i) for i in items), tag)
            )
            continue

        # Paragraph
        body = []
        while index < total and lines[index].strip() and not re.match(
            r"^(#{1,6}\s|```|>|\s*([-*+]|\d+\.)\s)", lines[index]
        ) and not is_table_row(lines[index]):
            body.append(lines[index].strip())
            index += 1
        if body:
            out.append("<p>%s</p>" % inline(" ".join(body)))
        else:
            index += 1

    return "\n".join(out)


def main():
    parser = argparse.ArgumentParser()
    default_input = os.path.join(
        os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
        "docs", "po_msckf", "technical_report.md",
    )
    parser.add_argument("--input", default=default_input)
    parser.add_argument("--output", default=None)
    args = parser.parse_args()

    if not os.path.isfile(args.input):
        print("FAIL: %s not found" % args.input, file=sys.stderr)
        return 1

    output = args.output or os.path.splitext(args.input)[0] + ".html"

    with open(args.input, "r", encoding="utf-8") as handle:
        lines = handle.read().split("\n")

    meta, lines = parse_front_matter(lines)
    body = render(lines)

    title_block = ""
    if meta.get("title"):
        title_block = (
            '<div class="title-block">'
            '<div class="title">%s</div>'
            '%s%s'
            "</div>"
        ) % (
            html.escape(meta["title"]),
            '<div class="subtitle">%s</div>' % html.escape(meta["subtitle"])
            if meta.get("subtitle") else "",
            '<div class="meta">%s%s</div>' % (
                html.escape(meta.get("author", "")),
                " &nbsp;·&nbsp; " + html.escape(meta["date"])
                if meta.get("date") else "",
            ) if meta.get("author") or meta.get("date") else "",
        )

    document = (
        "<!doctype html>\n<html lang=\"en\">\n<head>\n"
        '<meta charset="utf-8">\n'
        '<meta name="viewport" content="width=device-width, initial-scale=1">\n'
        "<title>%s</title>\n<style>%s</style>\n</head>\n<body>\n%s\n%s\n</body>\n</html>\n"
    ) % (
        html.escape(meta.get("title", "Technical Report")),
        STYLE,
        title_block,
        body,
    )

    with open(output, "w", encoding="utf-8") as handle:
        handle.write(document)

    print("wrote %s" % output)
    print("open it in a browser and print to PDF (A4 margins are preset)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
