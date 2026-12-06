"""Keep the English site whole while its pages are still being translated.

The Chinese pages (``*.zh.md``) are written first; an English page
(``*.md``) follows later. Until then the English page is either missing or a
placeholder: a file holding only its title, with ``translation: pending`` in
its front matter, so that the English navigation already has every page. In
the English build only, this hook:

* points links to an untranslated page (missing or placeholder) at the
  Chinese page (``/zh/...html``), marked with the ``copp-zh-link`` class,
  which stylesheets/extra.css labels "(Chinese)". English pages therefore
  link to ``guide/path.md`` exactly as the Chinese pages do, and the link
  turns into an English link by itself once ``guide/path.md`` is translated;
* adds to each placeholder page a note that leads to the Chinese page;
* gives the English home page a script that sends anchors of the old
  single-page English documentation (``index.html#installation`` and so on)
  to the page that now covers each section: the English page where it is
  translated, otherwise the Chinese page.

To translate a page, replace its placeholder with the translation and drop
the ``translation: pending`` line.

Only inline links ``[text](target.md#anchor)`` are rewritten; reference-style
link definitions are left alone.
"""

from __future__ import annotations

import json
import posixpath
import re
from pathlib import Path

ZH_PREFIX = "/zh/"
ZH_LINK_TITLE = "Not translated yet: opens the Chinese page"
PENDING = re.compile(r"\A---\s*\n(?:.*\n)*?translation:\s*pending\s*\n(?:.*\n)*?---\s*\n")
PLACEHOLDER_NOTE = """
!!! note "Not translated yet"
    This page has not been translated into English yet. Read the [Chinese version]({url}).
"""

# [text](target) or [text](target "title"), not an image. The text may hold
# inline code or emphasis but no brackets.
INLINE_LINK = re.compile(
    r"(?<!!)\[(?P<text>[^\[\]]*)\]\((?P<target>[^()\s]+)(?P<title>\s+\"[^\"]*\")?\)"
    r"(?P<attrs>\{[^}]*\})?"
)
FENCE = re.compile(r"^(?P<indent>\s*)(?P<fence>`{3,}|~{3,})")

# Section anchors of the old single-page English documentation, mapped to the
# page (and anchor) that now covers each section.
LEGACY_ANCHORS = {
    "copp-documentation": ("index.md", ""),
    "core-problem": ("formulation/problem.md", ""),
    "path-parameterization": ("formulation/problem.md", "path-parameterization"),
    "optimal-path-parameterization": ("formulation/problem.md", "optimal-path-parameterization"),
    "installation": ("get-started/install.md", ""),
    "algorithm-selection": ("index.md", "algorithms"),
    "step-by-step-workflow": ("get-started/quickstart.md", ""),
    "step-1-construct-the-geometric-path": ("get-started/quickstart.md", "topp2-step-1"),
    "option-a-analytic-expression-with-automatic-differentiation": ("guide/path.md", "parametric"),
    "option-b-build-a-spline-from-waypoints": ("guide/path.md", "interpolating"),
    "option-c-user-provided-derivatives": ("guide/path.md", "evaluator"),
    "step-2-discretize-path-data": ("get-started/quickstart.md", "topp2-step-2"),
    "step-3-construct-constraints": ("get-started/quickstart.md", "topp2-step-3"),
    "step-4-call-the-solver": ("get-started/quickstart.md", "topp2-step-4"),
    "step-5-post-process-the-second-order-trajectory-second-order-only": (
        "get-started/quickstart.md",
        "topp2-step-5",
    ),
    "step-6-construct-and-solve-the-third-order-problem-third-order-only": (
        "get-started/quickstart.md",
        "third-order",
    ),
    "step-7-post-process-the-third-order-trajectory-third-order-only": (
        "get-started/quickstart.md",
        "topp3-step-5",
    ),
    "resource-management": ("get-started/quickstart.md", "full-code"),
    "step-by-step-summary": ("get-started/quickstart.md", "full-code"),
    "benchmark": ("reference/oss-vs-pro.md", "benchmark"),
    "time-optimal": ("reference/oss-vs-pro.md", "time-optimal"),
    "convex-objective": ("reference/oss-vs-pro.md", "convex-objective"),
    "docs-architecture": ("reference/api.md", ""),
    "documentation": ("reference/api.md", "documentation"),
    "project-architecture": ("reference/api.md", "project-architecture"),
    "citing": ("reference/citing.md", ""),
    "contact": ("index.md", "versions"),
}

LEGACY_SCRIPT = """
<script>
// Anchors of the old single-page English documentation lead to the page that
// now covers each section (written by tools/mkdocs_untranslated_pages.py).
(function () {
    "use strict";
    var pages = %s;
    var anchor = window.location.hash.slice(1);
    try {
        anchor = decodeURIComponent(anchor);
    } catch (error) {
        // Keep the raw hash.
    }
    if (!Object.prototype.hasOwnProperty.call(pages, anchor) || document.getElementById(anchor)) {
        return;
    }
    window.location.replace(pages[anchor]);
})();
</script>
"""


def _languages(config) -> tuple[str, str]:
    i18n = config.plugins.get("i18n")
    current = getattr(i18n, "current_language", None) or config.theme.get("language")
    default = getattr(i18n, "default_language", None) or "en"
    return str(current or ""), str(default)


def _is_english_build(config) -> bool:
    current, default = _languages(config)
    return current == default


def _html_path(src_uri: str) -> str:
    """URL path of a page under use_directory_urls: false."""
    return src_uri[: -len(".md")] + ".html"


def _has_chinese_page(config, src_uri: str) -> bool:
    zh_src = src_uri[: -len(".md")] + ".zh.md"
    return (Path(config["docs_dir"]) / zh_src).is_file()


def _is_placeholder(config, src_uri: str) -> bool:
    source = Path(config["docs_dir"]) / src_uri
    with source.open(encoding="utf-8-sig") as handle:
        head = handle.read(512).replace("\r\n", "\n")
    return PENDING.match(head) is not None


def _is_translated(config, files, src_uri: str) -> bool:
    """Whether the English build has a real (not placeholder) page."""
    return files.get_file_from_path(src_uri) is not None and not _is_placeholder(config, src_uri)


def _rewrite_line(line: str, page_dir: str, files, config) -> str:
    def replace(match: re.Match) -> str:
        target = match.group("target")
        if "://" in target or target.startswith(("/", "#", "mailto:")):
            return match.group(0)
        path, _, anchor = target.partition("#")
        if not path.endswith(".md"):
            return match.group(0)
        src_uri = posixpath.normpath(posixpath.join(page_dir, path))
        if _is_translated(config, files, src_uri):
            return match.group(0)
        if not _has_chinese_page(config, src_uri):
            return match.group(0)
        url = ZH_PREFIX + _html_path(src_uri) + (f"#{anchor}" if anchor else "")
        title = match.group("title") or f' "{ZH_LINK_TITLE}"'
        attrs = match.group("attrs")
        if attrs:
            attrs = attrs[:-1].rstrip() + " .copp-zh-link }"
        else:
            attrs = "{ .copp-zh-link }"
        return f"[{match.group('text')}]({url}{title}){attrs}"

    return INLINE_LINK.sub(replace, line)


def on_page_markdown(markdown: str, page, config, files):
    if not _is_english_build(config):
        return markdown

    src_uri = page.file.src_uri
    if str(page.meta.get("translation", "")).strip() == "pending" and _has_chinese_page(config, src_uri):
        note = PLACEHOLDER_NOTE.format(url=ZH_PREFIX + _html_path(src_uri))
        markdown = markdown.rstrip("\n") + "\n" + note

    page_dir = posixpath.dirname(src_uri)
    lines = markdown.split("\n")
    fence = None
    for i, line in enumerate(lines):
        opening = FENCE.match(line)
        if fence is None:
            if opening:
                fence = opening.group("fence")
                continue
            lines[i] = _rewrite_line(line, page_dir, files, config)
        elif opening and opening.group("fence").startswith(fence) and not line.strip()[len(opening.group("fence")):]:
            fence = None
    return "\n".join(lines)


def on_page_content(html: str, page, config, files):
    if not _is_english_build(config) or page.file.src_uri != "index.md":
        return html

    targets = {}
    for old_anchor, (src_uri, anchor) in LEGACY_ANCHORS.items():
        suffix = f"#{anchor}" if anchor else ""
        if src_uri == "index.md":
            target = suffix or "#"
        elif _is_translated(config, files, src_uri):
            target = _html_path(src_uri) + suffix
        elif _has_chinese_page(config, src_uri):
            target = ZH_PREFIX.lstrip("/") + _html_path(src_uri) + suffix
        else:
            continue
        targets[old_anchor] = target
    return html + LEGACY_SCRIPT % json.dumps(targets, ensure_ascii=False, indent=8).replace(
        "\n}", "\n    }"
    )
