"""MkDocs hook: add a content hash to the URLs of the site's own CSS and JavaScript.

The site serves stylesheets/extra.css and javascripts/*.js under fixed names,
and browsers and the CDN keep them for hours (max-age=14400). After a deploy,
a visitor could get the new HTML with the old CSS, which breaks the layout.
With `?v=<hash of the file>` appended, every change to a file changes its URL,
so the new version is fetched at once and an unchanged file stays cached.

The vendored MathJax under javascripts/mathjax/ is left alone: it never
changes, and it locates its own components from its URL.
"""

import hashlib
from pathlib import Path

SKIP_PREFIXES = ("javascripts/mathjax/",)


def _versioned(path: str, docs_dir: Path) -> str:
    if "?" in path or "://" in path or path.startswith(("/", "//")) or path.startswith(SKIP_PREFIXES):
        return path
    file = docs_dir / path
    if not file.is_file():
        return path
    digest = hashlib.sha256(file.read_bytes()).hexdigest()[:10]
    return f"{path}?v={digest}"


def on_config(config):
    docs_dir = Path(config["docs_dir"])
    config["extra_css"] = [_versioned(path, docs_dir) for path in config["extra_css"]]
    scripts = config["extra_javascript"]
    for index, script in enumerate(scripts):
        if isinstance(script, str):
            scripts[index] = _versioned(script, docs_dir)
        else:
            script.path = _versioned(script.path, docs_dir)
    return config
