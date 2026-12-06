"""Silence one mkdocs-static-i18n warning that does not apply to this site.

mkdocs-static-i18n warns on every build that Material's contextual language
switcher (switching to the *same* page in the other language) does not work
with ``navigation.instant``. The English site is a single page, so the switcher
always targets the language's home page and nothing is lost. Without this
filter the warning would fail ``mkdocs build --strict``.

The filter is installed on the plugin's own logger when the hook module is
loaded, before any plugin event runs, so it drops the record before it can
propagate to MkDocs' strict-mode warning counter. Every other message passes.
"""

from __future__ import annotations

import logging


I18N_RECONFIGURE_LOGGER = "mkdocs.plugins.mkdocs_static_i18n.reconfigure"
INSTANT_SWITCHER_WARNING = "language switcher contextual link is not compatible"


class InstantSwitcherWarningFilter(logging.Filter):
    def filter(self, record: logging.LogRecord) -> bool:
        return INSTANT_SWITCHER_WARNING not in record.getMessage()


def _install() -> None:
    logger = logging.getLogger(I18N_RECONFIGURE_LOGGER)
    if not any(isinstance(f, InstantSwitcherWarningFilter) for f in logger.filters):
        logger.addFilter(InstantSwitcherWarningFilter())


_install()


def on_config(config):
    _install()
    return config
