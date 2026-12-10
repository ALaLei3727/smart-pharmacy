"""Apollo-style logging calls for the Python nodes and operator console."""

import logging
from logging.handlers import RotatingFileHandler
import os
from pathlib import Path

LOGGER = logging.getLogger("pharmacy")
LOGGER.setLevel(logging.DEBUG)
LOGGER.propagate = False


def configure_logging(directory=None):
    if LOGGER.handlers:
        return
    directory = Path(directory or os.environ.get("PHARMACY_LOG_DIR", "log"))
    directory.mkdir(parents=True, exist_ok=True)
    formatter = logging.Formatter("%(asctime)s %(levelname)-7s %(message)s")
    console = logging.StreamHandler()
    console.setFormatter(formatter)
    LOGGER.addHandler(console)
    for filename, levels in {
        "INFO.log": (logging.INFO, logging.WARNING),
        "ERROR.log": (logging.ERROR, logging.CRITICAL),
        "DEBUG.log": (logging.DEBUG, logging.ERROR, logging.CRITICAL),
    }.items():
        handler = RotatingFileHandler(directory / filename, maxBytes=4 * 1024 * 1024,
                                      backupCount=3, encoding="utf-8")
        handler.setFormatter(formatter)
        handler.addFilter(lambda record, allowed=levels: record.levelno in allowed)
        LOGGER.addHandler(handler)


def _write(level, message, args):
    if not LOGGER.handlers:
        configure_logging()
    LOGGER.log(level, message, *args)


def ainfo(message, *args):
    _write(logging.INFO, message, args)


def aerror(message, *args):
    _write(logging.ERROR, message, args)


def adebug(message, *args):
    _write(logging.DEBUG, message, args)
