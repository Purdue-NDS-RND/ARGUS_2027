"""Keys taken out of text before it is printed, logged or committed (DAT-02). No ROS.

The 2026 notebook had its Roboflow key in a download address. The repo is
public, so everything the conversion prints or writes that came from
Roboflow goes through `strip_keys` first.

An address loses its whole query and fragment and any user and password in
it, not only the parts named like a key: nothing here needs them, and a
service can call its key anything. What is left of a key outside a whole
address (`?key=`, `&api_key=`, `api_key="..."`, `Roboflow("...")`, an
environment variable, a header) goes by its name.
"""

from __future__ import annotations

import re
from typing import Iterable

REMOVED = "<removed>"
ADDRESS = re.compile(r"\b[a-z][a-z0-9+.-]*://[^\s'\"<>`]+", re.IGNORECASE)
_NAME = r"(?:(?:[\w-]|%5F|%2D)*(?:key|token|secret|password|passwd|signature)|sig|auth)"
_JOIN = r"\\?(?:[?&;#]|&amp;|\\u0026|%3F|%26)"
_VALUE = r"[^\s&#;'\"<>\\`),]+"
IN_QUERY = re.compile(rf"({_JOIN}\s*{_NAME}\\?(?:=|%3D)){_VALUE}", re.IGNORECASE)
# The same names in code, configuration and shell.
_CODE_NAME = r"[\w-]*(?:api[_-]?key|access[_-]?key|private[_-]?key|token|secret|password|passwd)"
ASSIGNED = re.compile(rf"""(\b{_CODE_NAME}\\?["']?\]?\s*=\s*\\?["']?|\b{_CODE_NAME}\\?["']\s*[:,]\s*\\?["']|\b[\w-]*api[_-]?key:\s*\\?["']?){_VALUE}""", re.IGNORECASE)
# Other names that end in `key` are mostly nobody's secret (sort(key=...)): only a long value with a digit in it goes.
ENDS_IN_KEY = re.compile(r"""(\b[\w-]*key\\?["']?\]?\s*[:=]\s*\\?["']?)(?=[\w-]*\d)[\w-]{12,}""", re.IGNORECASE)
SPACED = re.compile(rf"(--{_CODE_NAME}\s+|\b(?-i:[A-Z][A-Z0-9_]*(?:KEY|TOKEN|SECRET|PASSWORD))\s+){_VALUE}", re.IGNORECASE)
CALLED = re.compile(r"""(\bRoboflow\(\s*\\?["'])[^"'\\]+""")
HEADER = re.compile(rf"(\bBearer\s+){_VALUE}", re.IGNORECASE)
OPAQUE = re.compile(r"(?<!\w)(?=[A-Za-z]*\d)(?=\d*[A-Za-z])[A-Za-z0-9]{16,}(?!\w)")


def _bare_address(match: "re.Match[str]") -> str:
    scheme, rest = match.group(0).split("://", 1)
    rest = re.split(r"[?#]", rest, maxsplit=1)[0]  # an escaped or path-borne `&key=` is IN_QUERY's
    host, slash, path = rest.partition("/")
    return f"{scheme}://{host.rsplit('@', 1)[-1]}{slash}{path}"


def strip_keys(text: str, secrets: Iterable[str] = ()) -> str:
    """`text` with every key in it removed. `secrets` are keys known by value: they go wherever they stand."""
    text = str(text)
    for secret in secrets:
        if secret:
            text = text.replace(secret, REMOVED)
    text = ADDRESS.sub(_bare_address, text)
    text = IN_QUERY.sub(rf"\g<1>{REMOVED}", text)
    for pattern in (CALLED, HEADER, SPACED, ASSIGNED, ENDS_IN_KEY):
        text = pattern.sub(rf"\g<1>{REMOVED}", text)
    return text


def strip_opaque(text: str) -> str:
    """`text` without its long words of letters and digits mixed, which is what a key looks like when nothing names it."""
    return OPAQUE.sub(REMOVED, text)


def strip_addresses(text: str) -> str:
    """`text` with whole addresses removed, for what is to be public: an address can be the secret."""
    return re.sub(r"\b[\w.-]*roboflow\.com[^\s'\"<>`]*", "<address removed>", ADDRESS.sub("<address removed>", text))
