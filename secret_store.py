"""Keeps website tokens out of the project folder.

On Windows they are encrypted so only this Windows user on this computer can read
them. Anywhere else they are kept in memory only, until vASW closes.
"""
import ctypes
import json
import os
import sys

_memory = {}


def _path():
    folder = os.environ.get("VASW_SECRET_DIR") or os.path.join(os.environ.get("APPDATA", ""), "vASW")
    return os.path.join(folder, "tokens.dat")


class _Blob(ctypes.Structure):
    _fields_ = [("size", ctypes.c_uint32), ("data", ctypes.POINTER(ctypes.c_char))]


def _crypt(name, data):
    """Run CryptProtectData or CryptUnprotectData."""
    buffer = ctypes.create_string_buffer(data, len(data))
    source = _Blob(len(data), ctypes.cast(buffer, ctypes.POINTER(ctypes.c_char)))
    result = _Blob()
    function = getattr(ctypes.WinDLL("crypt32", use_last_error=True), name)
    function.argtypes = [ctypes.POINTER(_Blob), ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p,
                         ctypes.c_void_p, ctypes.c_uint32, ctypes.POINTER(_Blob)]
    no_prompt = 1
    if not function(ctypes.byref(source), None, None, None, None, no_prompt, ctypes.byref(result)):
        raise OSError(f"Windows could not protect the tokens (error {ctypes.get_last_error()})")
    try:
        return ctypes.string_at(result.data, result.size)
    finally:
        free = ctypes.WinDLL("kernel32").LocalFree
        free.argtypes = [ctypes.c_void_p]
        free(result.data)


def load():
    """Read the saved tokens. A missing or unreadable file means none are saved."""
    _memory.clear()
    if sys.platform != "win32":
        return
    try:
        with open(_path(), "rb") as f:
            data = json.loads(_crypt("CryptUnprotectData", f.read()).decode("utf-8"))
        _memory.update({str(k): str(v) for k, v in data.items() if v})
    except (OSError, ValueError, AttributeError):
        pass


def get(name):
    return _memory.get(name, "")


def put(name, value):
    """Save one token, or remove it when the value is empty."""
    if value:
        _memory[name] = value
    else:
        _memory.pop(name, None)
    if sys.platform != "win32":
        return
    path = _path()
    os.makedirs(os.path.dirname(path), exist_ok=True)
    temporary = path + ".tmp"
    with open(temporary, "wb") as f:
        f.write(_crypt("CryptProtectData", json.dumps(_memory).encode("utf-8")))
    os.replace(temporary, path)


def is_valid(value):
    """Only plain visible characters may go in a web request header."""
    return 8 <= len(value) <= 500 and all("!" <= character <= "~" for character in value)


load()
