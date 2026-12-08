"""Fail-closed bounded local I/O, contained directory walker, exact-decimal JSON decoding, and numeric guards."""

from __future__ import annotations

import ctypes
import decimal
import errno
import json
import math
import os
import stat
from fractions import Fraction
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

MAX_INPUT_BYTES = 2 * 1024 * 1024  # 2 MiB hard cap per input file
MAX_BUNDLE_ENTRIES = 10000
MAX_BUNDLE_DEPTH = 32
MAX_JSON_DEPTH = 32
MAX_DECIMAL_TEXT_LEN = 64
MAX_DECIMAL_EXPONENT = 300
MAX_ID_LEN = 128

WINDOWS_RESERVED_DEVICES = frozenset({
    "CON", "CONIN$", "CONOUT$", "PRN", "AUX", "NUL",
    *(f"COM{i}" for i in range(0, 10)),
    *(f"LPT{i}" for i in range(0, 10)),
    "COM\u00b9", "COM\u00b2", "COM\u00b3",
    "LPT\u00b9", "LPT\u00b2", "LPT\u00b3",
})


class InputValidationError(ValueError):
    """Raised when an input file, CLI argument, or structural safety cap is violated."""

    def __init__(self, code: str, message: str) -> None:
        super().__init__(message)
        self.code = code
        self.message = message


def is_finite_number(value: Any) -> bool:
    """Return True strictly for finite int/float/Decimal/Fraction in {0} U [10^-300, 10^300)."""
    if isinstance(value, bool):
        return False
    if isinstance(value, decimal.Decimal):
        return value.is_finite() and (value == 0 or (-MAX_DECIMAL_EXPONENT <= value.adjusted() < MAX_DECIMAL_EXPONENT))
    if isinstance(value, Fraction):
        if value == 0:
            return True
        av = abs(value)
        return Fraction(1, 10 ** MAX_DECIMAL_EXPONENT) <= av < Fraction(10 ** MAX_DECIMAL_EXPONENT)
    if not isinstance(value, (int, float)):
        return False
    if isinstance(value, int):
        return abs(value) < 10 ** MAX_DECIMAL_EXPONENT
    if not math.isfinite(value):
        return False
    if value == 0.0:
        return True
    d = decimal.Decimal(str(value))
    return d.is_finite() and (-MAX_DECIMAL_EXPONENT <= d.adjusted() < MAX_DECIMAL_EXPONENT)


def fraction_to_inward_float(
    val: Fraction,
    lo: Optional[Fraction],
    hi: Optional[Fraction],
    field_name: str,
) -> Tuple[float, Fraction]:
    """Convert an exact Fraction to an IEEE-754 float guaranteed to satisfy lo <= Fraction(f) <= hi."""
    try:
        f = float(val)
    except OverflowError as exc:
        raise InputValidationError("UNREPRESENTABLE_INTERVAL", f"Field '{field_name}' value overflows float.") from exc
    if not math.isfinite(f):
        raise InputValidationError("UNREPRESENTABLE_INTERVAL", f"Field '{field_name}' value is non-finite.")

    if lo is not None and Fraction(f) < lo:
        f = math.nextafter(f, math.inf)
    if hi is not None and Fraction(f) > hi:
        f = math.nextafter(f, -math.inf)

    if not math.isfinite(f):
        raise InputValidationError("UNREPRESENTABLE_INTERVAL", f"Field '{field_name}' cannot be represented within bounds.")
    if not is_finite_number(f):
        # Resolve sub-floor gap (0 < |f| < 1e-300) to the nearest wire-domain boundary (0.0 or +-1e-300) inside [lo, hi]
        if f != 0.0 and abs(f) < 1e-300:
            candidates = []
            for cand in (0.0, 1e-300, -1e-300):
                cf = Fraction(cand)
                if (lo is None or cf >= lo) and (hi is None or cf <= hi):
                    candidates.append((abs(cf - val), cand))
            if candidates:
                candidates.sort(key=lambda item: item[0])
                f = candidates[0][1]
            else:
                raise InputValidationError(
                    "UNREPRESENTABLE_INTERVAL",
                    f"No wire-domain float ({{0}} U [10^-300, 10^300)) exists inside permitted envelope for '{field_name}'.",
                )
        else:
            raise InputValidationError(
                "UNREPRESENTABLE_INTERVAL",
                f"Float representation for '{field_name}' falls outside finite wire domain {{0}} U [10^-300, 10^300).",
            )
    delivered_exact = Fraction(f)
    if (lo is not None and delivered_exact < lo) or (hi is not None and delivered_exact > hi):
        raise InputValidationError(
            "UNREPRESENTABLE_INTERVAL",
            f"No IEEE-754 float exists inside permitted envelope for '{field_name}'.",
        )
    return f, delivered_exact


def to_exact_fraction(value: Any, name: str = "value") -> Fraction:
    """Convert int/float/Decimal/str/Fraction into an exact Fraction without binary float drift."""
    if isinstance(value, bool):
        raise InputValidationError("INVALID_NUMBER", f"Field '{name}' must be a finite non-Boolean number.")
    if isinstance(value, Fraction):
        if not is_finite_number(value):
            raise InputValidationError("INVALID_NUMBER", f"Field '{name}' is out of finite rational bounds.")
        return value
    if isinstance(value, str):
        raw_s = value.strip()
        if not raw_s or len(raw_s) > MAX_DECIMAL_TEXT_LEN:
            raise InputValidationError("INVALID_NUMBER", f"Field '{name}' must be a valid finite decimal.")
        try:
            d = decimal.Decimal(raw_s)
        except decimal.InvalidOperation as exc:
            raise InputValidationError("INVALID_NUMBER", f"Field '{name}' is not a valid decimal number.") from exc
        if not is_finite_number(d):
            raise InputValidationError("INVALID_NUMBER", f"Field '{name}' is out of finite decimal bounds.")
        return Fraction(d)
    if isinstance(value, decimal.Decimal):
        if not is_finite_number(value):
            raise InputValidationError("INVALID_NUMBER", f"Field '{name}' is out of finite decimal bounds.")
        return Fraction(value)
    if isinstance(value, int):
        if not is_finite_number(value):
            raise InputValidationError("INVALID_NUMBER", f"Field '{name}' exceeds finite integer bounds.")
        return Fraction(value)
    if isinstance(value, float):
        if not is_finite_number(value):
            raise InputValidationError("INVALID_NUMBER", f"Field '{name}' is out of finite decimal exponent bounds.")
        return Fraction(decimal.Decimal(str(value)))
    raise InputValidationError("INVALID_NUMBER", f"Field '{name}' must be a finite non-Boolean number.")


def validate_safety_scale(value: Any, name: str = "safety_scale") -> Fraction:
    """Validate an exact rational safety scale strictly within (0, 1] (zero binary-float drift)."""
    try:
        frac = to_exact_fraction(value, name=name)
    except InputValidationError as exc:
        raise InputValidationError("INVALID_LIMIT", exc.message) from exc
    if frac <= 0 or frac > 1:
        raise InputValidationError("INVALID_LIMIT", f"Threshold '{name}' must be within (0, 1.0].")
    return frac


def _coerce_safe_path(path: Any) -> Path:
    if not isinstance(path, (str, os.PathLike)):
        raise InputValidationError("UNSAFE_PATH_REJECTED", "Path must be a string or PathLike object.")
    try:
        raw = os.fspath(path)
    except TypeError as exc:
        raise InputValidationError("UNSAFE_PATH_REJECTED", "Invalid path object.") from exc
    if not isinstance(raw, str) or not raw or "\x00" in raw:
        raise InputValidationError("UNSAFE_PATH_REJECTED", "Empty, non-string, or NUL-containing path rejected.")
    try:
        raw.encode("utf-8", errors="strict")
    except UnicodeEncodeError as exc:
        raise InputValidationError("UNSAFE_PATH_REJECTED", "Path contains invalid Unicode surrogate.") from exc
    return Path(raw)


def _reject_unsafe_path_syntax(path: Path) -> None:
    raw = str(path)
    if "\x00" in raw or not raw:
        raise InputValidationError("UNSAFE_PATH_REJECTED", "Empty or NUL-containing path rejected.")
    norm_slash = raw.replace("\\", "/")
    if (
        raw.startswith("\\\\")
        or raw.startswith("//")
        or norm_slash == "/dev"
        or norm_slash.startswith("/dev/")
        or (len(path.parts) >= 2 and path.parts[0] in ("/", "\\") and path.parts[1] == "dev")
    ):
        raise InputValidationError(
            "UNSAFE_PATH_REJECTED",
            "Network (UNC) and device paths are rejected under the local-only policy.",
        )
    if ".." in path.parts:
        raise InputValidationError(
            "UNSAFE_PATH_REJECTED",
            "Parent traversal ('..') path components are rejected under the local-only policy.",
        )
    if os.name == "nt":
        for idx, part in enumerate(path.parts):
            is_drive_root = (
                idx == 0
                and len(part) >= 2
                and part[0].isalpha()
                and part[1] == ":"
                and (
                    (len(part) == 2 and part == path.drive)
                    or (len(part) == 3 and part[2] in ("\\", "/") and part == path.anchor)
                )
            )
            if is_drive_root:
                continue
            if ":" in part:
                raise InputValidationError(
                    "UNSAFE_PATH_REJECTED",
                    "Colon-suffixed device names and alternate data streams are rejected on Windows.",
                )
            stem = part.rstrip(" .:").split(":", 1)[0].split(".", 1)[0].rstrip(" ").upper()
            if stem in WINDOWS_RESERVED_DEVICES:
                raise InputValidationError(
                    "UNSAFE_PATH_REJECTED",
                    "Windows reserved device names are rejected under the local-only policy.",
                )


def _reject_windows_remote_drive(abs_path: Path) -> None:
    drive = abs_path.drive
    if not drive:
        raise InputValidationError("UNSAFE_PATH_REJECTED", "Missing local drive letter on Windows path.")
    kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)
    get_drive_type = kernel32.GetDriveTypeW
    get_drive_type.argtypes = [ctypes.c_wchar_p]
    get_drive_type.restype = ctypes.c_uint32
    dtype = get_drive_type(drive + "\\")
    if dtype in (0, 1, 4):
        raise InputValidationError(
            "UNSAFE_PATH_REJECTED",
            "Mapped network drives and non-local drive roots are rejected under the local-only policy.",
        )


def _reject_symlink_chain_windows_topdown(abs_path: Path) -> None:
    _reject_windows_remote_drive(abs_path)
    parts = abs_path.parts
    if not parts:
        return
    cur = Path(parts[0])
    for part in parts[1:]:
        cur = cur / part
        try:
            st = os.lstat(cur)
        except FileNotFoundError:
            break
        except OSError as exc:
            raise InputValidationError("FILE_READ_ERROR", f"Unable to inspect path: {abs_path.name}") from exc
        if stat.S_ISLNK(st.st_mode):
            raise InputValidationError("SYMLINK_REJECTED", f"Symbolic links are rejected: {abs_path.name}")
        reparse_attr = getattr(stat, "FILE_ATTRIBUTE_REPARSE_POINT", 0)
        if reparse_attr and (getattr(st, "st_file_attributes", 0) & reparse_attr):
            raise InputValidationError("SYMLINK_REJECTED", f"Reparse points/symlinks are rejected: {abs_path.name}")


def _windows_final_path_from_winhandle(handle: int) -> Path:
    kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)
    get_final = kernel32.GetFinalPathNameByHandleW
    get_final.argtypes = [ctypes.c_void_p, ctypes.c_wchar_p, ctypes.c_uint32, ctypes.c_uint32]
    get_final.restype = ctypes.c_uint32

    buf_len = get_final(ctypes.c_void_p(handle), None, 0, 0)
    if buf_len == 0:
        raise InputValidationError("FILE_READ_ERROR", "Unable to resolve final path for opened handle.")
    buf = ctypes.create_unicode_buffer(buf_len + 1)
    written = get_final(ctypes.c_void_p(handle), buf, buf_len + 1, 0)
    if written == 0 or written > buf_len:
        raise InputValidationError("FILE_READ_ERROR", "Failed to query final path for opened handle.")
    final_raw = buf.value
    upper_raw = final_raw.upper()
    if upper_raw.startswith("\\\\?\\UNC\\") or upper_raw.startswith("\\\\.\\"):
        raise InputValidationError("UNSAFE_PATH_REJECTED", "Opened handle resolved to a network (UNC) or device path.")
    if final_raw.startswith("\\\\?\\"):
        final_raw = final_raw[4:]
    final_path = Path(final_raw)
    _reject_windows_remote_drive(final_path)
    return final_path


class _BY_HANDLE_FILE_INFORMATION(ctypes.Structure):
    _fields_ = [
        ("dwFileAttributes", ctypes.c_uint32),
        ("ftCreationTimeLow", ctypes.c_uint32),
        ("ftCreationTimeHigh", ctypes.c_uint32),
        ("ftLastAccessTimeLow", ctypes.c_uint32),
        ("ftLastAccessTimeHigh", ctypes.c_uint32),
        ("ftLastWriteTimeLow", ctypes.c_uint32),
        ("ftLastWriteTimeHigh", ctypes.c_uint32),
        ("dwVolumeSerialNumber", ctypes.c_uint32),
        ("nFileSizeHigh", ctypes.c_uint32),
        ("nFileSizeLow", ctypes.c_uint32),
        ("nNumberOfLinks", ctypes.c_uint32),
        ("nFileIndexHigh", ctypes.c_uint32),
        ("nFileIndexLow", ctypes.c_uint32),
    ]


def _windows_handle_info(handle: int) -> Tuple[int, Tuple[int, int, int]]:
    kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)
    get_info = kernel32.GetFileInformationByHandle
    get_info.argtypes = [ctypes.c_void_p, ctypes.POINTER(_BY_HANDLE_FILE_INFORMATION)]
    get_info.restype = ctypes.c_int
    info = _BY_HANDLE_FILE_INFORMATION()
    if not get_info(ctypes.c_void_p(handle), ctypes.byref(info)):
        raise InputValidationError("FILE_READ_ERROR", "Unable to query Windows handle file identity.")
    return info.dwFileAttributes, (info.dwVolumeSerialNumber, info.nFileIndexHigh, info.nFileIndexLow)


def _windows_open_handle_no_reparse(abs_path: Path, is_dir: bool) -> int:
    kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)
    create_file = kernel32.CreateFileW
    create_file.argtypes = [
        ctypes.c_wchar_p, ctypes.c_uint32, ctypes.c_uint32, ctypes.c_void_p,
        ctypes.c_uint32, ctypes.c_uint32, ctypes.c_void_p,
    ]
    create_file.restype = ctypes.c_void_p
    close_handle = kernel32.CloseHandle
    close_handle.argtypes = [ctypes.c_void_p]
    close_handle.restype = ctypes.c_int

    invalid_handle = ctypes.c_void_p(-1).value
    access = 0 if is_dir else 0x80000000
    flags = 0x00200000 | (0x02000000 if is_dir else 0)
    h = create_file(str(abs_path), access, 7, None, 3, flags, None)
    if h is None or h == invalid_handle:
        err_no = ctypes.get_last_error()
        if err_no in (2, 3):
            raise InputValidationError(
                "DIR_NOT_FOUND" if is_dir else "FILE_NOT_FOUND",
                f"{'Directory' if is_dir else 'Input file'} not found: {abs_path.name}",
            )
        raise InputValidationError("FILE_READ_ERROR", f"Unable to open local handle: {abs_path.name}")

    try:
        attrs, _ = _windows_handle_info(h)
        reparse_flag = getattr(stat, "FILE_ATTRIBUTE_REPARSE_POINT", 0x0400)
        dir_flag = 0x0010
        if attrs & reparse_flag:
            raise InputValidationError("SYMLINK_REJECTED", f"Reparse points/symlinks are rejected: {abs_path.name}")
        if is_dir and not (attrs & dir_flag):
            raise InputValidationError("NOT_A_DIRECTORY", f"Path is not a regular local directory: {abs_path.name}")
        if not is_dir and (attrs & dir_flag):
            raise InputValidationError("NOT_A_FILE", f"Input path is not a regular file: {abs_path.name}")
        return int(h)
    except BaseException:
        close_handle(ctypes.c_void_p(h))
        raise


def _windows_close_handle(handle: int) -> None:
    kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)
    close_handle = kernel32.CloseHandle
    close_handle.argtypes = [ctypes.c_void_p]
    close_handle.restype = ctypes.c_int
    close_handle(ctypes.c_void_p(handle))


def _is_subpath_case_sensitive(child: Path, root: Path, allow_equal: bool = False) -> bool:
    c_parts = child.parts
    r_parts = root.parts
    if allow_equal and c_parts == r_parts:
        return True
    return len(c_parts) > len(r_parts) and c_parts[:len(r_parts)] == r_parts


def _windows_verify_ancestor_identity(
    final_path: Path,
    root_final_path: Path,
    root_file_id: Tuple[int, int, int],
    allow_equal: bool = False,
) -> None:
    if not _is_subpath_case_sensitive(final_path, root_final_path, allow_equal=allow_equal):
        raise InputValidationError("PATH_OUTSIDE_ROOT", f"Opened handle escapes workspace root: {final_path.name}")
    h_anc = _windows_open_handle_no_reparse(root_final_path, is_dir=True)
    try:
        _, anc_id = _windows_handle_info(h_anc)
        if anc_id != root_file_id:
            raise InputValidationError("PATH_OUTSIDE_ROOT", f"Workspace root identity changed during open: {final_path.name}")
    finally:
        _windows_close_handle(h_anc)


def _open_dir_no_symlinks_posix(abs_dir: Path) -> int:
    if not (
        hasattr(os, "O_DIRECTORY")
        and hasattr(os, "O_NOFOLLOW")
        and hasattr(os, "O_NONBLOCK")
        and (os.open in getattr(os, "supports_dir_fd", ()))
    ):
        raise InputValidationError(
            "UNSUPPORTED_CONTAINMENT",
            "POSIX safe directory checks require O_NOFOLLOW, O_DIRECTORY, O_NONBLOCK, and dir_fd support.",
        )
    anchor = abs_dir.anchor or "/"
    parts = abs_dir.parts[1:]
    if any(p in ("", ".", "..") for p in parts) or (anchor == "/" and len(parts) >= 1 and parts[0] == "dev"):
        raise InputValidationError("UNSAFE_PATH_REJECTED", f"Invalid or device POSIX path: {abs_dir.name}")
    dir_flags = os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW | os.O_NONBLOCK
    cur_fd = os.open(anchor, dir_flags)
    try:
        for part in parts:
            next_fd = os.open(part, dir_flags, dir_fd=cur_fd)
            os.close(cur_fd)
            cur_fd = next_fd
        return cur_fd
    except BaseException:
        try:
            os.close(cur_fd)
        except OSError:
            pass
        raise


def _open_relative_from_dirfd_posix(base_dir_fd: int, rel_parts: Tuple[str, ...], open_flags: int) -> int:
    if not rel_parts or any(p in ("", ".", "..") for p in rel_parts):
        raise InputValidationError("PATH_OUTSIDE_ROOT", "Invalid relative path under root directory.")
    dir_flags = os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW | os.O_NONBLOCK
    cur_fd = base_dir_fd
    owns_cur = False
    try:
        for part in rel_parts[:-1]:
            next_fd = os.open(part, dir_flags, dir_fd=cur_fd)
            if owns_cur:
                os.close(cur_fd)
            cur_fd = next_fd
            owns_cur = True
        return os.open(rel_parts[-1], open_flags, dir_fd=cur_fd)
    finally:
        if owns_cur:
            try:
                os.close(cur_fd)
            except OSError:
                pass


def _open_path_no_symlinks_posix(abs_target: Path, open_flags: int) -> int:
    if not (
        hasattr(os, "O_DIRECTORY")
        and hasattr(os, "O_NOFOLLOW")
        and hasattr(os, "O_NONBLOCK")
        and (os.open in getattr(os, "supports_dir_fd", ()))
    ):
        raise InputValidationError(
            "UNSUPPORTED_CONTAINMENT",
            "POSIX safe file opens require O_NOFOLLOW, O_DIRECTORY, O_NONBLOCK, and dir_fd support.",
        )
    anchor = abs_target.anchor or "/"
    parts = abs_target.parts[1:]
    if not parts or any(p in ("", ".", "..") for p in parts) or (anchor == "/" and parts[0] == "dev"):
        raise InputValidationError("UNSAFE_PATH_REJECTED", f"Invalid or device POSIX path: {abs_target.name}")
    dir_flags = os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW | os.O_NONBLOCK
    cur_fd = os.open(anchor, dir_flags)
    try:
        for part in parts[:-1]:
            next_fd = os.open(part, dir_flags, dir_fd=cur_fd)
            os.close(cur_fd)
            cur_fd = next_fd
        return os.open(parts[-1], open_flags, dir_fd=cur_fd)
    finally:
        try:
            os.close(cur_fd)
        except OSError:
            pass


def read_text_bounded(
    path: Path,
    max_bytes: int = MAX_INPUT_BYTES,
    root_dir: Optional[Path] = None,
) -> str:
    """Open one approved local regular file non-blockingly with handle/dir_fd containment and <= max_bytes+1 cap."""
    if isinstance(max_bytes, bool) or not isinstance(max_bytes, int) or max_bytes <= 0 or max_bytes > MAX_INPUT_BYTES:
        raise InputValidationError("INVALID_CONFIG", f"max_bytes must be an integer in [1, {MAX_INPUT_BYTES}].")
    safe_path = _coerce_safe_path(path)
    _reject_unsafe_path_syntax(safe_path)
    abs_target = Path(os.path.abspath(str(safe_path)))
    _reject_unsafe_path_syntax(abs_target)

    abs_root: Optional[Path] = None
    safe_root: Optional[Path] = None
    if root_dir is not None:
        safe_root = _coerce_safe_path(root_dir)
        _reject_unsafe_path_syntax(safe_root)
        abs_root = Path(os.path.abspath(str(safe_root)))
        _reject_unsafe_path_syntax(abs_root)

    resolved_root: Optional[Path] = None
    win_root_handle: Optional[int] = None
    win_root_file_id: Optional[Tuple[int, int, int]] = None
    posix_rel_parts: Optional[Tuple[str, ...]] = None
    posix_root_fd: Optional[int] = None

    if os.name == "nt":
        _reject_symlink_chain_windows_topdown(abs_target)
        if abs_root is not None:
            _reject_symlink_chain_windows_topdown(abs_root)
            win_root_handle = _windows_open_handle_no_reparse(abs_root, is_dir=True)
            try:
                _, win_root_file_id = _windows_handle_info(win_root_handle)
                resolved_root = _windows_final_path_from_winhandle(win_root_handle)
            except BaseException:
                _windows_close_handle(win_root_handle)
                win_root_handle = None
                raise
        open_flags = os.O_RDONLY | getattr(os, "O_BINARY", 0)
    else:
        if not (
            hasattr(os, "O_NOFOLLOW")
            and hasattr(os, "O_DIRECTORY")
            and hasattr(os, "O_NONBLOCK")
            and (os.open in getattr(os, "supports_dir_fd", ()))
        ):
            raise InputValidationError(
                "UNSUPPORTED_CONTAINMENT",
                "POSIX safe file opens require O_NOFOLLOW, O_DIRECTORY, O_NONBLOCK, and dir_fd support.",
            )
        if abs_root is not None and safe_root is not None:
            try:
                rel_path = abs_target.relative_to(abs_root)
            except ValueError as exc:
                raise InputValidationError("PATH_OUTSIDE_ROOT", f"Input path escapes workspace root: {safe_path.name}") from exc
            if not rel_path.parts or any(p in ("", ".", "..") for p in rel_path.parts):
                raise InputValidationError("PATH_OUTSIDE_ROOT", f"Invalid relative target under root: {safe_path.name}")
            posix_rel_parts = rel_path.parts
            try:
                posix_root_fd = _open_dir_no_symlinks_posix(abs_root)
            except InputValidationError:
                raise
            except FileNotFoundError as exc:
                raise InputValidationError("DIR_NOT_FOUND", f"Workspace root not found: {safe_root.name}") from exc
            except OSError as exc:
                if exc.errno == errno.ELOOP:
                    raise InputValidationError("SYMLINK_REJECTED", f"Symbolic links are rejected: {safe_root.name}") from exc
                raise InputValidationError("FILE_READ_ERROR", f"Unable to open workspace root: {safe_root.name}") from exc
        open_flags = os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK

    fd: Optional[int] = None
    try:
        if os.name == "nt":
            import msvcrt

            h_file = _windows_open_handle_no_reparse(abs_target, is_dir=False)
            try:
                final_handle_path = _windows_final_path_from_winhandle(h_file)
                if resolved_root is not None and win_root_file_id is not None:
                    _windows_verify_ancestor_identity(final_handle_path, resolved_root, win_root_file_id, allow_equal=False)
                fd = msvcrt.open_osfhandle(h_file, open_flags)
            except BaseException:
                if fd is None:
                    _windows_close_handle(h_file)
                raise
        elif posix_root_fd is not None and posix_rel_parts is not None:
            fd = _open_relative_from_dirfd_posix(posix_root_fd, posix_rel_parts, open_flags)
        else:
            fd = _open_path_no_symlinks_posix(abs_target, open_flags)

        st = os.fstat(fd)
        if not stat.S_ISREG(st.st_mode):
            raise InputValidationError("NOT_A_FILE", f"Input path is not a regular file: {safe_path.name}")

        chunks: List[bytes] = []
        total = 0
        limit_plus_one = max_bytes + 1
        while total < limit_plus_one:
            chunk = os.read(fd, min(65536, limit_plus_one - total))
            if not chunk:
                break
            chunks.append(chunk)
            total += len(chunk)
        if total > max_bytes:
            raise InputValidationError("FILE_TOO_LARGE", f"Input file exceeds {max_bytes} byte safety limit.")
        raw = b"".join(chunks)
    except InputValidationError:
        raise
    except FileNotFoundError as exc:
        raise InputValidationError("FILE_NOT_FOUND", f"Input file not found: {safe_path.name}") from exc
    except OSError as exc:
        if exc.errno == errno.ELOOP:
            raise InputValidationError("SYMLINK_REJECTED", f"Symbolic links are rejected: {safe_path.name}") from exc
        raise InputValidationError("FILE_READ_ERROR", f"Failed to read input file ({exc.__class__.__name__}): {safe_path.name}") from exc
    finally:
        if fd is not None:
            try:
                os.close(fd)
            except OSError:
                pass
        if win_root_handle is not None:
            try:
                _windows_close_handle(win_root_handle)
            except OSError:
                pass
        if posix_root_fd is not None:
            try:
                os.close(posix_root_fd)
            except OSError:
                pass

    if b"\x00" in raw:
        raise InputValidationError("BINARY_INPUT_REJECTED", "Binary NUL byte detected in text input.")
    try:
        return raw.decode("utf-8", errors="strict")
    except UnicodeDecodeError as exc:
        raise InputValidationError("INVALID_UTF8", f"Input file is not valid UTF-8: {safe_path.name}") from exc


def list_files_bounded_contained(
    bundle_dir: Path,
    root_dir: Optional[Path] = None,
    max_entries: int = MAX_BUNDLE_ENTRIES,
) -> List[str]:
    """Enumerate relative POSIX file paths inside a local directory fail-closed (no symlinks/reparse/escapes)."""
    if isinstance(max_entries, bool) or not isinstance(max_entries, int) or max_entries <= 0 or max_entries > MAX_BUNDLE_ENTRIES:
        raise InputValidationError("INVALID_CONFIG", f"max_entries must be in [1, {MAX_BUNDLE_ENTRIES}].")
    safe_dir = _coerce_safe_path(bundle_dir)
    _reject_unsafe_path_syntax(safe_dir)
    abs_dir = Path(os.path.abspath(str(safe_dir)))
    _reject_unsafe_path_syntax(abs_dir)

    abs_root: Optional[Path] = None
    safe_root: Optional[Path] = None
    if root_dir is not None:
        safe_root = _coerce_safe_path(root_dir)
        _reject_unsafe_path_syntax(safe_root)
        abs_root = Path(os.path.abspath(str(safe_root)))
        _reject_unsafe_path_syntax(abs_root)

    rel_files: List[str] = []
    entries_seen = 0

    if os.name == "nt":
        _reject_symlink_chain_windows_topdown(abs_dir)
        win_root_handle: Optional[int] = None
        win_root_id: Optional[Tuple[int, int, int]] = None
        resolved_root: Optional[Path] = None
        h_bundle: Optional[int] = None
        try:
            if abs_root is not None:
                _reject_symlink_chain_windows_topdown(abs_root)
                win_root_handle = _windows_open_handle_no_reparse(abs_root, is_dir=True)
                _, win_root_id = _windows_handle_info(win_root_handle)
                resolved_root = _windows_final_path_from_winhandle(win_root_handle)

            h_bundle = _windows_open_handle_no_reparse(abs_dir, is_dir=True)
            resolved_bundle = _windows_final_path_from_winhandle(h_bundle)
            if resolved_root is not None and win_root_id is not None:
                _windows_verify_ancestor_identity(resolved_bundle, resolved_root, win_root_id, allow_equal=True)

            stack: List[Tuple[Path, str, int, Tuple[int, int, int]]] = [
                (resolved_bundle, "", 0, _windows_handle_info(h_bundle)[1])
            ]
            reparse_flag = getattr(stat, "FILE_ATTRIBUTE_REPARSE_POINT", 0x0400)
            while stack:
                cur_dir, prefix, depth, expected_dir_id = stack.pop()
                if depth > MAX_BUNDLE_DEPTH:
                    raise InputValidationError("BUNDLE_DEPTH_EXCEEDED", f"Bundle directory exceeds depth cap ({MAX_BUNDLE_DEPTH}).")
                h_cur = _windows_open_handle_no_reparse(cur_dir, is_dir=True)
                try:
                    _, cur_id = _windows_handle_info(h_cur)
                    if cur_id != expected_dir_id:
                        raise InputValidationError("PATH_OUTSIDE_ROOT", f"Directory identity changed during traversal: {cur_dir.name}")
                    cur_entries: List[str] = []
                    try:
                        with os.scandir(cur_dir) as it:
                            for entry in it:
                                entries_seen += 1
                                if entries_seen > max_entries:
                                    raise InputValidationError("BUNDLE_TOO_LARGE", f"Bundle directory exceeds {max_entries} entry cap.")
                                cur_entries.append(entry.name)
                    except InputValidationError:
                        raise
                    except OSError as exc:
                        raise InputValidationError("FILE_READ_ERROR", f"Unable to enumerate directory: {cur_dir.name}") from exc
                    cur_entries.sort()
                    for name in cur_entries:
                        child_path = cur_dir / name
                        try:
                            st = os.lstat(child_path)
                        except OSError as exc:
                            raise InputValidationError("FILE_READ_ERROR", f"Unable to stat bundle entry: {name}") from exc
                        if stat.S_ISLNK(st.st_mode) or (reparse_flag and (getattr(st, "st_file_attributes", 0) & reparse_flag)):
                            raise InputValidationError("SYMLINK_REJECTED", f"Bundle contains symlink/reparse point: {name}")
                        rel_posix = f"{prefix}/{name}" if prefix else name
                        if stat.S_ISDIR(st.st_mode):
                            if depth + 1 > MAX_BUNDLE_DEPTH:
                                raise InputValidationError("BUNDLE_DEPTH_EXCEEDED", f"Bundle directory exceeds depth cap ({MAX_BUNDLE_DEPTH}).")
                            h_sub = _windows_open_handle_no_reparse(child_path, is_dir=True)
                            try:
                                _, sub_id = _windows_handle_info(h_sub)
                                sub_final = _windows_final_path_from_winhandle(h_sub)
                                if not _is_subpath_case_sensitive(sub_final, resolved_bundle, allow_equal=False):
                                    raise InputValidationError("PATH_OUTSIDE_ROOT", f"Subdirectory escapes bundle root: {name}")
                            finally:
                                _windows_close_handle(h_sub)
                            stack.append((child_path, rel_posix, depth + 1, sub_id))
                        elif stat.S_ISREG(st.st_mode):
                            rel_files.append(rel_posix)
                        else:
                            raise InputValidationError("UNSAFE_PATH_REJECTED", f"Special non-regular file in bundle: {name}")
                finally:
                    _windows_close_handle(h_cur)
        finally:
            if h_bundle is not None:
                try:
                    _windows_close_handle(h_bundle)
                except OSError:
                    pass
            if win_root_handle is not None:
                try:
                    _windows_close_handle(win_root_handle)
                except OSError:
                    pass
        rel_files.sort()
        return rel_files

    # POSIX kernel-enforced openat traversal
    dir_flags = os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW | os.O_NONBLOCK
    posix_root_fd: Optional[int] = None
    bundle_fd: Optional[int] = None
    try:
        if abs_root is not None and safe_root is not None:
            try:
                rel_to_root = abs_dir.relative_to(abs_root)
            except ValueError as exc:
                raise InputValidationError("PATH_OUTSIDE_ROOT", f"bundle_dir escapes workspace root: {safe_dir.name}") from exc
            if any(p in ("", ".", "..") for p in rel_to_root.parts):
                raise InputValidationError("PATH_OUTSIDE_ROOT", f"Invalid bundle_dir relative to root: {safe_dir.name}")
            posix_root_fd = _open_dir_no_symlinks_posix(abs_root)
            if not rel_to_root.parts:
                bundle_fd = os.dup(posix_root_fd)
            else:
                bundle_fd = _open_relative_from_dirfd_posix(posix_root_fd, rel_to_root.parts, dir_flags)
            # Release root FD immediately once bundle_fd is pinned so peak DFS open FDs stays <= MAX_BUNDLE_DEPTH + 2
            os.close(posix_root_fd)
            posix_root_fd = None
        else:
            bundle_fd = _open_dir_no_symlinks_posix(abs_dir)

        st_b = os.fstat(bundle_fd)
        if not stat.S_ISDIR(st_b.st_mode):
            raise InputValidationError("NOT_A_DIRECTORY", f"Path is not a regular local directory: {safe_dir.name}")

        # Iterative DFS POSIX openat + scandir(fd) walk (zero RecursionError, <= MAX_BUNDLE_DEPTH+2 open FDs!)
        def _iter_dir_entries(cur_fd: int) -> List[str]:
            nonlocal entries_seen
            names: List[str] = []
            try:
                with os.scandir(cur_fd) as it:
                    for entry in it:
                        entries_seen += 1
                        if entries_seen > max_entries:
                            raise InputValidationError("BUNDLE_TOO_LARGE", f"Bundle directory exceeds {max_entries} entry cap.")
                        names.append(entry.name)
            except InputValidationError:
                raise
            except OSError as exc:
                raise InputValidationError("FILE_READ_ERROR", "Unable to enumerate bundle directory.") from exc
            names.sort()
            return names

        posix_stack: List[Tuple[int, List[str], int, str, int]] = [
            (bundle_fd, _iter_dir_entries(bundle_fd), 0, "", 0)
        ]
        bundle_fd = None
        try:
            while posix_stack:
                cur_fd, names, idx, prefix, depth = posix_stack[-1]
                if idx >= len(names):
                    posix_stack.pop()
                    try:
                        os.close(cur_fd)
                    except OSError:
                        pass
                    continue
                name = names[idx]
                posix_stack[-1] = (cur_fd, names, idx + 1, prefix, depth)
                try:
                    st_e = os.lstat(name, dir_fd=cur_fd)
                except OSError as exc:
                    raise InputValidationError("FILE_READ_ERROR", f"Unable to stat bundle entry: {name}") from exc
                if stat.S_ISLNK(st_e.st_mode):
                    raise InputValidationError("SYMLINK_REJECTED", f"Bundle contains symlink: {name}")
                rel_posix = f"{prefix}/{name}" if prefix else name
                if stat.S_ISDIR(st_e.st_mode):
                    if depth + 1 > MAX_BUNDLE_DEPTH:
                        raise InputValidationError("BUNDLE_DEPTH_EXCEEDED", f"Bundle directory exceeds depth cap ({MAX_BUNDLE_DEPTH}).")
                    sub_fd = os.open(name, dir_flags, dir_fd=cur_fd)
                    try:
                        sub_names = _iter_dir_entries(sub_fd)
                    except BaseException:
                        try:
                            os.close(sub_fd)
                        except OSError:
                            pass
                        raise
                    posix_stack.append((sub_fd, sub_names, 0, rel_posix, depth + 1))
                elif stat.S_ISREG(st_e.st_mode):
                    rel_files.append(rel_posix)
                else:
                    raise InputValidationError("UNSAFE_PATH_REJECTED", f"Special non-regular file in bundle: {name}")
        finally:
            while posix_stack:
                rem_fd = posix_stack.pop()[0]
                try:
                    os.close(rem_fd)
                except OSError:
                    pass
    except InputValidationError:
        raise
    except FileNotFoundError as exc:
        raise InputValidationError("DIR_NOT_FOUND", f"Directory not found: {safe_dir.name}") from exc
    except NotADirectoryError as exc:
        raise InputValidationError("NOT_A_DIRECTORY", f"Path is not a regular local directory: {safe_dir.name}") from exc
    except OSError as exc:
        if exc.errno == errno.ELOOP:
            raise InputValidationError("SYMLINK_REJECTED", f"Symbolic links are rejected: {safe_dir.name}") from exc
        if exc.errno == errno.ENOTDIR:
            raise InputValidationError("NOT_A_DIRECTORY", f"Path is not a regular local directory: {safe_dir.name}") from exc
        raise InputValidationError("FILE_READ_ERROR", f"Unable to inspect bundle directory: {safe_dir.name}") from exc
    finally:
        if bundle_fd is not None:
            try:
                os.close(bundle_fd)
            except OSError:
                pass
        if posix_root_fd is not None:
            try:
                os.close(posix_root_fd)
            except OSError:
                pass

    rel_files.sort()
    return rel_files


def _reject_json_constant(token: str) -> Any:
    raise InputValidationError("NONSTANDARD_JSON_CONSTANT", f"Nonstandard JSON constant rejected: {token}")


def _parse_exact_int(token: str) -> int:
    if len(token) > MAX_DECIMAL_TEXT_LEN:
        raise InputValidationError("NON_FINITE_NUMBER", "JSON integer literal exceeds 64-character safety cap.")
    return int(token)


def _parse_exact_decimal(token: str) -> decimal.Decimal:
    if len(token) > MAX_DECIMAL_TEXT_LEN:
        raise InputValidationError("NON_FINITE_NUMBER", "JSON numeric literal exceeds 64-character precision cap.")
    try:
        d = decimal.Decimal(token)
    except decimal.InvalidOperation as exc:
        raise InputValidationError("NON_FINITE_NUMBER", "Invalid decimal literal in JSON.") from exc
    if not is_finite_number(d):
        raise InputValidationError("NON_FINITE_NUMBER", "JSON decimal literal out of finite safety bounds.")
    return d


def _no_duplicate_keys_hook(pairs: List[Tuple[str, Any]]) -> Dict[str, Any]:
    out: Dict[str, Any] = {}
    for k, v in pairs:
        try:
            k.encode("utf-8", errors="strict")
        except UnicodeEncodeError as exc:
            raise InputValidationError("INVALID_UNICODE_SURROGATE", "JSON key contains lone UTF-16 surrogate.") from exc
        if k in out:
            raise InputValidationError("DUPLICATE_JSON_KEY", "Duplicate JSON key rejected.")
        out[k] = v
    return out


def _check_json_tree(obj: Any, depth: int = 0) -> None:
    if depth > MAX_JSON_DEPTH:
        raise InputValidationError("JSON_DEPTH_EXCEEDED", f"JSON nesting exceeds {MAX_JSON_DEPTH} levels.")
    if isinstance(obj, dict):
        for k, v in obj.items():
            if isinstance(k, str):
                try:
                    k.encode("utf-8", errors="strict")
                except UnicodeEncodeError as exc:
                    raise InputValidationError("INVALID_UNICODE_SURROGATE", "JSON key contains lone UTF-16 surrogate.") from exc
            _check_json_tree(v, depth + 1)
    elif isinstance(obj, list):
        for v in obj:
            _check_json_tree(v, depth + 1)
    elif isinstance(obj, str):
        try:
            obj.encode("utf-8", errors="strict")
        except UnicodeEncodeError as exc:
            raise InputValidationError("INVALID_UNICODE_SURROGATE", "JSON string contains lone UTF-16 surrogate.") from exc
    elif isinstance(obj, (int, float, decimal.Decimal)) and not isinstance(obj, bool):
        if not is_finite_number(obj):
            raise InputValidationError("NON_FINITE_NUMBER", "JSON contains non-finite or overflowing numeric literal.")


def parse_json_exact_text(text: str, source_name: str = "payload") -> Dict[str, Any]:
    """Parse a JSON object string fail-closed with bounded numeric tokens, duplicate-key & surrogate rejection."""
    try:
        data = json.loads(
            text,
            parse_int=_parse_exact_int,
            parse_float=_parse_exact_decimal,
            parse_constant=_reject_json_constant,
            object_pairs_hook=_no_duplicate_keys_hook,
        )
    except InputValidationError:
        raise
    except (json.JSONDecodeError, RecursionError, ValueError) as exc:
        raise InputValidationError("INVALID_JSON", f"Malformed or unsafe JSON in {source_name}.") from exc
    if not isinstance(data, dict):
        raise InputValidationError("JSON_ROOT_NOT_OBJECT", "JSON root must be an object.")
    _check_json_tree(data, 0)
    return data


def load_json_exact(
    path: Path,
    max_bytes: int = MAX_INPUT_BYTES,
    root_dir: Optional[Path] = None,
) -> Dict[str, Any]:
    """Load a UTF-8 JSON object from disk with bounded local-only I/O."""
    text = read_text_bounded(path, max_bytes=max_bytes, root_dir=root_dir)
    return parse_json_exact_text(text, source_name=Path(str(path)).name)
