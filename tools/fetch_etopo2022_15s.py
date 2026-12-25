#!/usr/bin/env python3
"""
Download and convert NOAA ETOPO 2022 15-arc-second (~460 m/px) global GeoTIFF tiles
into compact little-endian uint16 raw heightmaps (.r16) in data/dem_etopo15s/.

Each 15x15 deg tile is 3600x3600 uint16 LE (25,920,000 bytes), linearly mapped from
[-11000.0, +8850.0] meters -> [0..65535]. Total for all 288 tiles ~= 7.1 GB.
Temporary .tif data lives purely in RAM per tile so extra disk overhead is ~0 MB.

Usage:
    python tools/fetch_etopo2022_15s.py --workers 4
    python tools/fetch_etopo2022_15s.py --only N45E135 N30E090 N15E090 N30E075 N60E000
"""

from __future__ import annotations

import argparse
import array
import concurrent.futures
import ctypes
import itertools
import os
import re
import struct
import sys
import threading
import time
import urllib.request
import zlib
from pathlib import Path

BASE_URL = "https://www.ngdc.noaa.gov/mgg/global/relief/ETOPO2022/data/15s/15s_surface_elev_gtif/"
MIN_ELEV = -11000.0
MAX_ELEV = 8850.0
SCALE_U16 = 65535.0 / (MAX_ELEV - MIN_ELEV)
EXPECTED_W = 3600
EXPECTED_H = 3600
EXPECTED_BYTES = EXPECTED_W * EXPECTED_H * 2

# Priority tiles downloaded first so Mt. Fuji, Thailand, Everest, Alps, and Grand Canyon work immediately
PRIORITY_TILES = [
    "N45E135",  # Japan / Mt. Fuji / Tokyo / Suruga Bay
    "N30E090",  # Northern Thailand / Doi Inthanon / Myanmar
    "N15E090",  # Bangkok / Central & Southern Thailand / Gulf of Thailand
    "N30E075",  # Himalayas / Mt. Everest / Nepal / Tibet
    "N60E000",  # Alps / Matterhorn / France / Switzerland / Germany
    "N45E000",  # Southern Alps / Italy / Mediterranean
    "N45E120",  # Korea / Kyushu / East China
    "N45W120",  # Western USA / Grand Canyon / Sierra Nevada
    "N30E105",  # Vietnam / South China / Taiwan
    "N15E105",  # Cambodia / Malaysia / South Vietnam
]

print_lock = threading.Lock()
_FAST_LIB_LOCK = threading.Lock()
_FAST_LIB = None


def _load_fast_lib() -> object | None:
    global _FAST_LIB
    with _FAST_LIB_LOCK:
        if _FAST_LIB is not None:
            return _FAST_LIB if _FAST_LIB is not False else None
        candidates = [
            Path(os.environ.get("PRED_CONV_DLL", "")) if os.environ.get("PRED_CONV_DLL") else None,
            Path(__file__).with_name("pred_conv.dll"),
        ]
        for c in candidates:
            if c and c.is_file():
                lib = ctypes.CDLL(str(c))
                lib.unpack_pred3_and_quantize.argtypes = [
                    ctypes.c_char_p, ctypes.c_int, ctypes.c_int, ctypes.c_int,
                    ctypes.c_int, ctypes.c_int, ctypes.c_int,
                    ctypes.c_float, ctypes.c_float,
                    ctypes.c_void_p,
                ]
                lib.unpack_pred3_and_quantize.restype = None
                _FAST_LIB = lib
                return lib
        _FAST_LIB = False
        return None


def decode_geotiff_to_r16(raw_bytes: bytes) -> bytes:
    bom = "<" if raw_bytes[:2] == b"II" else ">"
    _, ifd_off = struct.unpack_from(bom + "HI", raw_bytes, 2)
    count = struct.unpack_from(bom + "H", raw_bytes, ifd_off)[0]
    type_size = {1: 1, 2: 1, 3: 2, 4: 4, 5: 8, 12: 8}
    tags: dict[int, object] = {}
    for i in range(count):
        tag, typ, cnt, val_off = struct.unpack_from(bom + "HHI4s", raw_bytes, ifd_off + 2 + i * 12)
        sz = type_size.get(typ, 1) * cnt
        data = val_off[:sz] if sz <= 4 else raw_bytes[struct.unpack(bom + "I", val_off)[0] :][:sz]
        if tag in (256, 257, 258, 259, 317, 322, 323, 339):
            fmt = "H" if typ == 3 else "I"
            tags[tag] = struct.unpack(bom + fmt * cnt, data)[0]
        elif tag in (324, 325):
            fmt = "I" if typ == 4 else "H"
            tags[tag] = struct.unpack(bom + fmt * cnt, data)

    w = int(tags[256])  # type: ignore[arg-type]
    h = int(tags[257])  # type: ignore[arg-type]
    if w != EXPECTED_W or h != EXPECTED_H:
        raise ValueError(f"Unexpected dimensions {w}x{h}")
    tw = int(tags[322])  # type: ignore[arg-type]
    th = int(tags[323])  # type: ignore[arg-type]
    comp = int(tags[259])  # type: ignore[arg-type]
    pred = int(tags.get(317, 1))  # type: ignore[arg-type]
    offsets = tags[324]  # type: ignore[assignment]
    counts = tags[325]  # type: ignore[assignment]

    fast_lib = _load_fast_lib()
    if fast_lib is not None and pred == 3:
        out_buf = ctypes.create_string_buffer(EXPECTED_BYTES)
        tiles_x = (w + tw - 1) // tw
        unpack = fast_lib.unpack_pred3_and_quantize  # type: ignore[attr-defined]
        min_e = float(MIN_ELEV)
        scale = float(SCALE_U16)
        for tidx, (off, bcnt) in enumerate(zip(offsets, counts)):  # type: ignore[arg-type]
            tx = (tidx % tiles_x) * tw
            ty = (tidx // tiles_x) * th
            buf = zlib.decompress(raw_bytes[off : off + bcnt]) if comp == 8 else raw_bytes[off : off + bcnt]
            unpack(buf, tw, min(tw, w - tx), min(th, h - ty), w, tx, ty, min_e, scale, out_buf)
        return out_buf.raw

    float_buf = bytearray(w * h * 4)
    tiles_x = (w + tw - 1) // tw
    row_len = tw * 4
    acc = itertools.accumulate

    for tidx, (off, bcnt) in enumerate(zip(offsets, counts)):  # type: ignore[arg-type]
        tx = (tidx % tiles_x) * tw
        ty = (tidx // tiles_x) * th
        buf = zlib.decompress(raw_bytes[off : off + bcnt]) if comp == 8 else raw_bytes[off : off + bcnt]
        valid_w = min(tw, w - tx)
        valid_h = min(th, h - ty)
        for ry in range(valid_h):
            slice_start = ry * row_len
            dst_base = ((ty + ry) * w + tx) * 4
            if pred == 3:
                row = bytes(b & 0xFF for b in acc(buf[slice_start : slice_start + row_len]))
                float_buf[dst_base + 3 : dst_base + valid_w * 4 : 4] = row[0:valid_w]
                float_buf[dst_base + 2 : dst_base + valid_w * 4 : 4] = row[tw : tw + valid_w]
                float_buf[dst_base + 1 : dst_base + valid_w * 4 : 4] = row[2 * tw : 2 * tw + valid_w]
                float_buf[dst_base + 0 : dst_base + valid_w * 4 : 4] = row[3 * tw : 3 * tw + valid_w]
            else:
                float_buf[dst_base : dst_base + valid_w * 4] = buf[slice_start : slice_start + valid_w * 4]

    floats = array.array("f")
    floats.frombytes(float_buf)
    if sys.byteorder != "little":
        floats.byteswap()

    out_u16 = array.array("H", [0]) * (w * h)
    min_e = MIN_ELEV
    scale = SCALE_U16
    for i, elev in enumerate(floats):
        if elev != elev:  # NaN -> sea level
            elev = 0.0
        v = int((elev - min_e) * scale + 0.5)
        if v < 0:
            v = 0
        elif v > 65535:
            v = 65535
        out_u16[i] = v
    if sys.byteorder != "little":
        out_u16.byteswap()
    return out_u16.tobytes()


def list_remote_tiles() -> list[str]:
    req = urllib.request.Request(BASE_URL, headers={"User-Agent": "voxel-game-dem-fetcher/1.0"})
    with urllib.request.urlopen(req, timeout=30) as resp:
        html = resp.read().decode("utf-8", errors="ignore")
    names = sorted(set(re.findall(r"ETOPO_2022_v1_15s_([NS]\d{2}[EW]\d{3})_surface\.tif", html)))
    if not names:
        raise RuntimeError("No ETOPO 2022 15s tile links found")
    return names


def fetch_and_convert(tile_key: str, out_dir: Path, retries: int = 3) -> tuple[str, bool, str]:
    out_path = out_dir / f"{tile_key}.r16"
    if out_path.exists() and out_path.stat().st_size == EXPECTED_BYTES:
        return (tile_key, True, "cached")
    url = f"{BASE_URL}ETOPO_2022_v1_15s_{tile_key}_surface.tif"
    tmp_path = out_dir / f"{tile_key}.r16.tmp"
    last_err = ""
    for attempt in range(1, retries + 1):
        try:
            t0 = time.monotonic()
            req = urllib.request.Request(url, headers={"User-Agent": "voxel-game-dem-fetcher/1.0"})
            with urllib.request.urlopen(req, timeout=120) as resp:
                tif_bytes = resp.read()
            r16_bytes = decode_geotiff_to_r16(tif_bytes)
            if len(r16_bytes) != EXPECTED_BYTES:
                raise ValueError(f"Bad output size {len(r16_bytes)}")
            tmp_path.write_bytes(r16_bytes)
            os.replace(tmp_path, out_path)
            dt = time.monotonic() - t0
            return (tile_key, True, f"{len(tif_bytes) / 1e6:.1f}MB -> .r16 in {dt:.1f}s")
        except Exception as exc:  # noqa: BLE001
            last_err = str(exc)
            if tmp_path.exists():
                tmp_path.unlink(missing_ok=True)
            time.sleep(min(5.0, 1.5 * attempt))
    return (tile_key, False, last_err)


def main() -> int:
    parser = argparse.ArgumentParser(description="Fetch NOAA ETOPO 2022 15s global DEM tiles (.r16)")
    parser.add_argument("--out", default="data/dem_etopo15s", help="Output directory for .r16 tiles")
    parser.add_argument("--workers", type=int, default=4, help="Parallel downloads/conversions")
    parser.add_argument("--limit", type=int, default=0, help="Max tiles to fetch (0 = all 288)")
    parser.add_argument("--only", nargs="*", help="Specific tile keys (e.g. N45E135)")
    args = parser.parse_args()

    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)

    if args.only:
        tiles = list(args.only)
    else:
        remote = set(list_remote_tiles())
        ordered = [t for t in PRIORITY_TILES if t in remote]
        ordered.extend(sorted(t for t in remote if t not in set(ordered)))
        tiles = ordered
    if args.limit > 0:
        tiles = tiles[: args.limit]

    total = len(tiles)
    done = 0
    failed = 0
    t_start = time.monotonic()
    print(f"Fetching {total} ETOPO 2022 15s tiles into {out_dir} (workers={args.workers})...", flush=True)

    with concurrent.futures.ThreadPoolExecutor(max_workers=max(1, args.workers)) as pool:
        futs = [pool.submit(fetch_and_convert, t, out_dir) for t in tiles]
        for fut in concurrent.futures.as_completed(futs):
            key, ok, msg = fut.result()
            done += 1
            if not ok:
                failed += 1
            with print_lock:
                elapsed = time.monotonic() - t_start
                status = "OK" if ok else "FAIL"
                print(f"[{done:3d}/{total:3d}] {key} {status} ({msg}) | elapsed {elapsed:.0f}s", flush=True)

    print(f"Completed: {done - failed}/{total} OK, {failed} failed.", flush=True)
    return 0 if failed == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
