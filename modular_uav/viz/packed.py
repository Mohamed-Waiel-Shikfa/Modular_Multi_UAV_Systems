"""A recording in a twentieth of its size, for the flights that come with the simulator (viz/chosen.py). Level: tooling.

    pack("results/runs/box-pair/mujoco-full", "modular_uav/viz/replay/gallery/pair")      # replay.bin -> replay.xz, flights.bin -> flights.xz
    array(folder)                                                  # the numbers of replay.bin again, whichever of the two is there

Every number is rounded to a step that no page can show, and only its change from one picture to the next is kept, compressed with xz (LZMA).
Many of these changes are zero. What comes back differs from the original by half a step at most. The air is the largest part by far, so only every
second picture of it is kept (AIR), and the ones between are drawn halfway. A packed recording is for looking at; the results in summary.json are
untouched. The file is a line of JSON, {"arrays": [{name, shape, type, steps, change, wide, gaps, frames, bytes}]}, and then the compressed arrays, one
after the other. In each, a number's own history lies in a row, first all low bytes, then the next ones.
"""
import json
import lzma
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

CF_ARM = 0.046                                               # m, for which the steps in space are meant; larger drones have larger ones
PLACE, TURN = 1e-4, 1 / 16384                                # m; of a quaternion, 0.007 degrees
FIXED = dict(t=1e-4, target=PLACE, flow_origin=1e-3, vbat=1e-3)
# Every other block has as many steps up to its largest values: 0.1 % of them is the 0.05 % that no curve on the pages shows
AIR = ("smoke", "flow_xz", "flow_ground")
SHARES = dict(thrust=2000, omega=2000, cmd=2000, rotor_force=1500, aero=1000, total=1000, bushing=1000, flow_xz=120, flow_ground=120, weld=500, gyro=1000, acc=1000, current=500)


def _steps(name, a, size):
    """The step of each number along the last axis, or one for all. size: how many times as large as a Crazyflie."""
    if name in ("pose", "est"):
        return [PLACE * size] * 3 + [TURN] * 4
    if name == "smoke":                                      # x y z, speed, age
        return [2e-3 * size] * 3 + [5e-2, 1e-2]
    if name == "target":
        return PLACE * size
    if name in FIXED:
        return FIXED[name]
    known = np.abs(a[np.isfinite(a)])
    return float(f"{max(np.percentile(known, 99.9) if known.size else 0, 1e-9) / SHARES.get(name, 1000):.3g}")


def _pack(name, a, steps):
    """One array, time along its first axis -> (its line in the head, its bytes)."""
    frames, a = len(a), a[::2] if name in AIR else a
    kind, gaps = a.dtype.str, ~np.isfinite(a)
    q = np.rint(np.where(gaps, 0, a).astype(float) / steps).astype(np.int64)
    wide = bool(np.abs(q).max(initial=0) > 32767)
    best = None
    for change in (False, True):
        x = np.diff(q, axis=0, prepend=np.zeros_like(q[:1])) if change else q
        x = x.astype("<i4" if wide else "<i2").reshape(len(x), -1).T.copy()               # a change that does not fit wraps around, and back
        planes = np.frombuffer(x.tobytes(), np.uint8).reshape(-1, x.itemsize).T.tobytes()
        body = lzma.compress((np.packbits(gaps.reshape(len(a), -1).T).tobytes() if gaps.any() else b"") + planes, preset=9)
        if best is None or len(body) < len(best[1]):
            best = change, body
    return dict(name=name, shape=list(a.shape), type=kind, steps=steps, change=best[0], wide=wide, gaps=bool(gaps.any()), frames=frames, bytes=len(best[1])), best[1]


def _unpack(head, body):
    shape, raw = head["shape"], lzma.decompress(body)
    count, frames = int(np.prod(shape)), shape[0]
    gaps, start = None, 0
    if head["gaps"]:
        start = -(-count // 8)
        gaps = np.unpackbits(np.frombuffer(raw, np.uint8, start), count=count).reshape(-1, frames).T.reshape(shape).astype(bool)
    kind = np.dtype("<i4" if head["wide"] else "<i2")
    x = np.frombuffer(raw, np.uint8, offset=start).reshape(kind.itemsize, -1).T.copy().view(kind).reshape(-1, frames)
    if head["change"]:
        x = np.cumsum(x, axis=1, dtype=kind)
    x = x.T.reshape(shape)
    if head["type"][1] == "i":
        return np.ascontiguousarray(x * np.asarray(head["steps"], x.dtype), head["type"])
    out = np.multiply(x, np.asarray(head["steps"], "<f4"), dtype="<f4")
    if gaps is not None:
        out[gaps] = np.nan
    return np.ascontiguousarray(out) if head["frames"] == frames else _between(out, head["frames"], head["name"] == "smoke")


def _between(some, frames, tracers):
    """The pictures between every two. A tracer whose age drops is another one from then on: the old one goes on by half its last step, or else the
    new one comes in by half its next."""
    out = np.empty((frames, *some.shape[1:]), some.dtype)
    out[::2] = some
    middle = (some[:-1] + some[1:]) / 2
    if tracers and len(some) > 2:
        step, same = some[1:] - some[:-1], some[1:, :, 4] > some[:-1, :, 4]                # of the tracers that stay
        step[~same] = 0
        on, back = some[:-1].copy(), some[1:].copy()
        on[1:] += step[:-1] / 2
        back[:-1] -= step[1:] / 2
        middle = np.where(same[..., None], middle, np.where(np.isfinite(on), on, back))
    out[1:2 * len(middle):2] = middle
    if frames % 2 == 0:
        out[-1] = some[-1]
    return out


def _write(path, arrays):
    with ThreadPoolExecutor(4) as pool:
        done = list(pool.map(lambda x: _pack(*x), arrays))
    with open(path, "wb") as f:
        f.write(json.dumps(dict(arrays=[head for head, _ in done]), separators=(",", ":")).encode() + b"\n")
        for _, body in done:
            f.write(body)


def _read(path, only=None):
    """{name: array} of a packed file, or of some of its arrays."""
    with open(path, "rb") as f:
        heads, parts = json.loads(f.readline())["arrays"], []
        for head in heads:
            if only is None or head["name"] in only:
                parts.append((head, f.read(head["bytes"])))
            else:
                f.seek(head["bytes"], 1)
    with ThreadPoolExecutor(4) as pool:                      # the decompression leaves the interpreter free
        return {head["name"]: a for (head, _), a in zip(parts, pool.map(lambda p: _unpack(*p), parts))}


# ------------------------------------------------------------------ recordings
def there(folder, name="replay.bin"):
    """The file that holds the numbers of a recording, plain or packed; None without one."""
    plain = Path(folder) / name
    return next((p for p in (plain, plain.with_suffix(".xz")) if p.is_file()), None)


def _blocks(man):
    return [(name, start, shape) for name, start, shape in man["frame"]["blocks"]]


def array(folder, man=None):
    """(frames, floats) float32: what replay.bin holds, frame after frame."""
    file = there(folder)
    man = man or json.loads((Path(folder) / "replay.json").read_text())
    if file.suffix == ".bin":
        return np.memmap(file, "<f4", "r").reshape(-1, man["frame"]["floats"])
    parts = _read(file)
    out = np.empty((len(parts["t"]), man["frame"]["floats"]), "<f4")
    for name, start, shape in _blocks(man):
        out[:, start:start + int(np.prod(shape))] = parts[name].reshape(len(out), -1)
    return out


def block(folder, man, name):
    """One block of a recording, (frames, *shape), without reading the others."""
    file = there(folder)
    if file.suffix == ".xz":
        return _read(file, (name,))[name]
    start, shape = next((start, shape) for n, start, shape in _blocks(man) if n == name)
    return array(folder, man)[:, start:start + int(np.prod(shape))].reshape(-1, *shape)


def flights(folder, man):
    """(poses, measures) of many flights (viz/many.py)."""
    file = there(folder, "flights.bin")
    shape, count = (man["frames"], len(man["flights"]), man["n"], 8), len(man["measures"])
    if file.suffix == ".bin":
        return np.memmap(file, "<i2", "r", 0, shape), np.memmap(file, "<f4", "r", 2 * int(np.prod(shape)), (count, *shape[1::-1]))
    parts = _read(file)
    return parts["poses"], np.moveaxis(parts["measures"], 0, 2)


def content(folder, name):
    """The bytes of replay.bin or flights.bin, for the pages."""
    if name == "replay.bin":
        return array(folder).tobytes()
    poses, measures = flights(folder, json.loads((Path(folder) / "flights.json").read_text()))
    return poses.tobytes() + np.ascontiguousarray(measures).tobytes()


def pack(folder, out):
    """The numbers of a recording, packed into the folder `out`. -> the size of the file."""
    folder, out = Path(folder), Path(out)
    out.mkdir(parents=True, exist_ok=True)
    if (folder / "flights.json").is_file():
        man = json.loads((folder / "flights.json").read_text())
        poses, measures = flights(folder, man)
        rows = np.moveaxis(np.asarray(measures), 2, 0)                                    # time first
        per = [[[_steps(m["name"], rows[:, k], 1)] for k, m in enumerate(man["measures"])]]
        path, arrays = out / "flights.xz", [("poses", np.asarray(poses), [1] * 3 + [16] * 4 + [100]), ("measures", rows, per)]
    else:
        man = json.loads((folder / "replay.json").read_text())
        size, all_ = max(m["arm"] for m in man["modules"]) / CF_ARM, array(folder, man)
        path, arrays = out / "replay.xz", []
        for name, start, shape in _blocks(man):
            a = np.asarray(all_[:, start:start + int(np.prod(shape))]).reshape(-1, *shape)
            arrays.append((name, a, _steps(name, a, size)))
    _write(path, arrays)
    return path.stat().st_size
