"""Run the packaged IAS Lua solver against Blender's live pose, in a private session."""
import math
import os
from pathlib import Path
import shutil
import struct
import subprocess
import tempfile

import numpy as np
from mathutils import Matrix, Quaternion, Vector

from . import format_v1
from .pose_driver import INTERPOLATIONS
from .native_preview import PreviewError, ordered_rest_pose
from .contact_profile_compiler import compile_profile
from .patch_profile_compiler import hash32, literal, quaternion


def matrix(row):
    return Matrix((row[:4], row[4:8], row[8:], (0., 0., 0., 1.)))


def packed_pose(transform):
    m = np.asarray(transform, dtype=np.float64)
    return (*m[:3, 3], *quaternion(m[:3, :3]))


def preview_rules(document):
    from .contact_profile_compiler import pchip_slopes

    rules = {}
    for row in document["rules"]:
        if not row["enabled"]:
            continue
        version = row.get("version", 1)
        inputs = []
        for source, reference, neutral in (("source", "reference", "neutral"),
                                           ("secondary", "secondary_reference", "secondary_neutral")):
            if source not in row:
                continue
            if version == 2 and not row.get(reference):
                raise PreviewError(f"{row['name']}：作为输入的根骨需要显式指定参考骨")
            w, x, y, z = map(float, np.asarray(row[neutral], dtype=np.float32))
            inputs.append([row[source], row.get(reference) or '', [x, y, z, w]])
        axes = []
        for axis in row["axes"]:
            points = np.asarray([[x, *output] for x, output in axis["points"]], dtype=np.float32).tolist()
            compiled = [-1 if axis["invert"] else 1, -1 if axis["invert_secondary"] else 1,
                        1 + "XYZ".index(axis["secondary_axis"]), points]
            if version == 2:
                kind = INTERPOLATIONS.index(axis["interpolation"])
                compiled.append(kind)
                if kind == 2:
                    compiled.append(pchip_slopes(points))
                elif kind == 3:
                    tangents = np.asarray(axis["tangents"], dtype=np.float32)
                    if tangents.shape != (len(points), 3) or not np.isfinite(tangents).all():
                        raise PreviewError(f"{row['name']}：每个 Hermite 采样需要三个有限的切线分量")
                    compiled.append(tangents.tolist())
            axes.append(compiled)
        for name, factor in row.get("chain_falloff", [(row["target"], 1.)]):
            if factor == 0:
                continue
            if name in rules:
                raise PreviewError(f"{name}：多个衣物姿态规则写入同一骨骼")
            rule = dict(inputs=inputs, axes=axes, influence=float(np.float32(row["influence"])) * float(np.float32(factor)),
                        mode=("SINGLE", "MAX", "MIN", "ADD").index(row["combination"]))
            if version == 2:
                rule["version"] = 2
            rules[name] = rule
    return rules


def virtual_unit(names, parents, rest):
    # The unit root precedes the real Blender bones. Compiler and playback use
    # the same mapping regardless of asset palette gaps or original bone order.
    count = len(rest)
    tf = 64
    unit = bytearray(tf + 16 + 136 * count)
    struct.pack_into("<I", unit, 52, tf)
    struct.pack_into("<I", unit, tf, count)
    first = tf + 16
    rest = np.asarray(rest, dtype=np.float64)
    for index, (parent, transform) in enumerate(zip(parents, rest)):
        # Match the unit exporter: solve in double precision before the wire's
        # single float rounding. A bone near a contact boundary is sensitive
        # to rounding a second time in a Blender matrix inversion.
        local = np.linalg.solve(rest[parent], transform) if index else transform
        struct.pack_into("<16f", unit, first + 64 * index, *local[:3, :3].T.ravel(), *local[:3, 3], 1, 1, 1, 0)
        struct.pack_into("<16f", unit, first + 64 * (count + index), *transform.T.ravel())
        struct.pack_into("<HH", unit, first + 128 * count + 4 * index, 0, parent if index else 65535)
        if index:
            struct.pack_into("<I", unit, first + 132 * count + 4 * index, hash32(names[index-1].encode()))
    return unit


class PatchPreview:

    def __init__(self, document, *, cache_root=None):
        self.process = None
        self.errors = None
        self.temp = None
        self.names, self.rest = ordered_rest_pose(document)
        wire = None
        if document["chains"] or not document.get("clothing_pose"):
            physical, _ = format_v1.build(document, preview=True)
            wire = format_v1.parse(physical, preview=True)
        by_name = {b["name"]: b for b in document["bones"]}
        slots = {by_name[name]["palette_slot"]: i for i, name in enumerate(self.names, 1)}
        self.parents = [0] + [slots.get(by_name[n]["parent_slot"], 0) for n in self.names]
        bones = [Matrix.Identity(4)] + [matrix(r) for r in self.rest]
        source_rows = [(n, by_name[n]["palette_slot"], 288) for n in self.names]
        rows = [(n, i, 288) for i, n in enumerate(self.names, 1)]
        unit = virtual_unit(self.names, self.parents, bones)
        rules = preview_rules(document["clothing_pose"]) if document.get("clothing_pose") else None
        # A legacy Blender rule may use armature space for a root input. The
        # virtual unit's unnamed root (slot 0, hash 0) is precisely that frame.
        if any(not ref for rule in (rules or {}).values() for _, ref, _ in rule['inputs']):
            rows.insert(0, ('', 0, 288))
        self.bin = Path(__file__).resolve().parents[2] / "bin"

        # The runtime partitions the complete profile by link and contact
        # dependencies. Keep one unit so cross-chain masks and pose inputs
        # still refer to the original nodes, including before export.
        self.definition = compile_profile(rows, unit, wire, rules, source_rows=source_rows,
                                          dynamic_facing=document.get("dynamic_facing"))
        unit_id = wire["unit_id"] if wire else "0000000000000001"
        self.parts = [(unit_id, self.definition)]
        # V1 rules can read engine world rotations outside the sampled physics
        # sources. Pass their animated frames without changing the game profile.
        self.world_nodes = set(self.definition["sources"])
        if self.definition.get('poseVersion') != 2:
            for rule in self.definition['rules']:
                for source, reference, _ in rule['inputs']:
                    self.world_nodes.update((source, reference))
        self.world_nodes = sorted(self.world_nodes)
        self.passive = [b[0] for b in self.definition["localBones"] if len(b) > 6 and b[6]]
        # The worker writes every non-passive local bone. Only reconstruct
        # animated locals for the other bones and their input transforms.
        solved = {b[0] - 1 for b in self.definition["localBones"] if len(b) <= 6 or not b[6]}
        self.animated_locals = [(index, parent) for index, parent in enumerate(self.parents)
                                if index and index not in solved]
        self.animated_nodes = sorted(({node - 1 for node in self.world_nodes}
                                      | {node for pair in self.animated_locals for node in pair}) - {0})
        self.reply_size = 1 + 8 * len(solved)
        directory = cache_root or os.environ.get("HD2PB_PREVIEW_CACHE")
        if directory:
            Path(directory).mkdir(parents=True, exist_ok=True)
        try:
            self.temp = tempfile.TemporaryDirectory(prefix="hd2_patch_", dir=directory)
            self.folder = Path(self.temp.name)
            # virtual_unit writes zero-based parent slots with 65535 for its
            # root. Stingray exposes 1-based node IDs and -1 for that root.
            desc = {"parts": [{"unit": key, "version": part.get("revision", 1), "definition": part}
                              for key, part in self.parts],
                    "worldNodes": self.world_nodes,
                    "parents": [-1, *(parent + 1 for parent in self.parents[1:])]}
            (self.folder / "profile.lua").write_text("return " + literal(desc), "utf8")
            for source, dest in (("HD2ContactPhysics.lua", "solver.lua"),
                                 ("HD2ContactRuntime.lua", "contact_runtime.lua"),
                                 ("HD2PatchPreview.lua", "worker.lua")):
                shutil.copyfile(self.bin / source, self.folder / dest)
            self.reset()
        except BaseException:
            self.close()
            raise

    def _stop(self):
        if self.process:
            try:
                self.process.stdin.close()
            except OSError:
                pass
            try:
                self.process.wait(timeout=1)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
            self.process.stdout.close()
            self.process = None
        if self.errors:
            self.errors.close()
            self.errors = None

    def _failure(self):
        process = self.process
        self._stop()
        msg = (self.folder / "errors.txt").read_text("utf8", errors="replace").strip()
        if not msg:
            msg = f"预览进程退出，退出码 {process.returncode}，缺少有效的骨骼回写"
        return PreviewError("物理预览失败，" + msg[-1400:])

    def reset(self):
        if self.temp is None:
            raise PreviewError("物理预览会话已关闭")
        self._stop()
        self.previous = None
        self.errors = (self.folder / "errors.txt").open("wb")
        self.process = subprocess.Popen([str(self.bin / "HD2PatchLua51.exe"), "worker.lua"],
                                        cwd=self.folder, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                        stderr=self.errors, creationflags=subprocess.CREATE_NO_WINDOW)
        if self.process.stdout.readline().strip() != b"READY":
            raise self._failure()

    def step(self, root, animated, seconds, *, matrices=False):
        """Accept Blender matrices directly for a unit-scale live session."""
        if self.process is None:
            raise PreviewError("物理预览会话已关闭")
        size = 4 if matrices else 12
        if len(animated) != len(self.names) or len(root) != size or any(len(row) != size for row in animated):
            raise PreviewError("物理预览矩阵数量不匹配")
        if not math.isfinite(seconds) or seconds < 0:
            raise PreviewError("物理预览时间或骨架矩阵无效")
        if self.previous is not None and seconds < self.previous:
            self.reset()
        if seconds == self.previous:
            return self._result(matrices), 1
        dt = self.definition.get("fixed_dt", 1/60) if self.previous is None else seconds - self.previous
        actor = np.asarray(root if matrices else matrix(root), dtype=np.float64)
        original = [None] * len(self.parents)
        original[0] = Matrix.Identity(4)
        for i in self.animated_nodes:
            original[i] = animated[i-1] if matrices else matrix(animated[i-1])
        local = [None] * len(self.parents)
        for i, parent in self.animated_locals:
            local[i] = original[parent].inverted_safe() @ original[i]
        data = [dt]
        for node in self.world_nodes:
            data.extend(packed_pose(actor @ np.asarray(original[node-1], dtype=np.float64)))
        for node in self.passive:
            data.extend(packed_pose(local[node-1]))
        try:
            self.process.stdin.write((" ".join(map(str, data)) + "\n").encode("ascii"))
            self.process.stdin.flush()
            reply = self.process.stdout.readline().split()
        except OSError as exc:
            raise self._failure() from exc
        if len(reply) != self.reply_size or reply[0] != b"POSE":
            raise self._failure()
        for pos in range(1, len(reply), 8):
            node = int(reply[pos])-1
            x,y,z,qx,qy,qz,qw = map(float, reply[pos+1:pos+8])
            transform = Quaternion((qw,qx,qy,qz)).to_matrix().to_4x4()
            transform.translation = Vector((x,y,z))
            local[node] = transform
        world = [original[0]]
        for index, parent in enumerate(self.parents[1:], 1):
            world.append(world[parent] @ local[index])
        self.world = world[1:]
        self.last_result = None
        self.previous = seconds
        return self._result(matrices), 1

    def _result(self, matrices):
        if matrices:
            return self.world
        if self.last_result is None:
            self.last_result = [t[0][:] + t[1][:] + t[2][:] for t in self.world]
        return self.last_result

    def close(self):
        self._stop()
        if self.temp:
            self.temp.cleanup()
            self.temp = None

    def __enter__(self):
        return self

    def __exit__(self, *_args):
        self.close()

