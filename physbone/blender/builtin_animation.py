"""Offline game clips sampled onto the author's own Rest skeleton."""
from bisect import bisect_right
from functools import lru_cache
import gzip
import json
import math
from pathlib import Path

from mathutils import Matrix, Quaternion, Vector

from ..core.native_preview import PreviewError
from . import preview_gait

CLIPS = (
    ('MARCH', '表情－齐步走', '潜兵原版齐步走'),
    ('MARCH_SWAY', '表情－齐步走变体（上身摆动）', '潜兵原版齐步走上身摆动变体'),
    ('WALK', '普通向前走', '潜兵原版行走'),
    ('RUN', '向前跑', '潜兵原版跑步'),
    ('SPRINT', '快跑', '潜兵原版快跑'),
)


@lru_cache(maxsize=1)
def library():
    path = Path(__file__).resolve().parents[2] / 'assets/preview_animations.json.gz'
    try:
        with gzip.open(path, 'rt', encoding='utf8') as stream:
            data = json.load(stream)
        return validate_data(data, required_clips={row[0] for row in CLIPS})
    except (OSError, ValueError, KeyError, TypeError) as error:
        raise PreviewError(f'内置潜兵动画无法读取：{error}') from error


def validate_data(data, *, required_clips=None):
    if (data['schema'] != 'HD2BuiltinAnimations1' or not data['clips']
            or required_clips is not None and set(data['clips']) != required_clips):
        raise PreviewError('动画库版本或条目不完整')
    names = {bone['name'] for bone in data['bones']}
    if len(names) != len(data['bones']):
        raise PreviewError('源骨名重复')
    for bone in data['bones']:
        if bone['parent'] is not None and bone['parent'] not in names:
            raise PreviewError('源骨架父级缺失')
        if len(bone['rest']) != 12 or not all(math.isfinite(v) for v in bone['rest']):
            raise PreviewError('源骨架 Rest 无效')
    for clip in data['clips'].values():
        if not math.isfinite(clip['duration']) or clip['duration'] <= 0:
            raise PreviewError('动画时长无效')
        if not clip['tracks'] or not set(clip['tracks']) <= names:
            raise PreviewError('动画骨表不匹配')
        for track in clip['tracks'].values():
            for channel, size in (('position', 4), ('rotation', 5)):
                keys = track.get(channel, ())
                if not keys or keys[0][0] != 0:
                    raise PreviewError('动画缺少初始状态')
                previous = -1.
                for key in keys:
                    if (len(key) != size or not all(math.isfinite(value) for value in key)
                            or key[0] <= previous or key[0] > clip['duration'] + 1.e-5):
                        raise PreviewError('动画关键帧无效')
                    if channel == 'rotation' and sum(value * value for value in key[1:]) < 1.e-10:
                        raise PreviewError('动画旋转四元数无效')
                    previous = key[0]
    return data


def _matrix(values):
    return Matrix(tuple(tuple(values[row * 4 + col] for col in range(4)) for row in range(3))
                  + ((0., 0., 0., 1.),))


def _rotation(key):
    return Quaternion((key[4], key[1], key[2], key[3])).normalized()


def _channel(keys, times, seconds, rotation=False):
    index = max(0, bisect_right(times, seconds) - 1)
    first = keys[index]
    if index == len(keys) - 1:
        return _rotation(first) if rotation else Vector(first[1:])
    second = keys[index + 1]
    factor = (seconds - first[0]) / (second[0] - first[0])
    if rotation:
        return _rotation(first).slerp(_rotation(second), factor).normalized()
    return Vector(first[1:]).lerp(Vector(second[1:]), factor)


def _order(parents):
    ordered, visiting, done = [], set(), set()

    def visit(name):
        if name in done:
            return
        if name in visiting:
            raise PreviewError('动画骨架存在父级循环')
        visiting.add(name)
        parent = parents[name]
        if parent is not None:
            visit(parent)
        visiting.remove(name)
        done.add(name)
        ordered.append(name)

    for name in parents:
        visit(name)
    return ordered


class Sampler:
    def __init__(self, owner, key, *, data=None, correct_gait=False):
        data = library() if data is None else validate_data(data)
        if key not in data['clips']:
            raise PreviewError('请选择内置潜兵动画')
        self.clip = data['clips'][key]
        self.label = self.clip['label']
        self.duration = self.clip['duration']
        self.parents = {bone['name']: bone['parent'] for bone in data['bones']}
        self.order = _order(self.parents)
        self.locals = {bone['name']: _matrix(bone['rest']) for bone in data['bones']}
        self.rest = {}
        for name in self.order:
            parent = self.parents[name]
            self.rest[name] = self.rest[parent] @ self.locals[name] if parent else self.locals[name]
        self.times = {name: {channel: [keyframe[0] for keyframe in keys] for channel, keys in track.items()}
                      for name, track in self.clip['tracks'].items()}
        self.target_parents = {bone.name: bone.parent.name if bone.parent else None for bone in owner.data.bones}
        self.target_order = _order(self.target_parents)
        self.target_rest = {bone.name: bone.matrix_local.copy() for bone in owner.data.bones}
        self.signature = self.rest_signature(owner)
        self.mapped = set(self.target_rest) & set(self.rest)
        if not (self.mapped - {'StingrayEntityRoot', 'root'}):
            raise PreviewError('当前骨架没有可匹配的潜兵骨名，请使用 Batch 潜兵工作骨架制作')
        self.mapping = {}
        # Locomotion translation follows character proportions; rotations use
        # rest-space conjugation so different rolls and local axes remain valid.
        height_scale = 1.
        for first, second in (('boss', 'head'), ('boss', 'l_foot'), ('boss', 'r_foot')):
            if first not in self.mapped or second not in self.mapped:
                continue
            source_length = (self.rest[second].translation - self.rest[first].translation).length
            target_length = (self.target_rest[second].translation - self.target_rest[first].translation).length
            if source_length > 1.e-6 and target_length > 1.e-6:
                height_scale = target_length / source_length
                break
        for name in self.target_order:
            parent = self.target_parents[name]
            parent_rest = self.target_rest[parent] if parent else Matrix.Identity(4)
            local = parent_rest.inverted() @ self.target_rest[name]
            if name not in self.mapped:
                self.mapping[name] = (local, None)
                continue
            ancestor = parent
            while ancestor is not None and ancestor not in self.mapped:
                ancestor = self.target_parents[ancestor]
            source_parent = self.rest[ancestor] if ancestor else Matrix.Identity(4)
            relative = source_parent.inverted() @ self.rest[name]
            self.mapping[name] = (local, (ancestor, source_parent.to_quaternion(), relative,
                                         parent_rest.to_quaternion().inverted(), height_scale))
        self.origin = self.source_pose(0.)
        self.gait = preview_gait.Correction(self.rest, self.target_rest, self.target_parents,
                                            self.target_order) if correct_gait else None

    @staticmethod
    def rest_signature(owner):
        return tuple((bone.name, bone.parent.name if bone.parent else None,
                      tuple(value for row in bone.matrix_local for value in row)) for bone in owner.data.bones)

    def source_pose(self, seconds):
        pose = {}
        for name in self.order:
            rest = self.locals[name]
            track = self.clip['tracks'].get(name)
            if track is None:
                local = rest.copy()
            else:
                times = self.times[name]
                position = _channel(track['position'], times['position'], seconds)
                rotation = _channel(track['rotation'], times['rotation'], seconds, True)
                local = Matrix.LocRotScale(position, rotation, None)
                if self.clip['additive']:
                    local = rest @ local
            parent = self.parents[name]
            pose[name] = pose[parent] @ local if parent else local
        return pose

    def sample(self, seconds):
        source = self.source_pose(seconds)
        # Keep the demonstration beside the authoring rig while retaining the
        # character's bob and articulation. Root yaw is still animated.
        root_name = 'StingrayEntityRoot' if 'StingrayEntityRoot' in source else self.order[0]
        drift = source[root_name].translation - self.origin[root_name].translation
        drift.z = 0.
        for matrix in source.values():
            matrix.translation -= drift
        result = {}
        for name in self.target_order:
            parent = self.target_parents[name]
            parent_pose = result[parent] if parent else Matrix.Identity(4)
            local, mapped = self.mapping[name]
            if mapped is None:
                result[name] = parent_pose @ local
                continue
            ancestor, source_parent_rotation, source_relative_rest, target_parent_inverse, scale = mapped
            relative_pose = source[ancestor].inverted() @ source[name] if ancestor else source[name]
            delta = relative_pose.to_quaternion() @ source_relative_rest.to_quaternion().inverted()
            world_delta = source_parent_rotation @ delta @ source_parent_rotation.inverted()
            rotation = target_parent_inverse @ world_delta @ self.target_rest[name].to_quaternion()
            position = local.translation.copy()
            # Keep target limbs and inserted helper chains at their authored
            # lengths. Root/pelvis translation supplies locomotion bob only.
            if parent is None or name == 'boss':
                position += target_parent_inverse @ (source_parent_rotation @ (
                    relative_pose.translation - source_relative_rest.translation)) * scale
            result[name] = parent_pose @ Matrix.LocRotScale(position, rotation.normalized(), None)
        return self.gait.apply(result, source) if self.gait else result
