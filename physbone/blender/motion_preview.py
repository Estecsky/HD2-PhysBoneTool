"""Side-by-side skinned motion preview using the asset's game solver.

Only session-owned copies are posed. The source rest rig, mesh, weights,
constraints and animation are never modified; save/load/undo/unregister stop
the session and remove its temporary objects before Blender serializes them.
"""
from array import array
import copy
import json
import math
import time
import uuid

import bpy
from bpy.app.handlers import persistent
from bpy.props import BoolProperty, StringProperty
from bpy.types import Operator
from mathutils import Matrix, Vector

from ..core.native_preview import open_motion_preview, PreviewError
from . import adapter_v1, builtin_animation, ownership, pose_drivers, sdk_animation

if globals().get('_REGISTERED'):
    unregister()

TAG = "HD2PB_TransientMotionPreview"
_SESSION = None
_REGISTERED = False
_MESSAGE = ""
_CLEANUP_PENDING = False


def _packed(matrix, scale=1.0):
    if scale == 1.:
        return matrix[0][:] + matrix[1][:] + matrix[2][:]
    return tuple(float(matrix[r][c]) * (scale if c == 3 else 1.) for r in range(3) for c in range(4))


def _unpacked(values, scale=1.0):
    if scale == 1.:
        return Matrix((values[:4], values[4:8], values[8:], (0., 0., 0., 1.)))
    return Matrix(tuple(tuple(values[r * 4 + c] / (scale if c == 3 else 1.)
                              for c in range(4)) for r in range(3)) + ((0., 0., 0., 1.),))


def _object_scale(owner):
    basis = owner.matrix_world.to_3x3()
    sizes = [col.length for col in basis.col]
    scale = sum(sizes) / 3
    if (not math.isfinite(scale) or scale < 1.e-8 or basis.determinant() <= 0 or
        max(sizes) - min(sizes) > scale * 1.e-4 or
        any(abs(basis.col[i].dot(basis.col[j])) > scale * scale * 1.e-4
            for i in range(3) for j in range(i))):
        raise PreviewError("预览骨架包含镜像、剪切或非均匀缩放；请先在保存副本上规范化")
    return scale


def _document(owner, *, use_pose_drivers):
    scale = _object_scale(owner)
    pose_document = None
    if use_pose_drivers and any(rule.enabled for rule in owner.data.hd2pb_project.pose_drivers):
        pose_document = adapter_v1.clothing_pose_document(owner)
    if pose_document:
        drivers = owner.data.hd2pb_project.pose_drivers
        manual = {rule.target_bone: rule for rule in drivers if rule.enabled and rule.use_manual_input}
        if manual:
            rest = {bone.name: bone.matrix_local for bone in owner.data.bones}
            for row in pose_document["rules"]:
                rule = manual.get(row["target"])
                if rule is None:
                    continue
                # Preview sliders override the inputs of this temporary program only.
                _, _, output = pose_drivers.rule_response(owner, rule, rest)
                row["combination"] = "SINGLE"
                row.pop("secondary", None)
                for i, axis in enumerate(row["axes"]):
                    value = list(output) if i == 0 else [0., 0., 0.]
                    axis["points"] = [[-180., value], [180., value]]
                    if "interpolation" in axis:
                        axis["interpolation"] = "LINEAR"
                    axis.pop("tangents", None)
    document = adapter_v1.preview_document_from_object(owner, pose_document)
    # Uniform object scale is baked in the temporary physical geometry only.
    # The display copy retains source scale; output translations are unscaled.
    if abs(scale - 1.) > 1.e-7:
        document = copy.deepcopy(document)
        for bone in document['bones']:
            bone['rest_head'] = [v * scale for v in bone['rest_head']]
        for chain in document['chains']:
            for joint in chain['joints']:
                joint['radius'] *= scale
        for collider in document['colliders']:
            collider['a'] = [v * scale for v in collider['a']]
            if collider['kind'] != 'PLANE':
                collider['b'] = [v * scale for v in collider['b']]
            collider['radius'] *= scale
        for link in document['chain_links']:
            link['max_correction'] *= scale
            for collision in link['collisions']:
                collision['radius'] *= scale
    return document, scale


def _signature(owner):
    return tuple((b.name, b.parent.name if b.parent else '') for b in owner.data.bones)


def _preview_inputs(owner):
    """Snapshot stored inputs without revalidating or serializing the entire program."""
    project = ownership.ensure_authoring_owner(owner)
    # Read the registered PropertyGroup, not the armature's custom-property
    # mirror. Blender 5 can retain a stale copy of the latter on file import.
    fields = ('profiles', 'chains', 'colliders', 'chain_links', 'pose_drivers')
    records = tuple([row.to_dict() for row in project.get(field, ())] for field in fields)
    bones = owner.data.bones
    rest = array('f', [0.]) * (16 * len(bones))
    bones.foreach_get('matrix_local', rest)
    flags = tuple((bone.use_inherit_rotation, bone.inherit_scale, bone.get(pose_drivers.MARKER),
                   bone.get('HD2BT_WorkRigSourceBone')) for bone in bones)
    # Replays can also read Text blocks and scene selection.
    facing = adapter_v1._embedded_preview_facing(owner)
    return project.fixed_dt, _object_scale(owner), records, rest.tobytes(), flags, facing


class Session:
    def __init__(self, owner, *, test_motion=False, cache_root=None,
                 target_only=False, use_pose_drivers=False, builtin_clip='', animation_data=None):
        self.owner = owner
        self.target_only = target_only
        self.use_pose_drivers = use_pose_drivers or target_only
        self.telemetry = {}
        self.test_motion = test_motion
        self.builtin = builtin_animation.Sampler(
            owner, builtin_clip, data=animation_data,
            correct_gait=owner.data.hd2pb_project.motion_preview_gait) if builtin_clip else None
        self.cache_root = cache_root
        self.tag = str(uuid.uuid4())
        self.objects = []
        self.mesh_sources = []
        self.armature_data = None
        self.collection = None
        self.view_layer = bpy.context.view_layer
        self.native = None
        self.elapsed = 0.
        self.animation_elapsed = 0.
        self.animation_pose = None
        self.animation_root = None
        self.paused = False
        self.last_frame = None
        self.last_wall = time.monotonic()
        self.last_config_check = -1.
        self.signature = _signature(owner)
        if self.use_pose_drivers:
            pose_drivers.validate(owner)
        self.driver_digest = pose_drivers.configuration(owner) if self.use_pose_drivers else ''
        self.drivers_pending = False
        document = None
        self.scale = _object_scale(owner)
        if not target_only:
            document, self.scale = _document(owner, use_pose_drivers=self.use_pose_drivers)
        self.digest = json.dumps(document, sort_keys=True, allow_nan=False)
        self.preview_inputs = None if target_only else _preview_inputs(owner)
        self.controller_lookups = {}
        self.checked_chain_pair = None
        self.wake_timer = None
        try:
            if not target_only:
                self.native = open_motion_preview(document, cache_root=cache_root)
            self.collection = bpy.data.collections.new("HD2 物理动作预览（临时，不导出）")
            self.collection[TAG] = self.tag
            bpy.context.scene.collection.children.link(self.collection)
            self.display = owner.copy()
            self.display[TAG] = self.tag
            self.objects.append(self.display)
            self.display.data = owner.data.copy()
            self.armature_data = self.display.data
            self.armature_data[TAG] = self.tag
            self.collection.objects.link(self.display)
            self.display.animation_data_clear()
            for constraint in tuple(self.display.constraints): self.display.constraints.remove(constraint)
            self.display.parent = None
            self.display.name = owner.name + (" · 衣物目标预览" if target_only else " · 同求解器预览")
            project = self.display.data.hd2pb_project
            for field in ('profiles', 'chains', 'colliders', 'chain_links', 'pose_drivers'): getattr(project, field).clear()
            project.project_uuid = ''
            project.schema_version = 0
            project.authoring_object = None
            for bone in self.display.pose.bones:
                for constraint in tuple(bone.constraints): bone.constraints.remove(constraint)
            for obj in tuple(bpy.context.scene.objects):
                if obj.type != 'MESH' or obj.get(TAG) or not obj.visible_get(view_layer=bpy.context.view_layer) or not any(
                    modifier.type == 'ARMATURE' and modifier.object == owner for modifier in obj.modifiers):
                    continue
                duplicate = obj.copy()
                duplicate[TAG] = self.tag
                self.objects.append(duplicate)
                self.collection.objects.link(duplicate)
                self.mesh_sources.append((duplicate, obj))
                duplicate.animation_data_clear()
                duplicate.parent = None
                for constraint in tuple(duplicate.constraints): duplicate.constraints.remove(constraint)
                duplicate.matrix_world = obj.matrix_world.copy()
                for modifier in duplicate.modifiers:
                    if modifier.type == 'ARMATURE' and modifier.object == owner: modifier.object = self.display
            for obj in self.objects:
                obj[TAG] = self.tag
                obj.hide_render = True
                obj.hide_select = True
                obj.hide_set(False)
            self._update_armature_visibility()
            # Respect the author's visible mesh selection (in particular hidden
            # stock reference armour). Do not reveal unrelated hidden meshes.
            points = [source.matrix_world @ Vector(corner)
                      for _, source in self.mesh_sources for corner in source.bound_box]
            width = max(p.x for p in points) - min(p.x for p in points) if points else 1.
            self.offset = Vector((max(.5, width * 1.2), 0, 0))
        except BaseException:
            self.close()
            raise

    def _update_armature_visibility(self):
        # Hide only the session-owned rig's drawing, not its dependency-graph
        # evaluation: copied mesh Armature modifiers still need this object.
        # Keep temporary objects unselectable even when the rig is displayed.
        hidden = not getattr(self.owner.data.hd2pb_project, 'motion_preview_show_armature', False)
        if self.display.hide_get(view_layer=self.view_layer) != hidden:
            self.display.hide_set(hidden, view_layer=self.view_layer)

    def set_window_updates(self, enabled):
        # The app timer still owns all stepping. Give an idle Blender window
        # a wakeup while playing so it need not wait for the next mouse event.
        if bpy.app.background:
            return
        wm = bpy.context.window_manager
        if enabled and self.wake_timer is None and bpy.context.window:
            self.wake_timer = wm.event_timer_add(1 / 60, window=bpy.context.window)
        elif not enabled and self.wake_timer is not None:
            timer, self.wake_timer = self.wake_timer, None
            try:
                wm.event_timer_remove(timer)
            except (ReferenceError, RuntimeError):
                # Closing the playback window may have removed its timer.
                pass

    def set_paused(self, paused):
        self.paused = paused
        # Waiting while paused must not become simulation time on resume.
        self.last_wall = time.monotonic()

    def step(self, seconds=None):
        owner = self.owner
        if owner.name not in bpy.data.objects or bpy.data.objects[owner.name] != owner:
            raise PreviewError("源骨架已删除")
        if _signature(owner) != self.signature:
            raise PreviewError("骨架结构已更改，请重新开始动作预览")
        self._update_armature_visibility()
        now = time.monotonic()
        if self.paused and not owner.data.hd2pb_project.motion_preview_pause_pose_only:
            self.last_wall = now
            return
        if owner.mode == 'EDIT':
            self.last_wall = now
            return
        previous_elapsed = self.elapsed
        if seconds is None:
            # The game receives the full frame delta. Its own fixed-step and
            # long-gap reset thresholds must also see a slow Blender frame.
            self.elapsed += max(0., now - self.last_wall)
        else:
            if seconds < self.elapsed and self.native: self.native.reset()
            self.elapsed = seconds
        if not self.paused:
            self.animation_elapsed = max(0., self.animation_elapsed + self.elapsed - previous_elapsed)
        self.last_wall = now
        if self.elapsed - self.last_config_check >= .2 or seconds is not None:
            inputs = None if self.target_only else _preview_inputs(owner)
            changed = inputs != self.preview_inputs
            if not changed and not self.target_only and self.use_pose_drivers:
                if any(rule.enabled for rule in owner.data.hd2pb_project.pose_drivers):
                    adapter_v1.validate_pose_basis(owner)
            if self.builtin and (self.target_only or changed):
                if self.builtin.rest_signature(owner) != self.builtin.signature:
                    raise PreviewError('预览期间 Rest 骨架已更改，请重新开始动画预览')
            if self.target_only:
                self.scale = _object_scale(owner)
            elif changed:
                document, scale = _document(owner, use_pose_drivers=self.use_pose_drivers)
                digest = json.dumps(document, sort_keys=True, allow_nan=False)
                if digest != self.digest:
                    replacement = open_motion_preview(document, cache_root=self.cache_root)
                    self.native.close()
                    self.native, self.digest, self.scale = replacement, digest, scale
                    self.animation_pose = None
            if self.use_pose_drivers and (self.target_only or changed):
                self.drivers_pending = True
            if self.drivers_pending and not self.paused:
                driver_digest = pose_drivers.configuration(owner)
                if driver_digest != self.driver_digest:
                    if self.native: self.native.reset()
                    self.driver_digest = driver_digest
                self.drivers_pending = False
            self.preview_inputs = inputs
            self.last_config_check = self.elapsed
        if not self.paused or self.animation_pose is None:
            frame = bpy.context.scene.frame_current_final
            if not self.builtin and self.last_frame is not None and (frame < self.last_frame or frame - self.last_frame > 2):
                if self.native: self.native.reset()
            self.last_frame = frame
            if self.builtin:
                # Animation loops independently of the continuous physics clock.
                original = self.builtin.sample(self.animation_elapsed % self.builtin.duration)
            else:
                evaluated = owner.evaluated_get(bpy.context.evaluated_depsgraph_get())
                original = {bone.name: bone.matrix.copy() for bone in evaluated.pose.bones}
            if self.use_pose_drivers and not (self.native and self.native.definition['rules']):
                original, self.telemetry = pose_drivers.evaluate(owner, original)
            root = owner.matrix_world.to_quaternion().to_matrix().to_4x4()
            root.translation = owner.matrix_world.translation
            if self.test_motion:
                root = root @ Matrix.Rotation(.12 * math.sin(self.animation_elapsed * 2), 4, 'Z')
                root.translation += Vector((.12 * math.sin(self.animation_elapsed * 2.4), 0,
                                            .025 * math.sin(self.animation_elapsed * 4.8)))
            # Keep the last pre-physics target, including pose drivers and root
            # motion. Feeding back the simulated display would move the anchors.
            self.animation_pose = original
            self.animation_root = root
        else:
            original = self.animation_pose
            root = self.animation_root
        physical, status = {}, 0
        if self.native:
            # The game owns both V1 and V2 rule application and physics.
            names = self.native.names
            if self.scale == 1.:
                matrices, status = self.native.step(root, [original[name] for name in names],
                                                    self.elapsed, matrices=True)
                physical = dict(zip(names, matrices))
            else:
                matrices, status = self.native.step(_packed(root),
                    [_packed(original[name], self.scale) for name in names], self.elapsed)
                physical = {name: _unpacked(row, self.scale) for name, row in zip(names, matrices)}
            if self.use_pose_drivers and self.native.definition['rules']:
                observed = {**original, **physical} if self.native.definition.get('poseVersion') == 2 else original
                self.telemetry = {rule.target_bone: pose_drivers.rule_response(owner, rule, observed)
                                  for rule in owner.data.hd2pb_project.pose_drivers if rule.enabled}
        desired = {}
        display_bones = self.display.pose.bones
        for bone in owner.data.bones:
            name = bone.name
            parent = bone.parent
            target = physical.get(name)
            if parent:
                parent_name = parent.name
                parent_pose = desired[parent_name]
                if target is None:
                    target = parent_pose @ original[parent_name].inverted() @ original[name]
                basis = bone.convert_local_to_pose(target, bone.matrix_local, parent_matrix=parent_pose,
                                                   parent_matrix_local=parent.matrix_local, invert=True)
            else:
                if target is None:
                    target = original[name]
                basis = bone.convert_local_to_pose(target, bone.matrix_local, invert=True)
            desired[name] = target
            display_bones[name].matrix_basis = basis
        display_root = root.copy()
        display_root.translation += self.offset
        self.display.matrix_world = display_root @ Matrix.Scale(self.scale, 4)
        visual_delta = self.display.matrix_world @ owner.matrix_world.inverted()
        for duplicate, source in self.mesh_sources:
            duplicate.matrix_world = visual_delta @ source.matrix_world
        return status

    def close(self):
        self.set_window_updates(False)
        self.animation_pose = self.animation_root = None
        if self.native:
            self.native.close()
            self.native = None
        for obj in reversed(self.objects):
            try:
                if obj.name in bpy.data.objects and obj.get(TAG) == self.tag:
                    bpy.data.objects.remove(obj, do_unlink=True)
            except ReferenceError:
                pass
        self.objects.clear()
        try:
            if self.armature_data and self.armature_data.users == 0:
                bpy.data.armatures.remove(self.armature_data)
        except ReferenceError:
            pass  # The user may have removed the transient datablock first.
        self.armature_data = None
        try:
            if self.collection and self.collection.name in bpy.data.collections:
                bpy.data.collections.remove(self.collection)
        except ReferenceError:
            pass
        self.collection = None


def active(): return _SESSION is not None
def message(): return _MESSAGE


def driver_telemetry(owner, name):
    return _SESSION.telemetry.get(name) if _SESSION and _SESSION.owner == owner else None


def stop():
    global _SESSION, _MESSAGE
    session, _SESSION = _SESSION, None
    if session:
        try:
            session.close()
        finally:
            # No stale wrappers may survive a failed pre-Undo cleanup.
            session.owner = session.display = session.view_layer = None
            session.mesh_sources.clear()
            session.objects.clear()
            session.armature_data = session.collection = None
    _MESSAGE = ''


def _cleanup_orphans():
    """Remove only tagged, inactive preview copies restored by Undo/load.

    Resolve current IDs afresh; never keep RNA wrappers across data changes.
    Shared mesh data and untagged objects/collections are not ours to delete.
    """
    global _CLEANUP_PENDING
    active_tag = _SESSION.tag if _SESSION else None
    for obj in tuple(bpy.data.objects):
        tag = obj.get(TAG)
        if not tag or tag == active_tag:
            continue
        bpy.data.objects.remove(obj, do_unlink=True)
    for data in tuple(bpy.data.armatures):
        if data.users == 0 and data.get(TAG) and data.get(TAG) != active_tag:
            bpy.data.armatures.remove(data)
    for collection in tuple(bpy.data.collections):
        if (collection.get(TAG) and collection.get(TAG) != active_tag
                and not collection.objects and not collection.children):
            bpy.data.collections.remove(collection)
    _CLEANUP_PENDING = False


def _ensure_timer():
    if _REGISTERED and not bpy.app.timers.is_registered(_timer):
        bpy.app.timers.register(_timer, first_interval=.1, persistent=True)


def _timer():
    global _MESSAGE
    if not _REGISTERED: return None
    if _CLEANUP_PENDING:
        _cleanup_orphans()
    if _SESSION:
        try:
            _SESSION.controller_lookups.clear()
            _SESSION.checked_chain_pair = None
            _SESSION.set_window_updates(
                not _SESSION.paused or _SESSION.owner.data.hd2pb_project.motion_preview_pause_pose_only)
            _SESSION.step()
            if _SESSION.paused:
                if _SESSION.owner.data.hd2pb_project.motion_preview_pause_pose_only:
                    _MESSAGE = '姿态已暂停：物理模拟继续运行' if _SESSION.native else '姿态已暂停（无物理）'
                else:
                    _MESSAGE = '已暂停：保留当前姿态与物理状态'
            else:
                _MESSAGE = (
                    "运行中：仅看衣物目标（无物理）" if _SESSION.target_only else
                    ("运行中：衣物目标 + 现有物理（仅预览）" if _SESSION.use_pose_drivers else
                     "运行中：参数修改自动重载；源工程未改动"))
            if _SESSION.builtin:
                _MESSAGE += ' · ' + _SESSION.builtin.label
            for screen in bpy.data.screens:
                for area in screen.areas:
                    if area.type == 'VIEW_3D': area.tag_redraw()
        except Exception as exc:
            stop()
            _MESSAGE = str(exc)
    return 1 / 60


@persistent
def _before_data_change(*_args):
    global _CLEANUP_PENDING
    _CLEANUP_PENDING = False
    stop()


@persistent
def _after_data_change(*_args):
    global _CLEANUP_PENDING
    # Do not remove restored IDs while Blender is decoding the Undo snapshot.
    _CLEANUP_PENDING = True
    _ensure_timer()


@persistent
def _before_save(*_args):
    stop()
    # A save can precede the deferred cleanup after Undo/load.
    _cleanup_orphans()


_HANDLERS = (
    ('load_pre', _before_data_change), ('undo_pre', _before_data_change),
    ('redo_pre', _before_data_change), ('save_pre', _before_save),
    ('load_post', _after_data_change), ('undo_post', _after_data_change),
    ('redo_post', _after_data_change),
)


def owned_state_present(): return bool(_REGISTERED or _SESSION)


def register():
    global _REGISTERED, _CLEANUP_PENDING
    if _REGISTERED: return
    for name, callback in _HANDLERS:
        handlers = getattr(bpy.app.handlers, name)
        if callback not in handlers: handlers.append(callback)
    _REGISTERED = True
    _CLEANUP_PENDING = True
    _ensure_timer()


def unregister():
    global _REGISTERED, _CLEANUP_PENDING
    stop()
    if bpy.app.timers.is_registered(_timer): bpy.app.timers.unregister(_timer)
    for name, callback in _HANDLERS:
        handlers = getattr(bpy.app.handlers, name)
        if callback in handlers: handlers.remove(callback)
    # RestrictData during failed registration may not expose current IDs.
    if hasattr(bpy.data, 'objects'):
        _cleanup_orphans()
    _CLEANUP_PENDING = False
    _REGISTERED = False


def _start_session(owner, **options):
    global _SESSION, _MESSAGE
    ownership.ensure_authoring_owner(owner)
    stop()
    _cleanup_orphans()
    _ensure_timer()
    try:
        _SESSION = Session(owner, **options)
        _SESSION.step(0.)
        _MESSAGE = '已开始衣物姿态预览（临时副本不导出）' if (
            _SESSION.use_pose_drivers or _SESSION.target_only) else '已开始同求解器动作预览'
        if _SESSION.builtin:
            _MESSAGE = '已开始：' + _SESSION.builtin.label + '（按独立骨架适配）'
    except BaseException:
        stop()
        raise


class HD2PB_OT_motion_preview_start(Operator):
    bl_idname = 'hd2pb.motion_preview_start'
    bl_label = '开始同求解器动作预览'
    bl_description = '生成临时并排预览副本；修改参数自动重载，不修改源骨架、网格或权重'
    test_motion: BoolProperty(name='内置转身/起停驱动', default=False)
    target_only: BoolProperty(default=False, options={'HIDDEN', 'SKIP_SAVE'})
    use_pose_drivers: BoolProperty(default=False, options={'HIDDEN', 'SKIP_SAVE'})
    builtin_clip: StringProperty(default='', options={'HIDDEN', 'SKIP_SAVE'})

    def execute(self, context):
        global _SESSION, _MESSAGE
        try:
            owner = ownership.project_owner(context)
            if owner is None: raise PreviewError('请选择物理骨项目')
            _start_session(owner, test_motion=self.test_motion, target_only=self.target_only,
                           use_pose_drivers=self.use_pose_drivers, builtin_clip=self.builtin_clip)
            return {'FINISHED'}
        except Exception as exc:
            stop()
            _MESSAGE = str(exc)
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}


class HD2PB_OT_motion_preview_toggle_pause(Operator):
    bl_idname = 'hd2pb.motion_preview_toggle_pause'
    bl_label = '暂停 / 恢复预览'
    bl_description = '暂停或继续当前预览；开启“仅暂停姿态”时物理继续模拟'

    @classmethod
    def poll(cls, _context):
        return active()

    def execute(self, _context):
        global _MESSAGE
        _SESSION.set_paused(not _SESSION.paused)
        _MESSAGE = '已暂停播放' if _SESSION.paused else '已恢复播放'
        return {'FINISHED'}


class HD2PB_OT_motion_preview_stop(Operator):
    bl_idname = 'hd2pb.motion_preview_stop'
    bl_label = '结束并清理动作预览'
    bl_description = '结束当前预览并清理临时副本'

    def execute(self, _context):
        stop()
        return {'FINISHED'}


class HD2PB_OT_motion_preview_import_sdk(Operator):
    bl_idname = 'hd2pb.motion_preview_import_sdk'
    bl_label = '从 SDK 导入动画'
    bl_description = '输入原版潜兵动画 ID，从已启用的 SDK 读取并适配当前骨架，在临时副本上预览'
    animation_id: StringProperty(name='动画 ID', description='输入 SDK 中的十进制动画资源 ID')
    with_physics: BoolProperty(name='同时预览物理模拟', default=True)
    owner_name: StringProperty(options={'HIDDEN', 'SKIP_SAVE'})
    project_uuid: StringProperty(options={'HIDDEN', 'SKIP_SAVE'})

    @classmethod
    def poll(cls, context):
        return ownership.project_owner(context, for_ui=True) is not None

    def invoke(self, context, _event):
        owner = ownership.project_owner(context)
        self.owner_name = owner.name
        self.project_uuid = owner.data.hd2pb_project.project_uuid
        self.with_physics = bool(owner.data.hd2pb_project.chains)
        return context.window_manager.invoke_props_dialog(self, width=440)

    def draw(self, _context):
        self.layout.prop(self, 'animation_id')
        self.layout.prop(self, 'with_physics')
        self.layout.label(text='需启用 AQSDK 并设置游戏 data 目录', icon='INFO')
        self.layout.label(text='按当前独立骨架适配，循环预览')

    def execute(self, context):
        global _MESSAGE
        try:
            owner = bpy.data.objects.get(self.owner_name) if self.owner_name else ownership.project_owner(context)
            if owner is None:
                raise PreviewError('请选择物理骨项目')
            ownership.ensure_authoring_owner(owner)
            project = owner.data.hd2pb_project
            if self.project_uuid and project.project_uuid != self.project_uuid:
                raise PreviewError('物理项目已改变，请重新打开动画导入窗口')
            if self.with_physics and not project.chains:
                raise PreviewError('当前项目没有物理骨链，请取消“同时预览物理模拟”')
            data = sdk_animation.load_clip(context, self.animation_id)
            # Complete input validation before replacing a running preview.
            builtin_animation.Sampler(owner, 'SDK', data=data)
            _start_session(owner, builtin_clip='SDK', animation_data=data,
                           target_only=not self.with_physics, use_pose_drivers=True)
            return {'FINISHED'}
        except Exception as exc:
            _MESSAGE = str(exc)
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}


CLASSES = (HD2PB_OT_motion_preview_start, HD2PB_OT_motion_preview_toggle_pause,
           HD2PB_OT_motion_preview_stop, HD2PB_OT_motion_preview_import_sdk)


def draw_playback_controls(layout):
    if not active():
        return
    layout.prop(_SESSION.owner.data.hd2pb_project, 'motion_preview_pause_pose_only')
    row = layout.row(align=True)
    row.operator('hd2pb.motion_preview_toggle_pause',
                 text='恢复播放' if _SESSION.paused else '暂停',
                 icon='PLAY' if _SESSION.paused else 'PAUSE')
    row.operator('hd2pb.motion_preview_stop', text='结束预览', icon='X')


def draw_builtin_controls(layout, project):
    controls = layout.column()
    controls.enabled = not active()
    controls.prop(project, 'motion_preview_clip')
    controls.prop(project, 'motion_preview_gait')
    row = controls.row(align=True)
    op = row.operator('hd2pb.motion_preview_start', text='预览动画', icon='PLAY')
    op.builtin_clip, op.target_only, op.use_pose_drivers = project.motion_preview_clip, True, True
    physics = row.column(align=True)
    physics.enabled = bool(project.chains)
    op = physics.operator('hd2pb.motion_preview_start', text='动画 + 物理', icon='PHYSICS')
    op.builtin_clip, op.use_pose_drivers = project.motion_preview_clip, True
    controls.operator('hd2pb.motion_preview_import_sdk', text='从 SDK 导入动画…', icon='IMPORT')
    layout.label(text='按骨名与 Rest 适配；自定义骨随父级，循环原地播放')
