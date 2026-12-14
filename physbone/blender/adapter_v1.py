from __future__ import annotations

import json
import math

from .. import Gate
from ..core import format_v1
from . import angle_limits, ownership, properties


def _raise_issues(issues):
    if not issues:
        return
    suffix = f"（另有 {len(issues) - 1} 项问题）" if len(issues) > 1 else ""
    raise ownership.HD2PBError(issues[0] + suffix)


def _bone_rest_local(bone):
    matrix = bone.matrix_local
    if bone.parent is not None:
        matrix = bone.parent.matrix_local.inverted() @ matrix
    return [
        float(matrix[row][column])
        for row in range(3)
        for column in range(4)
    ]


def dynamic_endpoint_offset(start, end, point):
    """Convert the canonical endpoint to an offset relative to its own joint head."""
    from mathutils import Vector
    # Use the same origin as the authoring tool: exact head-to-head capsules
    # stay centred, and a real edited displacement still goes through both bases.
    delta = Vector(point) - (start.inverted_safe() @ end.translation)
    return end.to_3x3().inverted() @ (start.to_3x3() @ delta)


def _collider_document(owner, collider):
    # Existing .blend canonical A/B stay in A's Rest-local coordinates. The
    # wire B is re-expressed in B's own Rest-local frame ONLY for dual capsules,
    # so old projects gain real endpoint following without moving their Rest.
    endpoint_b = list(collider.b)
    bone_b = str(collider.bone_name_b or "")
    if bone_b:
        from mathutils import Vector
        start = owner.data.bones[collider.bone_name].matrix_local
        end = owner.data.bones[bone_b].matrix_local
        if collider.attachment_mode == "DYNAMIC":
            endpoint_b = list(dynamic_endpoint_offset(start, end, collider.b))
        else:
            endpoint_b = list(end.inverted() @ start @ Vector(collider.b))
    result = {
        "name": collider.display_name, "kind": collider.kind, "bone": collider.bone_name,
        "group_mask": int(collider.group_mask), "collision_mask": int(collider.collision_mask),
        "dynamic": collider.attachment_mode == "DYNAMIC", "inside": bool(collider.inside),
        "a": list(collider.a), "b": endpoint_b, "radius": float(collider.radius),
    }
    if bone_b:
        result["bone_b"] = bone_b
    return result


def authoring_document_from_object(owner, *, require_chains=True):
    """仅供制作检查的内存临时索引文档，不作为游戏目标导出。"""

    ownership.ensure_authoring_owner(owner)
    _raise_issues(ownership.canonical_issues(owner, require_chains=require_chains))
    project = owner.data.hd2pb_project

    dynamic_capsules = properties.has_dynamic_capsule(project)
    required = {node.bone_name for chain in project.chains for node in chain.nodes}
    required.update(name for collider in project.colliders
                    for name in (collider.bone_name, collider.bone_name_b) if name)
    mapped = [bone for bone in owner.data.bones if bone.name in required]
    slots = {bone.name: index for index, bone in enumerate(mapped)}
    mapped_names = {bone.name for bone in mapped}
    bones = []
    for bone in mapped:
        parent_slot = (
            slots[bone.parent.name]
            if bone.parent is not None and bone.parent.name in mapped_names
            else -1
        )
        bones.append(
            {
                "name": bone.name,
                "palette_slot": slots[bone.name],
                "parent_slot": parent_slot,
                "rest_head": [float(value) for value in bone.matrix_local.translation],
                "rest_basis": [
                    float(bone.matrix_local[row][column])
                    for row in range(3)
                    for column in range(3)
                ],
            }
        )

    profiles = {profile.uuid: profile for profile in project.profiles}
    chains = []
    for chain in project.chains:
        profile = profiles[chain.spring_profile_uuid]
        chains.append(
            {
                "name": chain.display_name,
                "stiffness": float(profile.stiffness),
                "damping": float(profile.damping),
                "gravity": [float(value) for value in profile.gravity],
                "wind": [float(value) for value in profile.wind],
                "group_mask": int(chain.group_mask),
                "collision_mask": int(chain.collision_mask),
                **({"patch_segments": list(properties.patch_segments(chain))} if chain.patch_segments_enabled else {}),
                "root_swing": bool(chain.root_swing),
                "local_bend": bool(chain.local_bend),
                **({"dynamic_follow": chain.dynamic_follow} if dynamic_capsules and chain.dynamic_follow else {}),
                **({"tail_recovery": True} if dynamic_capsules and chain.tail_recovery else {}),
                "joints": [
                    {
                        "bone": node.bone_name,
                        "override_collision_filter": bool(node.override_collision_filter),
                        "group_mask": int(node.group_mask),
                        "collision_mask": int(node.collision_mask),
                        "radius": float(node.radius),
                        "limit_kind": node.limit_kind,
                        "limit_angle": float(node.limit_angle),
                        "limit_angle2": float(node.limit_angle2),
                        "limit_axis": [float(value) for value in node.limit_axis],
                        "stiffness_scale": float(node.stiffness_scale),
                        "damping_scale": float(node.damping_scale),
                        **angle_limits.reference_fields(owner, chain, node_index),
                    }
                    for node_index, node in enumerate(chain.nodes)
                ],
            }
        )

    colliders = [_collider_document(owner, collider) for collider in project.colliders]
    chain_names = {chain.uuid: chain.display_name for chain in project.chains}
    chain_links = [
        {
            "name": link.display_name,
            "chain_a": chain_names[link.chain_a_uuid],
            "chain_b": chain_names[link.chain_b_uuid],
            "coupling": float(link.coupling),
            "flags": 1 if link.strip_constraint else 0,
            "max_correction": float(link.max_correction),
            "collisions": [
                {
                    "local_joint_index": int(collision.local_joint_index),
                    "radius": float(collision.radius),
                    "group_mask": int(collision.group_mask),
                    "collision_mask": int(collision.collision_mask),
                }
                for collision in link.collisions
            ],
        }
        for link in project.chain_links
    ]
    return {
        "unit_id": 1,
        "palette_slots": len(mapped),
        "fixed_dt": float(project.fixed_dt),
        "bones": bones,
        "chains": chains,
        "colliders": colliders,
        "chain_links": chain_links,
    }


def _embedded_preview_facing(owner):
    """Recover named facing rules from a single-model replay's embedded author data."""
    import bpy
    scene = bpy.context.scene
    if not scene.get("IAS single project") or ownership.peek_remembered_project_owner(bpy.context) != owner:
        return None
    owners = [obj for obj in scene.objects if obj.type == "ARMATURE"
              and ownership.project_initialized(obj.data.hd2pb_project)]
    if len(owners) != 1:
        return None
    extras = [text for text in bpy.data.texts if text.name.endswith(" · 模型附加配置")]
    definitions = [text for text in bpy.data.texts if text.name.endswith(" · 实测配置")]
    if len(extras) != 1 or len(definitions) != 1:
        return None
    extras = json.loads(extras[0].as_string()).get("dynamic_contact_by_author_name", {})
    if not extras:
        return None
    # The saved numbers are game unit nodes. Blender builds a fresh palette for
    # preview, so resolve the driver using the measured unit's own name table.
    names = dict(json.loads(definitions[0].as_string())["guards"])
    current = {col.display_name for col in owner.data.hd2pb_project.colliders
               if col.attachment_mode == "DYNAMIC" and col.kind == "CAPSULE" and not col.inside}
    result = {}
    for name in current.intersection(extras):
        (row,) = extras[name]
        driver, x, y, z, threshold = row
        result[name] = dict(driver=names[driver], local_normal=[x, y, z], min_dot=threshold)
    return {"colliders": result} if result else None


def preview_document_from_object(owner, pose_document=None):
    """同求解器预览包含所需父链；只生成临时索引，不改作者骨架或目标槽位。"""
    document = authoring_document_from_object(owner, require_chains=not pose_document)
    required = {bone["name"] for bone in document["bones"]}
    if pose_document:
        document["clothing_pose"] = pose_document
        for rule in pose_document["rules"]:
            if rule["enabled"]:
                required.update(rule[key] for key in ("source", "reference", "secondary", "secondary_reference", "target") if rule.get(key))
                required.update(name for name, weight in rule.get("chain_falloff", ()))
    facing = _embedded_preview_facing(owner)
    if facing:
        document["dynamic_facing"] = facing
        required.update(spec["driver"] for spec in facing["colliders"].values())
    for name in tuple(required):
        bone = owner.data.bones[name].parent
        while bone is not None:
            required.add(bone.name)
            bone = bone.parent
    mapped = [bone for bone in owner.data.bones if bone.name in required]
    slots = {bone.name: index for index, bone in enumerate(mapped)}
    document["palette_slots"] = len(mapped)
    document["bones"] = [{
        "name": bone.name, "palette_slot": slots[bone.name],
        "parent_slot": slots[bone.parent.name] if bone.parent else -1,
        "rest_head": list(bone.matrix_local.translation),
        "rest_basis": [float(bone.matrix_local[r][c]) for r in range(3) for c in range(3)],
    } for bone in mapped]
    return document


def validate_authoring_object(owner):
    """只读验证制作参数；临时索引不写入骨架，不作为游戏目标绑定验收。"""
    try:
        return format_v1.validate(authoring_document_from_object(owner), preview=True)
    except Gate as exc:
        raise _translate_gate(exc) from exc


def project_document_from_object(owner):
    """导出不绑定单个 Unit 的共享骨架物理制作数据。"""

    ownership.ensure_authoring_owner(owner)
    project = owner.data.hd2pb_project
    # Only this SDK bridge supports a chainless pose program. Direct HD2PHY1
    # export and existing spring validation retain their nonempty-chain gate.
    _raise_issues(ownership.canonical_issues(owner,
        require_chains=not any(rule.enabled for rule in project.pose_drivers)))
    profiles = {profile.uuid: profile for profile in project.profiles}
    dynamic_capsules = properties.has_dynamic_capsule(project)
    chain_names = {chain.uuid: chain.display_name for chain in project.chains}

    document = {
        "schema": "HD2PhysBoneAuthoringProject1",
        "project_uuid": str(project.project_uuid),
        "fixed_dt": float(project.fixed_dt),
        "shared_bones": [
            {
                "name": bone.name,
                "parent": bone.parent.name if bone.parent is not None else None,
                "is_avatar_source": bool(bone.get("HD2BT_WorkRigSourceBone", False)),
                "rest_local": _bone_rest_local(bone),
            }
            for bone in owner.data.bones
        ],
        "chains": [
            {
                "name": chain.display_name,
                "stiffness": float(profiles[chain.spring_profile_uuid].stiffness),
                "damping": float(profiles[chain.spring_profile_uuid].damping),
                "gravity": [
                    float(value) for value in profiles[chain.spring_profile_uuid].gravity
                ],
                "wind": [float(value) for value in profiles[chain.spring_profile_uuid].wind],
                "group_mask": int(chain.group_mask),
                "collision_mask": int(chain.collision_mask),
                **({"patch_segments": list(properties.patch_segments(chain))} if chain.patch_segments_enabled else {}),
                "root_swing": bool(chain.root_swing),
                "local_bend": bool(chain.local_bend),
                **({"dynamic_follow": chain.dynamic_follow} if dynamic_capsules and chain.dynamic_follow else {}),
                **({"tail_recovery": True} if dynamic_capsules and chain.tail_recovery else {}),
                "joints": [
                    {
                        "bone": node.bone_name,
                        "override_collision_filter": bool(node.override_collision_filter),
                        "group_mask": int(node.group_mask),
                        "collision_mask": int(node.collision_mask),
                        "radius": float(node.radius),
                        "limit_kind": node.limit_kind,
                        "limit_angle": float(node.limit_angle),
                        "limit_angle2": float(node.limit_angle2),
                        "limit_axis": [float(value) for value in node.limit_axis],
                        "stiffness_scale": float(node.stiffness_scale),
                        "damping_scale": float(node.damping_scale),
                        **angle_limits.reference_fields(owner, chain, node_index),
                    }
                    for node_index, node in enumerate(chain.nodes)
                ],
            }
            for chain in project.chains
        ],
        "colliders": [_collider_document(owner, collider) for collider in project.colliders],
        "chain_links": [
            {
                "name": link.display_name,
                "chain_a": chain_names[link.chain_a_uuid],
                "chain_b": chain_names[link.chain_b_uuid],
                "coupling": float(link.coupling),
                "flags": 1 if link.strip_constraint else 0,
                "max_correction": float(link.max_correction),
                "collisions": [
                    {
                        "local_joint_index": int(collision.local_joint_index),
                        "radius": float(collision.radius),
                        "group_mask": int(collision.group_mask),
                        "collision_mask": int(collision.collision_mask),
                    }
                    for collision in link.collisions
                ],
            }
            for link in project.chain_links
        ],
    }
    if project.pose_drivers:
        document["clothing_pose"] = clothing_pose_document(owner)
    return document


def validate_pose_basis(owner):
    from ..core.pose_driver import PoseDriverError
    # Armature-space channels cannot silently consume reflected/sheared or
    # non-uniform object transforms under the v1 contract.
    basis = owner.matrix_world.to_3x3()
    lengths = [basis.col[i].length for i in range(3)]
    if (not all(math.isfinite(v) and v > 1.e-8 for v in lengths)
            or max(lengths)-min(lengths) > 1.e-5*max(lengths)
            or basis.determinant() <= 0
            or any(abs(basis.col[i].dot(basis.col[j])) > 1.e-5*lengths[i]*lengths[j]
                   for i in range(3) for j in range(i))):
        raise PoseDriverError('衣物驱动导出不支持镜像、剪切或非均匀骨架对象缩放')


def clothing_pose_document(owner, *, extended_only=False):
    """Read-only author bridge, never appends data to the legacy HD2PHY1."""
    from . import pose_drivers
    from ..core.pose_driver import PoseDriverError
    extended = pose_drivers.extended_targets(owner)
    if extended_only and not extended:
        return None
    pose_drivers.validate(owner, extended=extended)
    validate_pose_basis(owner)
    project = owner.data.hd2pb_project
    if len(project.pose_drivers) > 64:
        raise PoseDriverError('衣物驱动首版最多支持64条规则（包含停用项）')
    rest = {bone.name: bone.matrix_local for bone in owner.data.bones}
    output, occupied = [], set()
    simulated = ownership.simulated_bone_names(project)
    for rule in project.pose_drivers:
        if rule.target_bone not in rest or rule.target_bone in occupied:
            raise PoseDriverError('衣物驱动目标缺失或重复，停用项仍占用目标')
        occupied.add(rule.target_bone)
        # Disabled simulated targets stay reserved in Blender. The v1 wire has
        # no such role and a disabled rule never contributes a solver output.
        if not rule.enabled and rule.target_bone in simulated:
            continue
        modern = rule.target_bone in extended
        row = {'name':rule.name, 'enabled':bool(rule.enabled), 'target':rule.target_bone}
        if modern:
            row['version'] = 2
        if rule.enabled:
            # Also checks stale calibration; manual author test sliders are
            # explicitly ignored and never included in the returned document.
            pose_drivers.input_vectors(owner, rule, rest, manual=False)
            def reference(source):
                parent = owner.data.bones[source].parent
                return rule.reference_bone or (parent.name if parent else '')
            def neutral(source, value):
                q = value if rule.calibrated else pose_drivers._relative(owner, rest, source, rule.reference_bone)
                return [float(v) for v in q]
            row.update(source=rule.source_bone, reference=reference(rule.source_bone),
                       neutral=neutral(rule.source_bone,rule.neutral_primary),
                       combination=rule.combination, influence=float(rule.influence))
            if modern and rule.chain_falloff:
                row['chain_falloff'] = [[name, factor] for name, factor in pose_drivers.target_weights(owner, rule)]
            if rule.combination != 'SINGLE':
                row.update(secondary=rule.secondary_bone, secondary_reference=reference(rule.secondary_bone),
                           secondary_neutral=neutral(rule.secondary_bone,rule.neutral_secondary))
            row['axes'] = []
            for axis in 'XYZ':
                channel = pose_drivers.axis_curve(rule,axis)
                if not 2 <= len(channel.samples) <= 256:
                    raise PoseDriverError('衣物驱动每轴需2到256个采样点')
                points, slopes = pose_drivers.curve_data(channel)
                row['axes'].append({'axis':axis,'invert':bool(channel.invert_input),
                    'secondary_axis':channel.secondary_axis,'invert_secondary':bool(channel.invert_secondary),
                    'points':points})
                if modern:
                    row['axes'][-1]['interpolation'] = channel.interpolation
                    if slopes is not None:
                        row['axes'][-1]['tangents'] = [list(m) for m in slopes]
        output.append(row)
    return {'schema':'clothing-pose-driver-v2' if extended else 'clothing-pose-driver-v1','rules':output}


def _translate_gate(exc):
    # 保留底层首错顺序到控制台，界面只显示稳定的中文修复建议。
    print(f"HD2 PhysBone HD2PHY1 gate: {type(exc).__name__}: {exc}")
    return ownership.HD2PBError(
        "物理制作参数校验未通过。请检查骨链父子关系、"
        "参考方向、角度限制轴、碰撞体尺寸和掩码；详细开发原因已写入控制台"
    )


__all__ = (
    "authoring_document_from_object",
    "preview_document_from_object",
    "project_document_from_object",
    "clothing_pose_document",
    "validate_authoring_object",
)
