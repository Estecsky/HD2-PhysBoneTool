"""Read a compatible game clip through the enabled SDK, without authoring edits."""
import copy
import hashlib
import math
from pathlib import Path
import re
import sys

from ..core.native_preview import PreviewError
from . import builtin_animation


def parse_animation_id(value):
    text = str(value).strip()
    if not re.fullmatch(r'[0-9]{1,20}', text):
        raise PreviewError('动画 ID 必须是十进制整数')
    identity = int(text)
    if not 0 < identity <= 0xFFFFFFFFFFFFFFFF:
        raise PreviewError('动画 ID 必须在 1 到 18446744073709551615 范围内')
    return identity


def _sdk(context):
    settings = getattr(context.scene, 'Hd2ToolPanelSettings', None)
    if settings is None:
        raise PreviewError('请先启用 AQSDK，并配置有效的游戏 data 目录')
    matches = []
    for addon in getattr(getattr(context, 'preferences', None), 'addons', ()):
        module = sys.modules.get(addon.module)
        settings_type = getattr(module, 'Hd2ToolPanelSettings', None)
        if (isinstance(settings_type, type) and isinstance(settings, settings_type)
                and (type(settings).__module__ == addon.module
                     or type(settings).__module__.startswith(addon.module + '.'))):
            matches.append(module)
    if len(matches) != 1:
        raise PreviewError('请仅启用当前面板所属的一份 AQSDK，然后重新导入动画')
    return matches[0]


def _read_entries(sdk, metadata, identity):
    manager = sdk.Global_TocManager
    if not manager.SearchArchives:
        # A new SDK session has no search index. Build it with a separate reader,
        # retaining the user's Patch, archive activation and selection containers.
        game = Path(str(sdk.Global_gamepath))
        if not game.is_dir():
            raise PreviewError('AQSDK 的游戏 data 目录无效，请先在 SDK 面板中配置')
        manager = sdk.TocManager()
        sdk.slim_init(str(game))
        with manager.game_archive_read_cache():
            source = manager.LoadArchive(str(game / '18235e0c9ec0e636'), False)
            manager.LoadedArchives.append(source)
            return _entries_from_manager(sdk, manager, metadata, identity)
    with manager.game_archive_read_cache():
        return _entries_from_manager(sdk, manager, metadata, identity)


def _entries_from_manager(sdk, manager, metadata, identity):
    requests = (
        (identity, sdk.AnimationID, '动画'),
        (int(metadata['source_bones_id']), sdk.BoneID, '潜兵动画骨表'),
        (int(metadata['source_state_machine_id']), sdk.StateMachineID, '潜兵动画状态机'),
    )
    result = []
    for uid, kind, label in requests:
        entry = manager.GetEntryFromGameArchive(uid, kind)
        if entry is None:
            raise PreviewError(f'AQSDK 游戏资源中找不到{label} {uid}，请检查 ID、游戏目录和索引')
        result.append(bytes(entry.TocData))
    return result


def _tracks(animation, bone_names, available, duration):
    channels = {}
    for name, initial in zip(bone_names, animation.initial_bone_states):
        if name in available:
            channels[name] = dict(position={0.: list(initial.position)}, rotation={0.: list(initial.rotation)})
    for entry in animation.entries:
        channel = ('position' if entry.type == 2 or entry.subtype == 4 else
                   'rotation' if entry.type == 3 or entry.subtype == 5 else None)
        if channel is None:
            continue
        if not 0 <= entry.bone < len(bone_names):
            raise PreviewError('动画轨道的骨索引超出潜兵骨表范围')
        seconds = float(entry.time) / 1000
        if not math.isfinite(seconds) or not 0 <= seconds <= duration + 1.e-5:
            raise PreviewError('动画关键帧时间超出声明时长')
        name = bone_names[entry.bone]
        if name in channels:
            channels[name][channel][seconds] = list(entry.data2)
    result = {}
    for name, track in channels.items():
        result[name] = {}
        for channel, keys in track.items():
            size = 3 if channel == 'position' else 4
            samples = []
            for seconds, values in sorted(keys.items()):
                if len(values) != size or not all(math.isfinite(value) for value in values):
                    raise PreviewError('动画包含无效的平移或旋转数据')
                if channel == 'rotation' and sum(value * value for value in values) < 1.e-10:
                    raise PreviewError('动画包含无效的旋转四元数')
                samples.append([seconds, *map(float, values)])
            result[name][channel] = samples
    return result


def load_clip(context, animation_id):
    """Return a sampled-library document with one ``SDK`` clip and native IDs."""
    identity = parse_animation_id(animation_id)
    sdk = _sdk(context)
    bundled = builtin_animation.library()
    metadata = bundled['meta']
    password = sdk.Global_password
    animation_mapping = {key: set(value) for key, value in sdk.Global_AnimationMapping.items()}
    try:
        # Native game packages are unencrypted even when the user's active
        # legacy Patch uses the SDK password field.
        sdk.Global_password = 0
        animation_bytes, bones_bytes, state_bytes = _read_entries(sdk, metadata, identity)
        bones = sdk.StingrayBones({}).Serialize(sdk.MemoryStream(bones_bytes))
        signature = hashlib.sha256(bones_bytes).hexdigest()
        if signature == metadata['source_bones_sha256']:
            source_order = metadata['bone_order']
            source_bones = bundled['bones']
        else:
            legacy = bundled.get('legacy_skeletons', {}).get(signature)
            if legacy is None:
                raise PreviewError('当前游戏的潜兵动画骨表与内置 Rest 版本不一致，请更新物理骨插件')
            source_order, source_bones = legacy['bone_order'], legacy['bones']
        if bones.Names != source_order:
            raise PreviewError('SDK 读取的动画轨道顺序与对应的潜兵骨表不一致')
        state = sdk.StingrayStateMachine()
        state.load(sdk.MemoryStream(state_bytes))
        if identity not in state.animation_ids:
            raise PreviewError('该动画不属于潜兵第三人称骨架，无法安全适配当前独立骨架')
        animation = sdk.StingrayAnimation()
        animation.Serialize(sdk.MemoryStream(animation_bytes))
        if animation.bone_count != len(bones.Names) or len(animation.initial_bone_states) != len(bones.Names):
            raise PreviewError('动画初始骨表与潜兵骨表数量不一致，无法安全适配')
        duration = float(animation.animation_length)
        if not math.isfinite(duration) or duration <= 0:
            raise PreviewError('动画没有有效时长')
        available = {bone['name'] for bone in source_bones}
        tracks = _tracks(animation, bones.Names, available, duration)
        label = sdk.GetFriendlyNameFromID(identity, sdk.AnimationID)
        label = str(label or identity)
        data = dict(schema='HD2BuiltinAnimations1', bones=copy.deepcopy(source_bones),
                    clips={'SDK': dict(label=label, source_id=str(identity), duration=duration,
                                       additive=bool(animation.is_additive_animation), tracks=tracks)},
                    meta=dict(source_bones_id=metadata['source_bones_id'],
                              source_state_machine_id=metadata['source_state_machine_id'],
                              omitted_helper_bones=[name for name in bones.Names if name not in available]))
        return builtin_animation.validate_data(data, required_clips={'SDK'})
    except PreviewError:
        raise
    except Exception as error:
        raise PreviewError(f'AQSDK 动画读取失败：{error}') from error
    finally:
        sdk.Global_password = password
        sdk.Global_AnimationMapping.clear()
        sdk.Global_AnimationMapping.update(animation_mapping)
