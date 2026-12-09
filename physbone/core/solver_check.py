"""Bounded, read-only smoke test using the production IAS Patch solver."""
import math
import time

from .native_preview import PreviewError, open_motion_preview
from .contact_feasibility import rest_contact_conflicts

IDENTITY = (1., 0., 0., 0., 0., 1., 0., 0., 0., 0., 1., 0.)


def check_document(document, *, cache_root=None, preview_factory=open_motion_preview,
                   frames=120, time_budget=8.):
    """Check rigid geometry and complete per-bone writeback at rest and in motion."""
    result = dict(status='INCOMPLETE', cases=[], reason='', frames_per_case=frames)
    start = time.monotonic()
    try:
        result['rest_conflicts'] = rest_contact_conflicts(document)
        with preview_factory(document, cache_root=cache_root) as preview:
            for moving in (False, True):
                if moving:
                    preview.reset()
                row = dict(name='小幅运动' if moving else '静止姿态', frames=0, messages=[])
                result['cases'].append(row)
                for frame in range(1, frames + 1):
                    if time.monotonic() - start > time_budget:
                        result['reason'] = '检查达到时间预算'
                        return result
                    seconds = frame / 60.
                    root = list(IDENTITY)
                    if moving:
                        root[3] = .03 * math.sin(seconds * 2. * math.pi)
                    try:
                        _, status = preview.step(root, preview.rest, seconds)
                        if status != 1:
                            raise PreviewError("缺少完整的物理骨骼回写")
                    except PreviewError as exc:
                        result['status'] = 'FAILED'
                        row['first_failure'] = frame
                        row['messages'].append(str(exc))
                        return result
                    row['frames'] = frame
        if result['rest_conflicts']:
            result['status'] = 'FAILED'
            result['reason'] = '静置姿态存在无法同时满足的制作约束'
        else:
            result['status'] = 'PASS'
    except Exception as exc:
        result['reason'] = str(exc) or type(exc).__name__
    return result


def summary_lines(result):
    if result['status'] == 'PASS':
        return [f"RC3.7.22 动力学短测通过。静止和小幅运动各 {result['frames_per_case']} 帧均收到完整的物理骨骼回写。"]
    if result['status'] == 'FAILED':
        lines = ['物理制作或动力学短测发现错误。']
        for row in result['cases']:
            if row.get('first_failure'):
                messages = row.get('messages', [])
                detail = messages[0] if messages else '缺少完整的骨骼回写'
                lines.append(f"{row['name']}第 {row['first_failure']} 帧，{detail}")
    else:
        lines = ['动力学短测未完成。']
    if result['reason']:
        lines.append(result['reason'])
    for conflict in result.get('rest_conflicts', []):
        lines.append(f"Rest 制作约束确定冲突：{conflict['chain']} / {conflict['joint']} ↔ {conflict['collider']}")
        lines.append(f"  可达距离上界 {conflict['maximum_distance_bound_m']*1000:.2f} mm，碰撞所需 {conflict['required_distance_m']*1000:.2f} mm；至少重叠 {conflict['minimum_penetration_m']*1000:.2f} mm。")
    if result.get('rest_conflicts'):
        lines.append('这是当前 Rest 的保守几何证明，不是迭代次数不足；请检查限制参考／允许角度和碰撞体制作参数。未自动改骨骼、半径或碰撞开关；其他未列出的链仍需动力学检查。')
    lines.append('修改物理后请重新检查。')
    return lines
