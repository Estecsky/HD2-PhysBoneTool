"""Open a live Blender pose session using the packaged IAS Patch solver."""


class PreviewError(ValueError):
    pass


def _matrix(bone):
    basis = bone.get("rest_basis") or (1., 0., 0., 0., 1., 0., 0., 0., 1.)
    return tuple(value for row in range(3)
                 for value in (*basis[row * 3:row * 3 + 3], bone["rest_head"][row]))


def ordered_rest_pose(document):
    """Return parent-first bone names and model-space rest matrices."""
    rows = {bone["palette_slot"]: bone for bone in document["bones"]}
    ordered, done = [], set()
    for slot in sorted(rows):
        path, visiting = [], set()
        while slot >= 0 and slot not in done:
            if slot in visiting:
                raise PreviewError("预览骨架父链循环")
            visiting.add(slot)
            path.append(slot)
            slot = rows[slot]["parent_slot"]
        ordered.extend(rows[parent] for parent in reversed(path))
        done.update(path)
    return [bone["name"] for bone in ordered], [_matrix(bone) for bone in ordered]


def open_motion_preview(document, *, cache_root=None):
    from .patch_preview import PatchPreview
    return PatchPreview(document, cache_root=cache_root)
