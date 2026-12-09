"""Display-only IAS leg adaptation, before pose drivers and physics.

The preview checkbox explicitly requests this pass; it does not infer or write
the published rig gender. Only complete, directly parented legs are supported.
"""
import math

from mathutils import Matrix, Quaternion, Vector


def _clamp(value, low=0., high=1.):
    return max(low, min(value, high))


def _fade(value, low=0., high=1.):
    value = _clamp((value - low) / (high - low))
    return value * value * (3. - 2. * value)


def _turn(axis, angle, pivot):
    result = Quaternion(axis.normalized(), angle).to_matrix().to_4x4()
    result.translation = pivot - result.to_3x3() @ pivot
    return result


def _aim(pivot, first, second, pole=None):
    first, second = (first - pivot).normalized(), (second - pivot).normalized()
    if pole is not None and first.dot(second) < -.999:
        # IAS164 retarget swing fixes the bend-plane half-turn before the
        # small residual, avoiding a branch/helper roll flip near 180 degrees.
        axis = first.cross(pole)
        if axis.length >= 1.e-7:
            half = _turn(axis, math.pi, Vector())
            result = _aim(Vector(), -first, second, pole) @ half
            result.translation = pivot - result.to_3x3() @ pivot
            return result
    axis = first.cross(second)
    if axis.length < (1.e-6 if pole is not None else 1.e-7):
        if first.dot(second) >= 0. or pole is None:
            return Matrix.Identity(4)
        axis = first.cross(pole)
        if axis.length < 1.e-7:
            return Matrix.Identity(4)
    return _turn(axis, math.atan2(first.cross(second).length, first.dot(second)), pivot)


class Correction:
    def __init__(self, source_rest, target_rest, parents, order):
        self.source, self.rest, self.order = source_rest, target_rest, order
        self.inverse = {name: matrix.inverted() for name, matrix in target_rest.items()}
        self.branches = {}
        self.plans = []
        required = {'hips', 'l_thigh', 'r_thigh', 'l_ball', 'r_ball', 'l_toe', 'r_toe'}
        if not required <= source_rest.keys():
            return
        at = lambda name: source_rest[name].translation
        across = at('r_thigh') - at('l_thigh')
        if across.length < 1.e-5:
            return
        self.right = across.normalized()
        forward = at('l_toe') + at('r_toe') - at('l_ball') - at('r_ball')
        forward -= self.right * forward.dot(self.right)
        if forward.length < 1.e-5:
            return
        self.forward = forward.normalized()
        for side, sign in (('l_', -1.), ('r_', 1.)):
            joints = ('hips', side + 'thigh', side + 'knee', side + 'foot')
            if not set(joints) <= (source_rest.keys() & target_rest.keys()):
                continue
            if any(parents[child] != parent for parent, child in zip(joints, joints[1:])):
                continue
            hip, thigh, knee, foot = joints
            source_lane = (at(foot) - at(hip)).dot(self.right)
            target_lane = (target_rest[foot].translation - target_rest[hip].translation).dot(self.right)
            reach = sum((target_rest[b].translation - target_rest[a].translation).length
                        for a, b in zip(joints[1:], joints[2:]))
            native_reach = sum((at(b) - at(a)).length for a, b in zip(joints[1:], joints[2:]))
            if (reach < 1.e-5 or native_reach < 1.e-5
                    or abs(source_lane) < max(1.e-5, reach * 1.e-4) or source_lane * target_lane <= 0.):
                continue
            ratio = target_lane / source_lane
            if not .01 <= ratio <= 100.:
                continue
            weight = _fade((.95 - ratio * native_reach / reach) / .45)
            self.plans.append((joints, sign, ratio, weight))
            for root in joints[1:]:
                branch = set()
                for name in order:
                    if name == root or parents[name] in branch:
                        branch.add(name)
                self.branches[root] = tuple(name for name in order if name in branch)

    def _branch(self, pose, name, delta):
        for child in self.branches[name]:
            pose[child] = delta @ pose[child]

    def _replace(self, pose, name, wanted):
        self._branch(pose, name, wanted @ pose[name].inverted())
        pose[name] = wanted.copy()

    def _solve(self, pose, joints, goal, pole):
        """Exact two-segment solve; retain foot orientation and child locals."""
        _, thigh, knee, foot = joints
        t, k, f = (pose[name].translation.copy() for name in joints[1:])
        upper, lower = (k - t).length, (f - k).length
        reach = upper + lower
        span = goal - t
        if span.length < reach * 1.e-5:
            return False
        direction = span.normalized()
        distance = _clamp(span.length, abs(upper - lower) + reach * 1.e-6, reach * (1. - 1.e-6))
        pole = pole - direction * pole.dot(direction)
        if pole.length < reach * 1.e-5:
            return False
        along = (upper * upper - lower * lower + distance * distance) / (2. * distance)
        wanted_knee = t + direction * along + pole.normalized() * math.sqrt(max(0., upper * upper - along * along))
        wanted_foot = pose[foot].copy()
        wanted_foot.translation = t + direction * distance
        self._branch(pose, thigh, _aim(t, k, wanted_knee, pole))
        moved_knee = pose[knee].translation.copy()
        self._branch(pose, knee, _aim(moved_knee, pose[foot].translation, wanted_foot.translation, pole))
        self._replace(pose, foot, wanted_foot)
        return True

    def _stance(self, pose, source, plan, hip_delta):
        joints, _, ratio, weight = plan
        if weight <= 0.:
            return
        hip, thigh, knee, foot = joints
        axis = (hip_delta @ self.right).normalized()
        h, t, k, f = (pose[name].translation.copy() for name in joints)
        reach = (k - t).length + (f - k).length
        if min((k - t).length, (f - k).length) <= max(1.e-6, reach * 1.e-5):
            return
        wanted_lateral = (source[foot].translation - source[hip].translation).dot(axis) * ratio
        goal = f + axis * (wanted_lateral - (f - h).dot(axis))
        span = f - t
        if span.length <= reach * 1.e-5:
            return
        lateral = _clamp((goal - t).dot(axis), -span.length, span.length)
        sagittal = span - axis * span.dot(axis)
        if sagittal.length <= reach * 1.e-5:
            return
        reach_goal = t + axis * lateral + sagittal.normalized() * math.sqrt(max(0., span.length_squared - lateral * lateral))
        rest_up = self.source[hip].translation - self.source[foot].translation
        rest_up = (rest_up - self.right * rest_up.dot(self.right)).normalized()
        preserve_bend = _fade((.7 - (hip_delta @ rest_up).dot(rest_up)) / .4)
        weight *= 1. - preserve_bend
        if weight <= 0.:
            return
        goal = goal.lerp(reach_goal, preserve_bend)
        if (goal - f).length < reach * 1.e-6:
            return
        direction = (goal - t).normalized()
        knee_hint = k.copy()
        native_knee = (self.source[knee].translation - self.source[hip].translation).dot(self.right)
        if abs(native_knee) > reach * 1.e-4:
            authored_knee = (self.rest[knee].translation - self.rest[hip].translation).dot(self.right)
            desired = (source[knee].translation - source[hip].translation).dot(axis) * authored_knee / native_knee
            knee_hint += axis * (desired - (k - h).dot(axis))
        pole = knee_hint - t
        pole -= direction * pole.dot(direction)
        rest_thigh = self.source[thigh].translation
        rest_normal = (self.source[foot].translation - rest_thigh).cross(self.source[knee].translation - rest_thigh)
        if rest_normal.length > reach * reach * 1.e-5:
            thigh_delta = source[thigh].to_quaternion() @ self.source[thigh].to_quaternion().inverted()
            transported = (thigh_delta @ rest_normal.normalized()).cross(direction)
            if transported.length > 1.e-3:
                pole = transported
        if pole.length < reach * 2.e-3:
            pole = source[knee].translation - source[thigh].translation
            pole -= direction * pole.dot(direction)
        if pole.length < reach * 2.e-3:
            down = self.source[foot].translation - self.source[hip].translation
            pole = hip_delta @ self.right.cross(down)
            pole -= direction * pole.dot(direction)
        before = {name: pose[name].copy() for name in joints}
        if not self._solve(pose, joints, goal, pole) or weight >= 1.:
            return
        full = {name: pose[name].copy() for name in joints}
        for parent, name in zip(joints, joints[1:]):
            first = before[parent].inverted() @ before[name]
            last = full[parent].inverted() @ full[name]
            local = Matrix.LocRotScale(first.translation,
                                      first.to_quaternion().slerp(last.to_quaternion(), weight).normalized(), None)
            self._replace(pose, name, pose[parent] @ local)
        wanted = before[foot].copy()
        wanted.translation = pose[foot].translation
        self._replace(pose, foot, wanted)

    def _lane(self, pose, plan, right):
        joints, sign, _, _ = plan
        hip, thigh, knee, foot = joints
        h, t, k, f = (pose[name].translation.copy() for name in joints)
        upper, lower = (k - t).length, (f - k).length
        reach = upper + lower
        if reach < 1.e-5 or (f - t).length < reach * .05:
            return
        rest_lane = sign * (self.rest[foot].translation - self.rest[hip].translation).dot(self.right)
        if rest_lane <= reach * .005:
            return
        lateral = sign * (f - h).dot(right)
        lane, width = .9 * rest_lane, max(.2 * rest_lane, .005 * reach)
        offset = lateral - lane
        shoulder = _clamp(offset + width, 0., 2. * width)
        desired = lateral if offset >= width else lane + shoulder * shoulder / (4. * width)
        deficit = max(0., desired - lateral)
        bounded = min(deficit, .12 * reach + min(max(rest_lane, 0.) * .35, .04 * reach))
        # IAS164 own-side guard extends the aesthetic budget for deep crossing.
        remaining = lateral + bounded
        shoulder = _clamp(remaining, 0., 2. * width)
        guarded = remaining if remaining >= 2. * width else width + shoulder * shoulder / (4. * width)
        shift = min(deficit, bounded + max(0., guarded - remaining))
        sagittal = f - t - right * (f - t).dot(right)
        available = math.sqrt(max(0., (reach * (1. - 1.e-6)) ** 2 - sagittal.length_squared))
        shift = max(0., min(shift, available - sign * (f - t).dot(right)))
        goal = f + right * (sign * shift)
        if shift <= reach * 1.e-7 or (goal - t).length <= abs(upper - lower) + reach * 1.e-6:
            return
        old_axis, direction = (f - t).normalized(), (goal - t).normalized()
        old_pole = k - t - old_axis * (k - t).dot(old_axis)
        bend = _aim(Vector(), old_axis, direction).to_3x3() @ old_pole
        self._solve(pose, joints, goal, bend)

    def _roll(self, pose, plan, right, forward, up, foot_forward, foot_right):
        joints, sign, _, _ = plan
        _, thigh, knee, foot = joints
        t, k, f = (pose[name].translation.copy() for name in joints[1:])
        reach = (k - t).length + (f - k).length
        if reach < 1.e-5 or (f - t).length < reach * .05:
            return
        axis = (f - t).normalized()
        pole = k - t - axis * (k - t).dot(axis)
        horizontal = lambda v: math.hypot(v.dot(right), v.dot(forward)) / max(v.length, 1.e-8)
        knee_turn = 0.
        if pole.length > reach * 1.e-5:
            angle = sign * math.degrees(math.atan2(pole.dot(right), pole.dot(forward)))
            vertical = axis.dot(up)
            if angle > 1. and abs(vertical) > .15:
                desired = Quaternion(up, -sign * math.radians(1.)) @ forward
                desired -= up * desired.dot(axis) / vertical
                turn = math.atan2(axis.dot(pole.normalized().cross(desired.normalized())),
                                  pole.normalized().dot(desired.normalized()))
                knee_turn = _clamp(turn, -math.radians(20.), math.radians(20.)) * (
                    _fade(pole.length / reach, .005, .04) * _fade(horizontal(pole), .15, .4)
                    * _fade(abs(vertical), .15, .4) * (1. - _fade(angle, 60., 85.)))
        side = 'l_' if sign < 0. else 'r_'
        foot_axis = self.source[side + 'toe'].translation - self.source[side + 'ball'].translation
        live_axis = (pose[foot] @ self.inverse[foot]).to_3x3() @ foot_axis
        foot_angle = sign * math.degrees(math.atan2(live_axis.dot(foot_right), live_axis.dot(foot_forward)))
        foot_turn = 0.
        if foot_angle > 3.:
            foot_turn = sign * math.radians(min(foot_angle - 3., 20.)) * (
                _fade(horizontal(live_axis), .15, .4) * (1. - _fade(foot_angle, 60., 85.)))
        # Swivel the two joint frames while leaving the accepted ankle in place.
        wanted_foot = pose[foot].copy()
        if abs(knee_turn) + abs(foot_turn) >= 1.e-9:
            self._branch(pose, thigh, _turn(axis, knee_turn, t))
            wanted_foot = _turn(up, foot_turn, f) @ wanted_foot
            self._replace(pose, foot, wanted_foot)
        for joint, child in ((thigh, knee), (knee, foot)):
            pivot = pose[joint].translation.copy()
            along = (pose[child].translation - pivot).normalized()
            reference = right.cross(along)
            actual = (pose[joint] @ self.inverse[joint]).to_3x3() @ self.forward
            reference -= along * reference.dot(along)
            actual -= along * actual.dot(along)
            confidence = min(reference.length, actual.length)
            if confidence < .15:
                continue
            inward = -sign * math.degrees(math.atan2(
                along.dot(reference.normalized().cross(actual.normalized())),
                reference.normalized().dot(actual.normalized())))
            excess = max(0., inward)
            correction = min(excess, 20.) * _fade(excess, 0., 1.) * (
                _fade(confidence, .15, .4) * (1. - _fade(inward, 60., 85.)))
            if correction < 1.e-7:
                continue
            # Apply each frame change to its branch, then restore the child's
            # accepted frame so authored helpers follow without twisting toes.
            wanted_child = pose[child].copy()
            self._branch(pose, joint, _turn(along, sign * math.radians(correction), pivot))
            self._replace(pose, child, wanted_child)

    def apply(self, pose, source):
        if not self.plans:
            return pose
        hip_delta = source['hips'].to_quaternion() @ self.source['hips'].to_quaternion().inverted()
        for plan in self.plans:
            self._stance(pose, source, plan, hip_delta)
        up = Vector((0., 0., 1.))
        forward = self.forward - up * self.forward.dot(up)
        if forward.length < .4 or (hip_delta @ self.right.cross(self.forward)).dot(up) < .65:
            return pose
        forward.normalize()
        right = forward.cross(up).normalized()
        foot_forward = hip_delta @ self.forward
        foot_forward = (foot_forward - up * foot_forward.dot(up)).normalized()
        foot_right = foot_forward.cross(up).normalized()
        for plan in self.plans:
            self._lane(pose, plan, right)
            self._roll(pose, plan, right, forward, up, foot_forward, foot_right)
        return pose
