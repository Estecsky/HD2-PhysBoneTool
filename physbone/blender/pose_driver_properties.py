"""Clothing author rules persisted in .blend and exposed to the SDK pose bridge.

Manual controls remain preview-only; the separate pose resource does not alter HD2PHY1.
"""
from bpy.props import BoolProperty, CollectionProperty, EnumProperty, FloatProperty, FloatVectorProperty, IntProperty, StringProperty
from bpy.types import PropertyGroup

AXES = tuple((axis, axis, '相对参考姿态的局部轴，不是世界轴') for axis in 'XYZ')


class HD2PB_PoseSample(PropertyGroup):
    name: StringProperty(name='采样点名称', default='采样点')
    input_angle: FloatProperty(name='输入角度（度）', min=-180, max=180, precision=2)
    output_xyz: FloatVectorProperty(name='目标局部 XYZ（度）', size=3, min=-180, max=180, precision=2)
    use_manual_tangent: BoolProperty(name='手动切线', description='为本采样指定切线，关闭时根据相邻采样自动求斜率')
    tangent_xyz: FloatVectorProperty(name='切线 XYZ', size=3, precision=3,
        description='输入增加一度时三个输出分量的变化率，采样两侧共用')


class HD2PB_PoseAxis(PropertyGroup):
    name: StringProperty(name='输入轴')
    interpolation: EnumProperty(name='曲线插值（Interpolation）', items=(
        ('LINEAR', '线性（Linear）', '采样点之间保持恒定斜率'),
        ('SMOOTHSTEP', '平滑起止（Smoothstep）', '每段两端以零斜率进出'),
        ('PCHIP', '保形三次（PCHIP）', '平滑经过多点并保持各分量的局部单调性'),
        ('HERMITE', '三次埃尔米特（Cubic Hermite）', '自动计算各点切线，可逐点指定输出 XYZ 的变化率'),
        ('SMOOTHERSTEP', '五次平滑起止（Smootherstep）', '每段两端的斜率和二阶导数均为零')), default='LINEAR')
    tangent_limit: BoolProperty(name='限制切线过冲', default=True,
        description='把切线限制在各区间的单调范围，让输出保持在该区间两端采样值之间')
    samples: CollectionProperty(type=HD2PB_PoseSample)
    sample_index: IntProperty(default=0, min=0)
    invert_input: BoolProperty(name='反转本轴输入')
    secondary_axis: EnumProperty(name='第二源骨对应轴', items=AXES, default='X')
    invert_secondary: BoolProperty(name='反转第二输入')


class HD2PB_PoseDriver(PropertyGroup):
    marker_id: StringProperty(options={'HIDDEN'})
    color_backup: StringProperty(options={'HIDDEN'})
    axis_curves: CollectionProperty(type=HD2PB_PoseAxis)
    name: StringProperty(name='驱动名称', default='衣物姿态驱动')
    enabled: BoolProperty(name='启用', default=True)
    chain_falloff: BoolProperty(name='沿链衰减', default=False,
        description='从目标骨到链尾，按选定的方式逐节调整局部姿态影响')
    # Existing .blend rules have no mode stored and used rest-chain distance.
    # Rule creation explicitly selects NODE for new owners.
    falloff_mode: EnumProperty(name='衰减方式', items=(
        ('DISTANCE', '按链长距离', '按静止骨架中各段的累计长度线性过渡'),
        ('NODE', '按节点序号', '每向链尾推进一个节点，权重减少相同步长')), default='DISTANCE')
    tip_influence: FloatProperty(name='链尾影响比例', min=0, max=1, default=0, subtype='FACTOR',
        description='链尾保留的局部姿态影响比例，0 为自由末端，1 为沿链同权')
    source_bone: StringProperty(name='源骨')
    secondary_bone: StringProperty(name='第二源骨')
    reference_bone: StringProperty(name='参考骨', description='留空时分别使用源骨的父骨；可指定 pelvis')
    target_bone: StringProperty(name='衣物目标骨', description='创建时绑定选中骨；更换目标请删除条目后重新创建，不自动加骨或改权重')
    input_axis: EnumProperty(name='编辑输入轴', description='只切换采样列表；预览与运行时均计算全部三个输入轴', items=AXES, default='X')
    combination: EnumProperty(name='双输入组合', items=(
        ('SINGLE', '单源骨', '只使用源骨'),
        ('MAX', '取较大响应', '每输入轴中，两源分别映射，再逐输出 XYZ 分量取数值较大者'),
        ('MIN', '取较小响应', '每输入轴中，两源分别映射，再逐输出 XYZ 分量取数值较小者'),
        ('ADD', '响应相加', '每输入轴中，两源输出 XYZ 分量相加并夹至正负180度，再合计三个输入轴贡献')), default='SINGLE')
    influence: FloatProperty(name='目标影响', default=1, min=0, max=1,
        description='以目标骨的静止局部旋转为起点。0 使用静止方向，1 施加完整曲线旋转；沿链衰减会进一步缩放本节影响')
    calibrated: BoolProperty(default=False, options={'HIDDEN'})
    calibration_binding: StringProperty(options={'HIDDEN'})
    neutral_primary: FloatVectorProperty(size=4, default=(1, 0, 0, 0), options={'HIDDEN'})
    neutral_secondary: FloatVectorProperty(size=4, default=(1, 0, 0, 0), options={'HIDDEN'})
    use_manual_input: BoolProperty(name='手动测试输入（不改源骨）', description='仅影响 Blender 预览；开关和测试角度不导出，游戏使用真实动画输入', default=False)
    test_xyz: FloatVectorProperty(name='主输入 XYZ（度）', size=3, min=-180, max=180)
    test_secondary_xyz: FloatVectorProperty(name='第二输入 XYZ（度）', size=3, min=-180, max=180)


CLASSES = (HD2PB_PoseSample, HD2PB_PoseAxis, HD2PB_PoseDriver)
