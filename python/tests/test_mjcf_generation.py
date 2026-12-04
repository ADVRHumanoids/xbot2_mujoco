import pytest
from pathlib import Path
from lxml import etree
import mujoco

from xbot2_py_mujoco.mjcf_tools import MjcfGenerator

RESOURCES = Path(__file__).parent / 'resources'
URDF_PATH = RESOURCES / 'nice_robot.urdf'
CONFIG_XML_PATH = RESOURCES / 'config.xml'
WORLD_XML_PATH = RESOURCES / 'world.xml'

WORLD_DEFAULT_XML = """
<mujoco>
    <default>
        <default class="terrain">
            <geom solref="0.004 1.2" friction="0.7 0.005 0.001" />
        </default>
    </default>
</mujoco>
"""


@pytest.fixture(scope='module')
def urdf_str():
    return URDF_PATH.read_text()

@pytest.fixture(scope='module')
def world_xml_str():
    return WORLD_XML_PATH.read_text()


@pytest.fixture(scope='module')
def config_xml_str():
    return CONFIG_XML_PATH.read_text()


@pytest.fixture
def gen(urdf_str):
    """Basic generator from URDF only."""
    return MjcfGenerator(name='quadruped', urdf_str=urdf_str)


@pytest.fixture
def gen_with_config(urdf_str, config_xml_str):
    """Generator with config.xml merged in."""
    g = MjcfGenerator(name='quadruped', urdf_str=urdf_str)
    g.merge_xml(config_xml_str)
    return g


@pytest.fixture
def gen_finalized(urdf_str, config_xml_str, world_xml_str):
    """Generator with config.xml merged and _finalize_xml already applied."""
    g = MjcfGenerator(name='quadruped', urdf_str=urdf_str)
    g.merge_xml(config_xml_str)
    g.merge_xml(world_xml_str)
    g._finalize_xml()
    return g


# ---------------------------------------------------------------------------
# Construction
# ---------------------------------------------------------------------------

@pytest.mark.parametrize('as_bytes', [False, True])
@pytest.mark.parametrize('with_declaration', [False, True])
def test_preprocess_urdf_accepts_encoding_declaration(as_bytes, with_declaration):
    xml = '<robot name="robôt"><link name="base_link"/></robot>'
    if with_declaration:
        xml = '<?xml version="1.0" encoding="utf-8"?>' + xml
    if as_bytes:
        xml = xml.encode('utf-8')

    processed = MjcfGenerator._preprocess_urdf(xml)
    robot = etree.fromstring(processed.encode('utf-8'))
    assert robot.get('name') == 'robôt'
    assert robot.find('link').get('name') == 'base_link'
    assert robot.find('mujoco/compiler').get('angle') == 'radian'


@pytest.mark.parametrize('copy_assets', [False, True])
@pytest.mark.parametrize('missing_asset', [False, True])
def test_resolve_package_assets_uses_ament(monkeypatch, tmp_path, copy_assets, missing_asset):
    package_share = tmp_path / 'installed_package'
    mesh = package_share / 'meshes' / 'part.stl'
    mesh.parent.mkdir(parents=True)
    if not missing_asset:
        mesh.write_bytes(b'mesh contents')
    requested_packages = []

    def get_share(package):
        requested_packages.append(package)
        return str(package_share)

    monkeypatch.setattr(
        'xbot2_py_mujoco.mjcf_tools.get_package_share_directory', get_share,
    )
    gen = object.__new__(MjcfGenerator)
    gen.mj_assetsdir = str(tmp_path / 'assets')
    gen.copy_assets = copy_assets
    Path(gen.mj_assetsdir).mkdir()
    xml = '<robot><mesh filename="package://robot_description/meshes/part.stl"/></robot>'

    if missing_asset:
        with pytest.raises(FileNotFoundError, match='Asset not found:') as exc:
            gen._resolve_ros_package_uri_and_copy_assets(xml)
        assert str(mesh) in str(exc.value)
        assert not list(Path(gen.mj_assetsdir).iterdir())
    else:
        processed = gen._resolve_ros_package_uri_and_copy_assets(xml)
        destination = Path(gen.mj_assetsdir) / '0_part.stl'
        assert destination.read_bytes() == mesh.read_bytes()
        assert destination.is_symlink() == (not copy_assets)
        assert etree.fromstring(processed).find('mesh').get('filename') == './assets/0_part.stl'
    assert requested_packages == ['robot_description']


def test_resolve_assets_ignores_gazebo_plugin_libraries(tmp_path):
    gen = object.__new__(MjcfGenerator)
    gen.mj_assetsdir = str(tmp_path)
    gen.copy_assets = False
    xml = '<robot><gazebo><plugin name="server" filename="libserver.so"/></gazebo></robot>'

    processed = gen._resolve_ros_package_uri_and_copy_assets(xml)
    assert etree.fromstring(processed).find('gazebo/plugin').get('filename') == 'libserver.so'
    assert not list(tmp_path.iterdir())


@pytest.mark.parametrize('as_path', [False, True])
def test_merge_xml_accepts_encoding_declaration(gen, tmp_path, as_path):
    xml = ('<?xml version="1.0" encoding="utf-8"?>'
           '<mujoco><default><default class="decl_cls"/></default></mujoco>')
    if as_path:
        path = tmp_path / 'extra.xml'
        path.write_text(xml)
        xml = path
    gen.merge_xml(xml)
    assert gen.mj_xml_tree.xpath('//default[@class="decl_cls"]')


def _urdf_with(geometry, kind='visual'):
    return etree.fromstring(
        f'<robot><link name="l"><{kind}><geometry>{geometry}</geometry></{kind}></link></robot>')


def test_uri_to_path(monkeypatch):
    monkeypatch.setattr('xbot2_py_mujoco.mjcf_tools.get_package_share_directory',
                        lambda pkg: f'/share/{pkg}')
    to_path = MjcfGenerator._uri_to_path
    assert to_path('package://pkg/meshes/a.stl') == '/share/pkg/meshes/a.stl'
    assert to_path('file:///tmp/a.stl') == '/tmp/a.stl'
    assert to_path('/tmp/a.stl') == '/tmp/a.stl'


@pytest.mark.parametrize('sibling', ['.stl', '.obj', '.msh'])
def test_unsupported_mesh_uses_sibling(tmp_path, sibling):
    (tmp_path / ('a' + sibling)).write_bytes(b'')
    tree = _urdf_with(f'<mesh filename="{tmp_path}/a.dae"/>')
    MjcfGenerator._replace_unsupported_meshes(tree)
    assert tree.find('.//mesh').get('filename') == f'{tmp_path}/a{sibling}'


def test_unsupported_mesh_without_sibling_drops_element(tmp_path):
    tree = _urdf_with(f'<mesh filename="{tmp_path}/a.dae"/>', kind='collision')
    MjcfGenerator._replace_unsupported_meshes(tree)
    assert tree.find('.//collision') is None
    assert tree.find('link') is not None


def test_unsupported_mesh_unknown_package_drops_element():
    tree = _urdf_with('<mesh filename="package://no_such_pkg_xyz/a.dae"/>')
    MjcfGenerator._replace_unsupported_meshes(tree)
    assert tree.find('.//visual') is None


def test_supported_mesh_is_kept(tmp_path):
    tree = _urdf_with(f'<mesh filename="{tmp_path}/A.STL"/>')
    MjcfGenerator._replace_unsupported_meshes(tree)
    assert tree.find('.//mesh').get('filename') == f'{tmp_path}/A.STL'


@pytest.mark.parametrize('geometry', [
    '<sphere radius="0"/>', '<box size="1 0 1"/>', '<cylinder radius="1" length="0"/>',
])
def test_degenerate_primitive_drops_element(geometry):
    tree = _urdf_with(geometry)
    MjcfGenerator._drop_degenerate_primitives(tree)
    assert tree.find('.//visual') is None


@pytest.mark.parametrize('geometry', [
    '<sphere radius="0.1"/>', '<box size="1 2 3"/>', '<cylinder radius="1" length="2"/>',
])
def test_regular_primitive_is_kept(geometry):
    tree = _urdf_with(geometry)
    MjcfGenerator._drop_degenerate_primitives(tree)
    assert tree.find('.//visual') is not None


def test_preprocess_urdf_applies_cleanups(tmp_path):
    urdf = ('<robot name="r"><link name="l">'
            f'<visual><geometry><mesh filename="{tmp_path}/a.dae"/></geometry></visual>'
            '<collision><geometry><sphere radius="0"/></geometry></collision>'
            '<collision><geometry><sphere radius="1"/></geometry></collision>'
            '</link></robot>')
    tree = etree.fromstring(MjcfGenerator._preprocess_urdf(urdf).encode())
    assert tree.find('link/visual') is None
    assert len(tree.findall('link/collision')) == 1


def test_generator_constructs(gen):
    assert gen is not None
    assert gen.mj_xml_tree is not None


def test_generator_has_worldbody(gen):
    worldbody = gen.mj_xml_tree.xpath('//worldbody')
    assert worldbody, 'Generated XML should contain a <worldbody>'


def test_generator_root_body_present(gen):
    base = gen.mj_xml_tree.xpath('//body[@name="base_link"]')
    assert base, 'Robot root body "base_link" should be present'


# ---------------------------------------------------------------------------
# merge_xml
# ---------------------------------------------------------------------------

def test_merge_xml_adds_default_class(gen_with_config):
    default_leg = gen_with_config.mj_xml_tree.xpath('//default[@class="robot_leg"]')
    assert default_leg, '<default class="robot_leg"> should be present after merge'


@pytest.mark.parametrize('contents', [
    'spawn_locations:\n  terrain_r0_c0_stairs: [1, 2, 3]\n',
    'spawn_locations:\n  - [1, 2, 3]\n',
])
def test_merge_xml_ships_spawn_file(urdf_str, tmp_path, contents):
    world = tmp_path / 'terrain.xml'
    world.write_text('<mujoco><worldbody><geom name="ground" type="plane" size="1 1 .1"/></worldbody></mujoco>')
    spawn_file = tmp_path / 'spawn_locations.yaml'
    spawn_file.write_text(contents)
    generator = MjcfGenerator('spawn_sidecar', urdf_str, output_dir=str(tmp_path / 'compiled'))
    generator.merge_xml(world)
    generator.generate_mjcf_string()
    output = Path(generator.mj_xml_path).with_name('spawn_locations.yaml')
    assert output.read_text() == contents
    # Further merges without a sidecar must preserve the terrain's spawn file.
    config = tmp_path / 'config' / 'config.xml'
    config.parent.mkdir()
    config.write_text('<mujoco/>')
    generator.merge_xml(config)
    assert output.read_text() == contents


def test_merge_xml_preserves_default_classes_from_multiple_sources(urdf_str, config_xml_str):
    g = MjcfGenerator(name='quadruped_defaults_test', urdf_str=urdf_str)
    g.merge_xml(config_xml_str)
    g.merge_xml(WORLD_DEFAULT_XML)

    classes = g.mj_xml_tree.xpath('/mujoco/default/default/@class')
    assert classes == ['robot_leg', 'terrain']


def test_merge_xml_preserves_default_classes_when_world_merged_first(urdf_str, config_xml_str):
    g = MjcfGenerator(name='quadruped_defaults_reverse_test', urdf_str=urdf_str)
    g.merge_xml(WORLD_DEFAULT_XML)
    g.merge_xml(config_xml_str)

    classes = g.mj_xml_tree.xpath('/mujoco/default/default/@class')
    assert classes == ['terrain', 'robot_leg']


def test_merge_xml_adds_actuators(gen_with_config):
    actuators = gen_with_config.mj_xml_tree.xpath('//actuator/position')
    assert len(actuators) > 0, 'Actuators should be present after merge'


def test_merge_xml_adds_sensor(gen_with_config):
    sensors = gen_with_config.mj_xml_tree.xpath('//sensor/accelerometer')
    assert sensors, 'Accelerometer sensor should be present after merge'


# ---------------------------------------------------------------------------
# _finalize_xml: <reference> processing
# ---------------------------------------------------------------------------

def test_finalize_reference_inserts_site(gen_finalized):
    base_link = gen_finalized.mj_xml_tree.xpath('//body[@name="base_link"]')
    assert base_link, '"base_link" body not found'
    sites = base_link[0].xpath('./site[@name="base_link"]')
    assert sites, '<site name="base_link"/> should have been inserted into body "base_link"'


def test_finalize_reference_tag_removed(gen_finalized):
    mujoco_root = gen_finalized.mj_xml_tree.xpath('/mujoco')[0]
    refs = mujoco_root.findall('reference')
    assert not refs, '<reference> tags should be removed from the root after finalization'


# ---------------------------------------------------------------------------
# _finalize_xml: <setattribute> processing
# ---------------------------------------------------------------------------

def test_finalize_setattribute_sets_childclass(gen_finalized):
    for leg in ('fl_hip_link', 'fr_hip_link', 'rl_hip_link', 'rr_hip_link'):
        body = gen_finalized.mj_xml_tree.xpath(f'//body[@name="{leg}"]')
        assert body, f'Body "{leg}" not found'
        assert body[0].get('childclass') == 'robot_leg', \
            f'childclass="robot_leg" should be set on body "{leg}"'


def test_finalize_setattribute_tag_removed(gen_finalized):
    mujoco_root = gen_finalized.mj_xml_tree.xpath('/mujoco')[0]
    setattrs = mujoco_root.findall('setattribute')
    assert not setattrs, '<setattribute> tags should be removed from the root after finalization'


# ---------------------------------------------------------------------------
# _finalize_xml: <q_init> processing
# ---------------------------------------------------------------------------

def test_finalize_q_init_populates_dict(gen_finalized):
    assert len(gen_finalized.q_init) > 0, 'q_init dict should be populated after finalization'
    assert 'fl_hip' in gen_finalized.q_init
    assert pytest.approx(gen_finalized.q_init['fl_hip'], abs=1e-6) == 0.15


def test_finalize_q_init_tag_removed(gen_finalized):
    mujoco_root = gen_finalized.mj_xml_tree.xpath('/mujoco')[0]
    q_inits = mujoco_root.findall('q_init')
    assert not q_inits, '<q_init> tags should be removed from the root after finalization'


# ---------------------------------------------------------------------------
# generate_mjcf_string
# ---------------------------------------------------------------------------

def test_generate_mjcf_string_returns_string(gen_with_config):
    xml_str = gen_with_config.generate_mjcf_string()
    assert isinstance(xml_str, str)
    assert len(xml_str) > 0


def test_generated_xml_is_valid(gen_with_config):
    xml_str = gen_with_config.generate_mjcf_string()
    # Should parse without error
    tree = etree.fromstring(xml_str.encode())
    assert tree is not None


def test_generated_xml_loadable_by_mujoco(gen_with_config, urdf_str):
    """Full pipeline: URDF -> merge config -> generate -> load in MuJoCo."""
    # Create a fresh generator to avoid double-finalize issues
    g = MjcfGenerator(name='quadruped_mj_test', urdf_str=urdf_str)
    g.merge_xml(CONFIG_XML_PATH.read_text())
    xml_str = g.generate_mjcf_string()
    model = mujoco.MjModel.from_xml_string(xml_str)
    assert model is not None
    assert model.njnt > 0


# ---------------------------------------------------------------------------
# MjModel: actuator gains
# ---------------------------------------------------------------------------

@pytest.fixture(scope='module')
def mj_model(urdf_str):
    """Fully generated and loaded MjModel, created once per module."""
    g = MjcfGenerator(name='quadruped_gains_test', urdf_str=urdf_str)
    g.merge_xml(CONFIG_XML_PATH.read_text())
    xml_str = g.generate_mjcf_string()
    return mujoco.MjModel.from_xml_string(xml_str)


def test_actuator_count(mj_model):
    # config.xml defines 8 position actuators (hip + knee for each of 4 legs)
    assert mj_model.nu == 8


def test_actuator_names_present(mj_model):
    expected = ['fl_hip', 'fl_knee', 'fr_hip', 'fr_knee',
                'rl_hip', 'rl_knee', 'rr_hip', 'rr_knee']
    actual = [mujoco.mj_id2name(mj_model, mujoco.mjtObj.mjOBJ_ACTUATOR, i)
              for i in range(mj_model.nu)]
    for name in expected:
        assert name in actual, f'Actuator "{name}" not found in model'


def test_actuator_kp_gain(mj_model):
    """Position actuator gain (kp) should be 200 for robot_leg class."""
    # In MuJoCo position actuators: gainprm[0] = kp
    kp_expected = 200.0
    for i in range(mj_model.nu):
        kp = mj_model.actuator_gainprm[i, 0]
        assert pytest.approx(kp, rel=1e-3) == kp_expected, \
            f'Actuator {i} kp={kp}, expected {kp_expected}'


def test_actuator_kv_damping(mj_model):
    """Velocity damping (kv) should be 10 for robot_leg class.
    For MuJoCo position actuators, biasprm = [-kp, 0, -kv]."""
    kv_expected = 10.0
    for i in range(mj_model.nu):
        kv = -mj_model.actuator_biasprm[i, 2]
        assert pytest.approx(kv, rel=1e-3) == kv_expected, \
            f'Actuator {i} kv={kv}, expected {kv_expected}'


# ---------------------------------------------------------------------------
# MjModel: sensors
# ---------------------------------------------------------------------------

def test_sensor_count(mj_model):
    # config.xml defines 2 sensors: accelerometer + gyro
    assert mj_model.nsensor == 2


def test_sensor_names(mj_model):
    expected = ['base_link_acc', 'base_link_gyro']
    actual = [mujoco.mj_id2name(mj_model, mujoco.mjtObj.mjOBJ_SENSOR, i)
              for i in range(mj_model.nsensor)]
    assert actual == expected


def test_sensor_types(mj_model):
    # accelerometer = 7, gyro = 8 in mjtSensor
    assert mj_model.sensor_type[0] == mujoco.mjtSensor.mjSENS_ACCELEROMETER
    assert mj_model.sensor_type[1] == mujoco.mjtSensor.mjSENS_GYRO



# ---------------------------------------------------------------------------
# Geom groups of the URDF import
# ---------------------------------------------------------------------------

def _is_visual(model, geom_id):
    return model.geom_contype[geom_id] == 0 and model.geom_conaffinity[geom_id] == 0


def test_urdf_visual_geoms_in_group_0_collision_geoms_in_group_1(urdf_str):
    gen = MjcfGenerator(name='quadruped', urdf_str=urdf_str)
    model = mujoco.MjModel.from_xml_string(gen.generate_mjcf_string())
    visual = [_is_visual(model, i) for i in range(model.ngeom)]
    assert any(visual) and not all(visual)
    for i, is_visual in enumerate(visual):
        assert model.geom_group[i] == (0 if is_visual else 1), f'geom {i}'


def test_urdf_collision_only_link_in_group_0(urdf_str):
    tree = etree.fromstring(urdf_str.encode())
    link = tree.xpath('//link[@name="fl_foot_link"]')[0]
    link.remove(link.find('visual'))
    gen = MjcfGenerator(name='quadruped', urdf_str=etree.tostring(tree).decode())
    model = mujoco.MjModel.from_xml_string(gen.generate_mjcf_string())
    body_id = model.body('fl_foot_link').id
    geoms = [i for i in range(model.ngeom) if model.geom_bodyid[i] == body_id]
    assert geoms
    for i in geoms:
        assert not _is_visual(model, i)
        assert model.geom_group[i] == 0


def test_urdf_geom_groups_keep_collision_settings(urdf_str):
    gen = MjcfGenerator(name='quadruped', urdf_str=urdf_str)
    model = mujoco.MjModel.from_xml_string(gen.generate_mjcf_string())
    imported = mujoco.MjModel.from_xml_path(gen.mj_urdf_path)
    assert model.geom_contype.tolist() == imported.geom_contype.tolist()
    assert model.geom_conaffinity.tolist() == imported.geom_conaffinity.tolist()


def test_unused_sdf_asset_removed_without_changing_physics(gen):
    import numpy as np
    gen.merge_xml('''<mujoco>
      <extension><plugin plugin="mujoco.sdf.torus">
        <instance name="unused"><config key="radius1" value=".1"/>
          <config key="radius2" value=".02"/></instance>
      </plugin></extension>
      <asset><mesh name="unused"><plugin instance="unused"/></mesh></asset>
    </mujoco>''')
    before = mujoco.MjModel.from_xml_string(etree.tostring(gen.mj_xml_tree).decode())
    after = mujoco.MjModel.from_xml_string(gen.generate_mjcf_string())
    assert before.nplugin == 1 and after.nplugin == 0
    assert (after.nq, after.nv, after.ngeom) == (before.nq, before.nv, before.ngeom)
    before_data, after_data = mujoco.MjData(before), mujoco.MjData(after)
    for _ in range(10):
        mujoco.mj_step(before, before_data)
        mujoco.mj_step(after, after_data)
    np.testing.assert_array_equal(after_data.qpos, before_data.qpos)
    np.testing.assert_array_equal(after_data.qvel, before_data.qvel)


@pytest.mark.parametrize('reference', [
    '<worldbody><geom mesh="kept" type="mesh"/></worldbody>',
    '<default><geom mesh="kept"/></default>',
    '<include file="other.xml"/>',
])
def test_sdf_cleanup_keeps_potentially_referenced_assets(gen, reference):
    gen.merge_xml('''<mujoco><extension><plugin plugin="mujoco.sdf.torus">
      <instance name="kept"/></plugin></extension>
      <asset><mesh name="kept"><plugin instance="kept"/></mesh></asset>
    </mujoco>''')
    gen.merge_xml('<mujoco>' + reference + '</mujoco>')
    gen._finalize_xml()
    assert gen.mj_xml_tree.xpath('./asset/mesh[@name="kept"]')
    assert gen.mj_xml_tree.xpath('./extension/plugin/instance[@name="kept"]')


def test_sdf_cleanup_keeps_instance_used_by_geom(gen):
    gen.merge_xml('''<mujoco><extension><plugin plugin="mujoco.sdf.torus">
      <instance name="kept"/></plugin></extension>
      <asset><mesh name="unused"><plugin instance="kept"/></mesh></asset>
      <worldbody><geom type="sdf"><plugin instance="kept"/></geom></worldbody>
    </mujoco>''')
    gen._finalize_xml()
    assert not gen.mj_xml_tree.xpath('./asset/mesh[@name="unused"]')
    assert gen.mj_xml_tree.xpath('./extension/plugin/instance[@name="kept"]')


def test_generation_without_package_uris_needs_no_ros():
    # ament_index_python is needed only to resolve package:// URIs
    script = f'''
import sys
sys.modules["ament_index_python"] = None
from xbot2_py_mujoco.mjcf_tools import MjcfGenerator
gen = MjcfGenerator(name="robot", urdf_str="""<robot name="robot"><link name="base"/></robot>""")
gen.merge_xml("<mujoco><worldbody/></mujoco>")
gen.generate_mjcf_string()
'''
    import subprocess, sys
    result = subprocess.run([sys.executable, '-c', script], capture_output=True, text=True)
    assert result.returncode == 0, result.stderr


# ---------------------------------------------------------------------------
# Meshes MuJoCo cannot load, file:// URIs
# ---------------------------------------------------------------------------

def _mesh_urdf(visual_uri, collision_uri):
    return f'''<robot name="r">
      <link name="base">
        <inertial><mass value="1"/><inertia ixx="1" iyy="1" izz="1" ixy="0" ixz="0" iyz="0"/></inertial>
        <visual><geometry><mesh filename="{visual_uri}"/></geometry></visual>
        <collision><geometry><mesh filename="{collision_uri}"/></geometry></collision>
      </link>
    </robot>'''


@pytest.fixture
def box_obj(tmp_path):
    """A unit box OBJ, and a .dae beside it with the same stem."""
    obj = tmp_path / 'box.obj'
    vertices = [f'v {x} {y} {z}' for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]
    faces = ['f 1 2 4 3', 'f 5 7 8 6', 'f 1 5 6 2', 'f 3 4 8 7', 'f 1 3 7 5', 'f 2 6 8 4']
    obj.write_text('\n'.join(vertices + faces) + '\n')
    (tmp_path / 'box.dae').write_text('<COLLADA/>')
    return obj


def test_dae_with_loadable_sibling_uses_it(box_obj, tmp_path):
    dae = box_obj.with_suffix('.dae')
    gen = MjcfGenerator(name='mesh_sibling', urdf_str=_mesh_urdf(f'file://{dae}', f'file://{dae}'),
                        output_dir=str(tmp_path / 'out'))
    model = mujoco.MjModel.from_xml_string(gen.generate_mjcf_string())
    assert model.nmesh == 2 and model.ngeom == 2


def test_mesh_without_loadable_sibling_drops_its_element(box_obj, tmp_path):
    lonely = tmp_path / 'lonely.dae'
    lonely.write_text('<COLLADA/>')
    gen = MjcfGenerator(name='mesh_dropped', urdf_str=_mesh_urdf(f'file://{lonely}', str(box_obj)),
                        output_dir=str(tmp_path / 'out'))
    model = mujoco.MjModel.from_xml_string(gen.generate_mjcf_string())
    assert model.ngeom == 1  # the collision box only


def test_zero_size_primitive_drops_its_element(box_obj, tmp_path):
    urdf = _mesh_urdf(str(box_obj), str(box_obj)).replace(
        '</link>', '<collision><geometry><sphere radius="0"/></geometry></collision></link>')
    gen = MjcfGenerator(name='degenerate', urdf_str=urdf, output_dir=str(tmp_path / 'out'))
    model = mujoco.MjModel.from_xml_string(gen.generate_mjcf_string())
    assert model.ngeom == 2  # the two meshes only
