import os
import yaml
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node


# このPCはUSBハブの不具合でカメラが再列挙され、/dev/videoN の番号が起動のたびに変わる。
# usb_cam 0.8.1 は utils.hpp の available_devices() で /sys/class/video4linux/* を走査し、
# uevent の DEVNAME から組み立てた実体の /dev/videoN しか受け付けないため、
# /dev/v4l/by-id/... のシンボリックリンクを渡しても弾かれる(番号を固定できない)。
# そのため launch 時に sysfs をカメラ名で引いて実体パスを解決し、パラメータで上書きする。
V4L_SYSFS_DIR = '/sys/class/video4linux'


def resolve_video_device(name_matches):
    """カメラ名から Video Capture ノードの /dev/videoN を解決する。

    name_matches は文字列1つか文字列のリスト。リストなら先頭から順に探し、
    最初に見つかったカメラを使う(複数のカメラを使い分けるため)。
    同一カメラは複数の videoN を持つ(UVC では index=0 が Video Capture、
    index=1 が Metadata Capture)。Metadata 側を掴むと開けないので index=0 に限定する。
    見つからなければ (None, None) を返す。見つかれば (/dev/videoN, 一致した名前) を返す。
    """
    if not name_matches:
        return None, None
    if isinstance(name_matches, str):
        name_matches = [name_matches]

    def video_num(entry):
        try:
            return int(entry[len('video'):])
        except ValueError:
            return -1

    try:
        entries = os.listdir(V4L_SYSFS_DIR)
    except OSError:
        return None, None

    capture_nodes = []
    for entry in sorted((e for e in entries if e.startswith('video')), key=video_num):
        try:
            with open(os.path.join(V4L_SYSFS_DIR, entry, 'name')) as f:
                name = f.read().strip()
            with open(os.path.join(V4L_SYSFS_DIR, entry, 'index')) as f:
                index = int(f.read().strip())
        except (OSError, ValueError):
            continue
        if index == 0:
            capture_nodes.append((entry, name))

    for name_match in name_matches:
        for entry, name in capture_nodes:
            if name_match in name:
                return os.path.join('/dev', entry), name_match
    return None, None


def generate_launch_description():
    package_share_dir = get_package_share_directory('icart_driver')

    main_param_path = os.path.join(package_share_dir, 'config', 'main_param.yaml')
    ypspur_param_path = os.path.join(package_share_dir, 'config', 'ypspur.param')

    # ypspurコーディネータの起動コマンドの作成
    script_path = os.path.join(package_share_dir, 'scripts', 'ypspur_coordinator')
    ypspur_coordinator = ExecuteProcess(
        cmd=[script_path, ypspur_param_path],
        shell=True
    )

    with open(main_param_path, 'r') as file:
        all_params = yaml.safe_load(file)
    launch_params = all_params['launch']['ros__parameters']
    camera_params = all_params.get('v4l2_camera', {}).get('ros__parameters', {})

    main_exec_node = Node(
        package='icart_driver',
        executable='icart_driver_main',
        parameters=[main_param_path],
        output='screen'
    )

    # カメラのデバイスパスを決める。優先順位は次の通り。
    #
    #  1. yaml の video_device が実在するならそれをそのまま使う(上書きしない)。
    #     udev の固定シンボリックリンク(/dev/sensors/ornebox-cam)を想定している。
    #     固定名なら再列挙後も同じパスを指すので、下の respawn による自動復帰が成立する。
    #  2. 実在しない場合(udevルール未導入など)は、カメラ名から実体の /dev/videoN を
    #     起動時に解決して上書きする。ただし解決結果は起動時点のスナップショットなので、
    #     走行中に再列挙されると respawn しても復帰できない(launch のやり直しが必要)。
    # main_param.yaml の v4l2_camera セクションに video_device を書いてしまうと、
    # ノード名指定の方が launch からの `/**:` 上書きより優先されて自動解決が無効になる。
    # 事故防止のため、書かれていたら明示的に警告する。
    if 'video_device' in camera_params:
        print('[icart_drive.launch] camera: WARNING - main_param.yaml の v4l2_camera に '
              'video_device があります。launch.camera_device より優先され自動解決が効きません。')

    camera_overrides = {}
    configured_device = launch_params.get('camera_device')
    if configured_device and os.path.exists(configured_device):
        camera_overrides['video_device'] = configured_device
        print('[icart_drive.launch] camera: using {}'.format(configured_device))
    else:
        resolved_video_device, matched_name = resolve_video_device(
            launch_params.get('camera_name_match'))
        if resolved_video_device:
            camera_overrides['video_device'] = resolved_video_device
            print('[icart_drive.launch] camera: {} not present, resolved "{}" -> {}'.format(
                configured_device, matched_name, resolved_video_device))
            print('[icart_drive.launch] camera: WARNING - 実体パスに解決したため、'
                  '走行中に再列挙されると復帰できません。udev ルールの導入を推奨します。')
        else:
            raise RuntimeError(
                'カメラが見つかりません。camera_device={} は存在せず、'
                'camera_name_match="{}" に一致する Video Capture デバイスもありません。'
                '`cat /sys/class/video4linux/video*/name` で確認してください。'.format(
                    configured_device, launch_params.get('camera_name_match')))

    # ドライバは v4l2_camera を使う(usb_cam から乗り換えた理由は main_param.yaml のコメント参照)。
    # ノード名は main_param.yaml の `v4l2_camera:` セクションと一致させる必要がある。
    # respawn: このPCはUSB再列挙でカメラが落ちるため、自動で起動し直す。
    #          固定シンボリックリンク経由のときだけ意味がある(上のコメント参照)。
    camera_node = Node(
        package='v4l2_camera',
        executable='v4l2_camera_node',
        name='v4l2_camera',
        parameters=[main_param_path, camera_overrides],
        output='screen',
        respawn=True,
        respawn_delay=2.0
    )

    # 露出の自動調整。v4l2_camera の exposure_absolute / gain を路面の明るさで動かす。
    # カメラ内蔵の自動露出は点滅と逆光で使えないため(scripts/camera_auto_exposure.py 参照)。
    auto_exposure_node = Node(
        package='icart_driver',
        executable='camera_auto_exposure.py',
        name='camera_auto_exposure',
        parameters=[main_param_path],
        output='screen',
        respawn=True,
        respawn_delay=2.0
    )

    # コントローラーの起動コマンドの作成
    controller_launch_path = os.path.join(
        get_package_share_directory('controller'),
        'launch',
        'controller.launch.py'
    )
    controller_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(controller_launch_path),
        launch_arguments={
            'param_file': main_param_path,
        }.items(),
    )
    # 起動エンティティクラスの作成
    launch_description = LaunchDescription()

    # 起動の追加
    if launch_params.get('joy', True):
        launch_description.add_entity(controller_launch)
    # 'usb_cam' はカメラを起動するかどうかのフラグ。ドライバは v4l2_camera に変わったが、
    # 既存の設定ファイル/手順との互換のためキー名は残してある。
    if launch_params.get('usb_cam', True):
        launch_description.add_entity(camera_node)
        if launch_params.get('auto_exposure', True):
            launch_description.add_entity(auto_exposure_node)
    if launch_params.get('planner', True):
        # ml_plannerの起動コマンドの作成（planner有効時のみ share directory を解決する）
        planner_launch_path = os.path.join(
            get_package_share_directory('ml_planner'),
            'launch',
            'planner.launch.py'
        )
        planner_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(planner_launch_path),
            launch_arguments={
                'param_file': main_param_path,
            }.items(),
        )
        launch_description.add_entity(planner_launch)
    
    launch_description.add_entity(ypspur_coordinator)
    launch_description.add_entity(main_exec_node)

    return launch_description
