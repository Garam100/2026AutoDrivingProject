"""Prepare ROS2 launch copies that run the race EKF with LiDAR velocity."""

import argparse
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml

from .topics import PF_DETECTIONS_TOPIC, PF_SCAN_TOPIC


# stage_localization 함수는 Kimwoo666 담당
def stage_localization(launch, stack, output):
    """Keep the stock localization chain and override only the EKF velocity input."""
    stack = stack.resolve(strict=True)
    output = output.resolve(strict=True)
    packages = stack / 'install'
    localization = (packages / 'frenet_odom_republisher/share/frenet_odom_republisher'
                    / 'launch/frenet_odom_republisher_launch.xml')
    ekf_config = packages / 'state_estimation/share/state_estimation/config/ekf_sim.yaml'
    if not ekf_config.is_file():
        raise FileNotFoundError(ekf_config)

    sim_config = packages / 'stack_master/share/stack_master/config/SIM/sim.yaml'
    with sim_config.open() as stream:
        bridge = next(node['ros__parameters'] for node in yaml.safe_load(stream).values()
                      if 'scan_distance_to_base_link' in node.get('ros__parameters', {}))

    state = ET.parse(localization)
    root = state.getroot()
    (original_ekf,) = [node for node in root.findall('include')
                       if node.get('file', '').endswith('/ekf_launch.py')]
    ekf = ET.Element('node', pkg='robot_localization', exec='ekf_node',
                     name='ekf_filter_node', output='screen')
    ET.SubElement(ekf, 'param', {'from': str(ekf_config)})
    ET.SubElement(ekf, 'param', name='odom0', value='/sensor_speed/odom')
    ET.SubElement(ekf, 'remap', {'from': '/odometry/filtered', 'to': '/early_fusion/odom'})
    index = list(root).index(original_ekf)
    root.remove(original_ekf)
    root.insert(index, ekf)

    (include,) = [node for node in launch.getroot().iter('include')
                  if node.get('file', '').endswith('/frenet_odom_republisher_launch.xml')]
    staged = output / 'sensor-speed-localization.launch.xml'
    with staged.open('xb') as stream:
        state.write(stream, encoding='utf-8')
    include.set('file', str(staged))
    (pose_source,) = [arg for arg in include.findall('arg') if arg.get('name') == 'pose_source']
    pose_source.set('value', 'pf')

    return float(bridge['scan_distance_to_base_link'])


# stage_detector 함수는 Kimwoo666 담당
def stage_detector(stack, output):
    source = stack / 'install/perception_cpp/share/perception_cpp/launch/perception_launch.xml'
    launch = ET.parse(source)
    (detector,) = [node for node in launch.getroot().iter('node')
                   if node.get('pkg') == 'perception_cpp' and node.get('exec') == 'detect']
    ET.SubElement(detector, 'remap', {'from': '/scan', 'to': PF_SCAN_TOPIC})
    ET.SubElement(detector, 'remap', {'from': '/perception/detection/raw_obstacles',
                                    'to': PF_DETECTIONS_TOPIC})
    with (output / 'pf-detector.launch.xml').open('xb') as stream:
        launch.write(stream, encoding='utf-8')


# main 함수는 Kimwoo666 담당
def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path, help='empty directory for generated launch files')
    parser.add_argument('--stack', type=Path, default=Path('/home/misys/forza_ws/race_stack'))
    args = parser.parse_args()

    base = args.stack / 'install/stack_master/share/stack_master/launch/base_system_launch.xml'
    launch = ET.parse(base)
    args.output.mkdir(parents=True, exist_ok=True)
    if any(args.output.iterdir()):
        parser.error('output directory must be empty')
    laser_offset = stage_localization(launch, args.stack, args.output)
    stage_detector(args.stack, args.output)
    (args.output / 'laser-offset.txt').write_text(f'{laser_offset}\n', encoding='utf-8')
    with (args.output / 'sensor-speed.launch.xml').open('xb') as stream:
        launch.write(stream, encoding='utf-8')


if __name__ == '__main__':
    main()
