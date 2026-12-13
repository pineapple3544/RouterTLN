"""Representative Humble graph snapshots for offline validation."""

# scan_observations 함수는 KN_Yeon 담당 (Git 이력 기준)
def scan_observations():
    return dict(poses=[[1., 6.082, -10.535]], start_heading=-1.7291,
                noisy_scan_frames=20, reason='ten_laps', pose_source='scan_matching',
                ros_graph=[dict(drive_publishers=['el_native_controller'],scan_publishers=['eval_lidar_noise'],
                    external_trial_observer=dict(subscribed=['/drive','/sim/lap_count','/scan','/evaluation/scan_noise']),
                    eval_lidar_noise=dict(subscribed=['/scan']),
                    el_native_controller=dict(subscribed=['/evaluation/scan_noise','/parameter_events']))
                    for _ in range(3)])


# display_observations 함수는 KN_Yeon 담당 (Git 이력 기준)
def display_observations(name='rviz'):
    obs = scan_observations()
    for graph in obs['ros_graph']:
        graph[name] = dict(subscribed=['/el/lidar_view', '/map', '/map_updates', '/parameter_events'])
        graph['transform_listener_impl_1'] = dict(
            subscribed=['/el/display_tf', '/el/display_tf_static', '/parameter_events'])
        graph['display_publishers'] = {
            '/map': ['map_server'], '/el/lidar_view': ['el_native_controller'],
            '/el/display_tf': [], '/el/display_tf_static': []}
    return obs
