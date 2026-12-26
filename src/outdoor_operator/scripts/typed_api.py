"""Strongly typed Foxglove API; all motion operations delegate to a single Manager."""
import base64
import hashlib
import json
import math
from pathlib import Path

import numpy as np
from nav_msgs.msg import OccupancyGrid
from outdoor_operator import srv
from contracts import validate_road_graph
from gps_points_store import decode_note
from map_store import within, read_grid, save_grid, map_pcd, _regular, MAX_STREAM_PCD_BYTES


def yaw_of(q):
    values = (q.x, q.y, q.z, q.w)
    if not all(math.isfinite(v) for v in values) or abs(q.x) > 1e-6 or abs(q.y) > 1e-6:
        raise ValueError('Only finite planar quaternions are supported')
    norm = math.hypot(q.z, q.w)
    if norm < 1e-6:
        raise ValueError('Invalid orientation')
    z, w = q.z/norm, q.w/norm
    return math.atan2(2*z*w, 1-2*z*z)


class TypedAPI:
    def __init__(self, manager):
        self.m = manager
        definitions = [
            (srv.ManagerStatus, 'get_status', self.status),
            (srv.ListMaps, 'list_maps', self.list_maps),
            (srv.StartMode, 'start_mode', self.start),
            (srv.StopMode, 'stop_mode', self.stop),
            (srv.SetInitialPose, 'set_initial_pose', self.initial),
            (srv.SendGoal, 'send_goal', self.goal),
            (srv.SendGpsGoal, 'send_gps_goal', self.gps),
            (srv.SendGpsTask, 'send_gps_task', self.gps_task),
            (srv.GpsPoints, 'gps_points', self.gps_points),
            (srv.StartAreaSearch, 'start_area_search', self.area),
            (srv.CancelTask, 'cancel_task', self.cancel),
            (srv.SaveMap, 'save_map', self.save_map),
            (srv.LoadEditableMap, 'load_editable_map', self.load_grid),
            (srv.SaveEditableMap, 'save_editable_map', self.save_grid),
            (srv.LoadRoadNetwork, 'load_road_network', self.load_road),
            (srv.SaveRoadNetwork, 'save_road_network', self.save_road),
            (srv.EditRoadNetwork, 'edit_road_network', self.edit_road),
            (srv.PreviewMap, 'preview_map', self.preview),
        ]
        self.services = [manager.create_service(kind, 'manager/'+name, self.wrap(fn))
                         for kind, name, fn in definitions]

    def wrap(self, fn):
        def invoke(request, response):
            try:
                fn(request, response)
                response.success = True
                if not response.message:
                    response.message = 'Request accepted; check manager status for completion'
            except Exception as exc:
                response.success = False
                response.message = str(exc)
            return response
        return invoke

    def path(self, value, exists=True):
        if any(part.startswith('.') for part in Path(value).parts):
            raise ValueError('Hidden paths and parent traversal are not supported')
        path = within(self.m.workspace, value)
        path.relative_to(self.m.root)
        if exists and not path.exists():
            raise ValueError('Map path does not exist')
        return path

    def rel(self, path):
        return path.relative_to(self.m.root).as_posix()

    def project_rel(self, path):
        return path.relative_to(self.m.workspace).as_posix()

    def directory(self, value):
        path = self.path(value)
        if not path.is_dir():
            raise ValueError('Select a map directory')
        return path

    def selected_file(self, directory, value):
        if not value:
            return ''
        p = self.path(value)
        p.relative_to(directory)
        return p.relative_to(directory).as_posix()

    def status(self, req, res):
        st = self.m.status()
        res.active_mode = st['mode']
        res.mode_running = st['running']
        res.launch_pid = st['launch_pid']
        res.localization_status = st['backend_state']
        res.initial_pose_ready = st['initial_pose_ready']
        res.project_root = str(self.m.workspace)
        res.status_json = json.dumps(st, allow_nan=False)

    def list_maps(self, req, res):
        d = self.directory(req.relative_directory or self.project_rel(self.m.root))
        res.current_directory = self.project_rel(d)
        dirs, pcd, tomo, yaml_files = [], [], [], []
        for entry in sorted(d.iterdir(), key=lambda p: p.name.casefold()):
            if entry.name.startswith('.') or entry.is_symlink():
                continue
            if entry.is_dir():
                dirs.append(entry.name)
            elif entry.is_file():
                if entry.suffix.lower() == '.pcd':
                    pcd.append(entry.name)
                elif entry.suffix == '.pickle':
                    tomo.append(entry.name)
                elif entry.suffix in ('.yaml', '.yml'):
                    yaml_files.append(entry.name)
            if len(dirs)+len(pcd)+len(tomo)+len(yaml_files) > 2000:
                raise ValueError('Directory listing exceeds 2000 entries')
        res.directories, res.pcd_files, res.tomogram_files, res.yaml_files = dirs, pcd, tomo, yaml_files

    def start(self, req, res):
        args = dict(mode=req.mode, source=req.map_source or 'auto', area_search=req.enable_area_search,
                    pcd_only=req.pcd_only)
        if req.mode == 'network_nav' or (req.mode == 'gps_navigation' and req.global_planner_mode == 'road'):
            d = self.directory(req.map_directory)
            args.update(directory=self.rel(d), global_planner_mode=req.global_planner_mode or 'omni',
                        pcd=self.selected_file(d, req.pcd_path),
                        tomogram=self.selected_file(d, req.tomogram_path) if req.mode == 'network_nav' else '')
        elif req.mode == 'lidar_mapping':
            args['output'] = self.rel(self.path(req.map_output_dir, False))
            if req.old_map_path:
                pcd = self.path(req.old_map_path)
                args.update(directory=self.rel(pcd.parent), pcd=pcd.name)
        result = self.m.start(args)
        res.active_mode, res.launch_pid = self.m.mode, result['pid']

    def stop(self, req, res):
        if req.confirm_discard:
            self.m.stop(True)
        elif self.m.mode == 'lidar_mapping' and not req.save_mapping:
            raise ValueError('Confirm stopping without saving')
        else:
            self.m.stop(False)

    def pose_args(self, stamped, directory):
        if stamped.header.frame_id != self.m.frame:
            raise ValueError('Pose frame must match robot map frame')
        p = stamped.pose
        values = (p.position.x, p.position.y, p.position.z)
        if not all(math.isfinite(v) for v in values):
            raise ValueError('Invalid pose coordinates')
        return dict(directory=self.rel(self.directory(directory)) if directory else '',
                    x=values[0], y=values[1], z=values[2],
                    yaw_deg=math.degrees(yaw_of(p.orientation)))

    def confirmed(self, req):
        if not req.confirmed:
            raise ValueError('Explicit operator confirmation required')

    def check_selected_pcd(self, req):
        if self.m.source in ('pcd', 'gps_road') and self.m.expected_map is not None:
            if req.pcd_path and self.path(req.pcd_path) != self.m.expected_map:
                raise ValueError('Selected PCD differs from active localization map')

    def initial(self, req, res):
        from geometry_msgs.msg import PoseStamped
        self.confirmed(req)
        self.check_selected_pcd(req)
        pose = PoseStamped(header=req.pose.header, pose=req.pose.pose.pose)
        self.m.request_pose(self.pose_args(pose, req.relative_directory), True)

    def goal(self, req, res):
        self.confirmed(req)
        self.check_selected_pcd(req)
        data = self.m.request_pose(self.pose_args(req.goal, req.relative_directory), False)
        res.request_id = data['task_id']

    def gps(self, req, res):
        self.confirmed(req)
        self.m.request_gps(dict(latitude=req.latitude, longitude=req.longitude, altitude=req.altitude))

    def gps_task(self, req, res):
        self.confirmed(req)
        res.task_id = self.m.request_gps_task(req.task_type, list(req.waypoints))['task_id']

    def gps_points(self, req, res):
        if req.operation not in ('load', 'create_folder', 'create_json', 'create', 'update', 'delete'):
            raise ValueError('未知的 GPS 点操作')
        if req.operation != 'load' and not self.m.edit:
            raise ValueError('未启用 allow_map_write')
        paths = json.loads(req.path_json) if req.path_json else {}
        if not isinstance(paths, dict) or any(not isinstance(v, str) for v in paths.values()):
            raise ValueError('Invalid GPS path JSON')
        d = self.directory(paths.get('directory', req.relative_directory))
        res.point_id = self.m.gps_points.operate(
            d, req.operation, req.point_id, req.latitude, req.longitude,
            req.altitude, decode_note(req.note, req.note_json), paths.get('folder_name', req.folder_name), paths.get('filename', req.filename))
        res.state_json = json.dumps(self.m.gps_points.state(), ensure_ascii=True, allow_nan=False)
        res.message = {'load':'已加载 GPS 点文件夹','create_folder':'已新建 GPS 点文件夹',
                       'create_json':'已新建 GPS 点 JSON','create':'已保存新 GPS 点','update':'已修改 GPS 点','delete':'已删除 GPS 点'}[req.operation]

    def area(self, req, res):
        self.confirmed(req)
        data = self.m.request_area(dict(x=req.center_x, y=req.center_y, length=req.length_m,
                                       width=req.width_m, yaw_deg=req.yaw_deg))
        res.task_id = data['task_id']

    def cancel(self, req, res):
        self.m.require_control()
        self.m.cancel()

    def save_map(self, req, res):
        self.m.require_control()
        self.m.require_running()
        self.m.save(False)

    def require_edit(self):
        self.m.require_idle()
        if not self.m.edit or self.m.running() or self.m.external_navigation():
            raise ValueError('Map writing requires idle navigation and robot-side permission')

    def load_grid(self, req, res):
        self.m.require_idle()
        d = self.directory(req.relative_directory)
        data = read_grid(self.m.root, self.rel(d))
        width, height = data['width'], data['height']
        pixels = np.frombuffer(base64.b64decode(data['cells']), np.uint8).reshape(height,width)[::-1]
        mask = np.frombuffer(base64.b64decode(data['mask']), np.uint8).reshape(height,width)[::-1]
        grid = OccupancyGrid()
        grid.header.frame_id = self.m.frame
        grid.header.stamp = self.m.get_clock().now().to_msg()
        grid.info.width, grid.info.height, grid.info.resolution = width, height, data['resolution']
        grid.info.origin.position.x, grid.info.origin.position.y = data['origin'][:2]
        grid.info.origin.orientation.z = math.sin(data['origin'][2]/2)
        grid.info.origin.orientation.w = math.cos(data['origin'][2]/2)
        grid.data = np.where(pixels==255, -1, pixels.astype(np.int16)).astype(np.int8).ravel().tolist()
        res.map = grid
        res.keepout_mask = np.where(mask==1, 0, 255).astype(np.uint8).ravel().tolist()
        res.yaml_text, res.revision = data['yaml_text'], data['revision']

    def save_grid(self, req, res):
        self.require_edit()
        d = self.directory(req.relative_directory)
        src = read_grid(self.m.root, self.rel(d))
        if req.revision != src['revision']:
            raise ValueError('Source map changed; reload')
        grid = req.map
        w,h = grid.info.width,grid.info.height
        if (grid.header.frame_id != self.m.frame or (w,h)!=(src['width'],src['height'])
                or not math.isfinite(grid.info.resolution)
                or abs(grid.info.resolution-src['resolution']) > 1e-6):
            raise ValueError('Edited grid frame, shape or resolution mismatch')
        count=w*h
        if len(grid.data)!=count or len(req.keepout_mask)!=count:
            raise ValueError('Invalid raster or keepout size')
        cells=np.asarray(grid.data,dtype=np.int16)
        mask=np.asarray(req.keepout_mask,dtype=np.uint8)
        if not np.isin(cells, [-1,0,100]).all() or not np.isin(mask,[0,255]).all():
            raise ValueError('Invalid edited raster values')
        origin=grid.info.origin
        if abs(origin.position.z)>1e-6 or not all(math.isfinite(v) for v in (origin.position.x,origin.position.y,origin.position.z)):
            raise ValueError('Only finite planar map origin is supported')
        new_origin=[origin.position.x,origin.position.y,yaw_of(origin.orientation)]
        graph_json=req.graph_json
        if graph_json and validate_road_graph(graph_json)['frame_id']!=self.m.frame:
            raise ValueError('Road graph frame mismatch')
        cells=np.where(cells==-1,255,cells).astype(np.uint8).reshape(h,w)[::-1]
        mask=(mask==0).astype(np.uint8).reshape(h,w)[::-1]
        result=save_grid(self.m.root,self.rel(d),req.revision,
                         base64.b64encode(cells.tobytes()).decode(),
                         base64.b64encode(mask.tobytes()).decode(),req.output_name,
                         origin=new_origin,graph_json=graph_json)
        res.saved_relative_directory=self.project_rel(self.m.root/result['directory'])
        res.message='New map saved. PCD copied: '+str(result['pcd_copied'])+'; tomogram not copied'

    def load_road(self, req, res):
        d = self.directory(req.relative_directory)
        road = self.m.road_network
        road.load(d)
        graph = road.editor.graph
        res.graph_json = json.dumps(graph.to_json(self.m.frame),ensure_ascii=False,allow_nan=False)
        res.revision = hashlib.sha256(road.editor.saved.encode()).hexdigest()
        res.message = '路网已加载'

    def save_road(self, req, res):
        if not self.m.edit:
            raise ValueError('Map writing requires allow_map_write')
        d = self.directory(req.relative_directory)
        road = self.m.road_network
        if road.editor.directory != d:
            raise ValueError('Selected road draft does not match directory')
        # Authoritative backend draft; never pretend to save an old client's payload.
        if req.graph_json:
            raise ValueError('Road saving now uses the backend draft; update the operator extension')
        road.editor.save()
        road.publish()
        res.message = '已保存 net.yaml'

    def edit_road(self, req, res):
        d = self.directory(req.relative_directory)
        road = self.m.road_network
        editor = road.editor
        if editor.directory != d:
            raise ValueError('Selected road draft does not match directory')
        if req.operation == 'discard':
            road.load(d,discard=True)
        else:
            editor.require_graph()
            if req.operation == 'set_mode':
                editor.set_mode(req.mode)
            elif req.operation == 'clear_selection':
                editor.selected = None
            elif req.operation == 'select_marker':
                road.select_marker(req.marker_id)
            elif req.operation == 'select_reference_node':
                # GPS panel selection must never trigger a leftover topology
                # connect/delete/move command from the road editor.
                if self.m.running() or not road.state()['previewed']:
                    raise ValueError('Stop navigation and preview the current PCD first')
                kind, node = road.ids.resolve(req.marker_id)
                if kind != 'node':
                    raise ValueError('Select a road node, not an edge')
                editor.set_mode('select')
                editor.select_object(kind, node)
            elif req.operation in ('delete_node','delete_edge'):
                res.message = editor.delete_or_arm(req.operation.split('_')[1])
            elif req.operation == 'delete':
                editor.remove()
            elif req.operation == 'undo':
                editor.undo()
            elif req.operation in ('set_gps_reference', 'remove_gps_reference'):
                if not self.m.edit:
                    raise ValueError('Map writing requires allow_map_write')
                data = json.loads(req.mode)
                if not isinstance(data, dict) or type(data.get('node_id')) is not int:
                    raise ValueError('Invalid GPS reference request')
                node_id = data['node_id']
                if req.operation == 'set_gps_reference':
                    from gps_points_store import coordinates
                    vals = coordinates(*(data.get(k) for k in ('latitude','longitude','altitude')))
                    editor.set_gps_reference(node_id, *vals)
                else:
                    editor.remove_gps_reference(node_id)
            else:
                raise ValueError('Unknown road edit operation')
            road.publish()
        if not res.message:
            res.message = '路网状态已更新'

    def preview(self, req, res):
        d=self.directory(req.relative_directory)
        selected=self.selected_file(d,req.pcd_path)
        if selected:
            path=_regular(d,within(d,selected),MAX_STREAM_PCD_BYTES)
        elif (self.m.running() and self.m.source in ('pcd', 'gps_road') and self.m.expected_map is not None
              and self.m.expected_map.is_relative_to(d)):
            path=self.m.expected_map
            path=_regular(d,path,MAX_STREAM_PCD_BYTES)
        else:
            path=map_pcd(d)
        if path is None or path.suffix.lower()!='.pcd':
            raise ValueError('PCD not found')
        if self.m.running() and self.m.source == 'gps_road' and path.resolve() != self.m.expected_map:
            raise ValueError('GPS 路网导航运行中，请预览当前使用的 PCD')
        road = self.m.road_network.editor
        if road.directory != d and road.dirty:
            raise ValueError('路网尚未保存；请保存或放弃后切换地图')
        gps_reference_origin = ((self.m.source == 'gps_road' or
                                 (self.m.mode == 'network_nav' and self.m.source == 'pcd'))
                                if self.m.running() else req.gps_reference_origin)
        ready,points=self.m.map_preview.request(d,path,gps_reference_origin)
        res.ready=ready
        res.points=points
        res.preview_directory=self.project_rel(d)
        res.pcd_path=self.project_rel(path)
        res.message='Static PCD ready' if ready else 'Loading static PCD; poll preview_map'
        if ready and self.m.map_preview.anchor_message:
            res.message += '; ' + self.m.map_preview.anchor_message
        if ready and self.m.road_network.editor.error:
            res.message += '; 路网读取失败: ' + self.m.road_network.editor.error

