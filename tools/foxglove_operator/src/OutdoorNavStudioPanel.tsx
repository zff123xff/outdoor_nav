import type { PanelExtensionContext } from "@foxglove/extension";
import { useEffect, useLayoutEffect, useMemo, useRef, useState } from "react";
import type { CSSProperties, PointerEvent, ReactElement } from "react";
import { createRoot } from "react-dom/client";
import { encodeGpsNote, encodeGpsJson } from "./gpsText";
import { isRobotNamespace, managerNamespaces } from "./robotNamespace";

type Grid = {
  header: { frame_id: string };
  info: {
    resolution: number; width: number; height: number;
    origin: { position: { x: number; y: number; z: number }; orientation: { x: number; y: number; z: number; w: number } };
  };
  data: number[] | Int8Array;
};
type Pose2D = { x: number; y: number; z?: number; yaw: number };
type RoadNode = { id: string; x: number; y: number; z: number; attributes: Record<string, unknown> };
type RoadEdge = { id: string; from: string; to: string; width_m: number; speed_limit_mps: number; direction: "both" | "forward" | "reverse"; attributes: Record<string, unknown> };
type RoadGraph = { version: 1; frame_id: string; nodes: RoadNode[]; edges: RoadEdge[] };
type RoadGpsReference = {node_id:number;latitude:number;longitude:number;altitude:number};
type RoadGpsAlignment = {reference_origin:{latitude:number;longitude:number;altitude:number};map_yaw_deg:number;calibration:{baseline_m:number;horizontal_rms_m:number;horizontal_max_m:number;sample_count:number}};
type RoadState = { gps_references?:RoadGpsReference[]; gps_alignment?:RoadGpsAlignment|null; gps_road_alignment?:{origin:[number,number,number];yaw_deg:number;rms:number;max_error:number;count:number}|null; gps_alignment_error?:string; directory:string; nodes:number; edges:number; mode:string; selected:[string,number]|null; dirty:boolean; undo:boolean; error:string; source:string; previewed:boolean; marker_ids?:number[] };
type GpsPoint = {id:string;latitude:number;longitude:number;altitude:number;note:string;marker_id:number};
type GpsPointsState = {directory:string;filename:string;files:string[];directories:string[];points:GpsPoint[];reference:number[]|null;reference_source:string;reference_message:string};
type TaskPoint = Pick<GpsPoint,"latitude"|"longitude"|"altitude"|"note">;
type Snapshot = { grid: Grid; mask: number[]; graph: RoadGraph };
type LogRow = { level: string; message: string };
type DraftPick = { kind: "initialpose" | "goal"; directory: string; pcd: string; x: number; y: number; yaw_deg: number };

const styles: Record<string, CSSProperties> = {
  root: { height: "100%", overflow: "auto", padding: 12, color: "var(--color-text-primary, inherit)", fontFamily: "sans-serif", fontSize: 13 },
  row: { display: "flex", gap: 8, alignItems: "center", flexWrap: "wrap", marginBottom: 8 },
  field: { display: "flex", flexDirection: "column", gap: 3, minWidth: 110, flex: 1 },
  input: { width: "100%", boxSizing: "border-box", minHeight: 30, padding: "4px 7px", border: "1px solid var(--color-border, #8993a3)", borderRadius: 4, background: "var(--color-panel, transparent)", color: "var(--color-text-primary, inherit)" },
  button: { minHeight: 30, padding: "5px 10px", border: "1px solid var(--color-border, #8993a3)", borderRadius: 4, background: "var(--color-button-background, rgba(127,127,127,0.12))", color: "var(--color-text-primary, inherit)", cursor: "pointer" },
  primary: { background: "#2563eb", color: "white", border: "1px solid #2563eb" },
  danger: { background: "#7f1d1d", color: "white", border: "1px solid #7f1d1d" },
  panel: { border: "1px solid var(--color-border, #8993a3)", borderRadius: 6, padding: 10, marginBottom: 10 },
  muted: { color: "var(--color-text-secondary, inherit)", fontSize: 11 },
  tab: { padding: "7px 12px", border: "1px solid var(--color-border, #8993a3)", borderRadius: 4, background: "transparent", color: "var(--color-text-primary, inherit)", cursor: "pointer" },
  activeTab: { padding: "7px 12px", border: "1px solid #2563eb", borderRadius: 4, background: "#2563eb", color: "white", cursor: "pointer" },
  canvas: { display: "block", width: "100%", height: 480, background: "#151a22", border: "1px solid var(--color-border, #8993a3)", borderRadius: 4, touchAction: "none", cursor: "crosshair" },
};

function yawOf(q: Grid["info"]["origin"]["orientation"]): number {
  return Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
}
function normalizeGrid(value: unknown): Grid {
  const grid = value as Grid;
  return { ...grid, data: Array.from(grid.data ?? []) };
}
function bresenham(a: {x:number;y:number}, b: {x:number;y:number}): Array<{x:number;y:number}> {
  const result: Array<{x:number;y:number}> = [];
  let x=a.x, y=a.y;
  const dx=Math.abs(b.x-a.x), sx=a.x<b.x?1:-1;
  const dy=-Math.abs(b.y-a.y), sy=a.y<b.y?1:-1;
  let error=dx+dy;
  while(true) {
    result.push({x,y});
    if(x===b.x&&y===b.y) break;
    const e2=2*error;
    if(e2>=dy){error+=dy;x+=sx;}
    if(e2<=dx){error+=dx;y+=sy;}
  }
  return result;
}
function inPolygon(x:number,y:number,points:Array<{x:number;y:number}>):boolean {
  let inside=false;
  for(let i=0,j=points.length-1;i<points.length;j=i++){
    const a=points[i]!,b=points[j]!;
    if((a.y>y)!==(b.y>y) && x<((b.x-a.x)*(y-a.y))/((b.y-a.y)||1e-12)+a.x) inside=!inside;
  }
  return inside;
}

function OutdoorNavStudioPanel({ context, ns, onSwitch }: { context: PanelExtensionContext; ns: string; onSwitch: () => void }): ReactElement {
  const active=useRef(false);
  const mapFrame=ns+"/map";
  const [tab,setTab]=useState("navigation");
  const [status,setStatus]=useState<Record<string,unknown>>({});
  const [draftPick,setDraftPick]=useState<DraftPick|undefined>();
  const [statusAt,setStatusAt]=useState(0);
  const latestStatus=useRef<{value:Record<string,unknown>; at:number}>({value:{},at:0});
  const [clock,setClock]=useState(Date.now());
  const [confirmed,setConfirmed]=useState(false);
  const [discard,setDiscard]=useState(false);
  const busyRef=useRef(false);
  const [loadedDirectory,setLoadedDirectory]=useState("");
  const [mapRevision,setMapRevision]=useState("");
  const [graphDirectory,setGraphDirectory]=useState("");
  const [roadState,setRoadState]=useState<RoadState|undefined>();
  const latestRoad=useRef<RoadState|undefined>();
  const [roadGps,setRoadGps]=useState({latitude:"",longitude:"",altitude:""});
  const selectedRoadNode=roadState?.selected?.[0]==="node"?roadState.selected[1]:undefined;
  const selectedRoadGps=roadState?.gps_references?.find(r=>r.node_id===selectedRoadNode);
  useEffect(()=>{
    setRoadGps(selectedRoadGps?{latitude:String(selectedRoadGps.latitude),longitude:String(selectedRoadGps.longitude),altitude:String(selectedRoadGps.altitude)}:{latitude:"",longitude:"",altitude:""});
  },[roadState?.directory,selectedRoadNode,selectedRoadGps?.latitude,selectedRoadGps?.longitude,selectedRoadGps?.altitude]);
  const roadView=useRef({tab:"",directory:"",gpsReference:false});
  const lastMarker=useRef<number|undefined>();
  const nativeVariables=useRef<{road:unknown;general:unknown;gps:unknown}>({road:undefined,general:undefined,gps:undefined});
  const [roadPickFeedback,setRoadPickFeedback]=useState("等待 3D 选中事件");
  const roadQueue=useRef<Promise<void>>(Promise.resolve());
  const [backendStatus,setBackendStatus]=useState("unknown");
  const [logs,setLogs]=useState<LogRow[]>([]);
  const [busy,setBusy]=useState(false);
  const [message,setMessage]=useState("Connect to the robot Foxglove WebSocket bridge.");
  const [mode,setMode]=useState("network_nav");
  const [mapSource,setMapSource]=useState("pcd");
  const [globalPlannerMode,setGlobalPlannerMode]=useState("omni");
  const [gpsPlannerMode,setGpsPlannerMode]=useState("omni");
  const [browseDir,setBrowseDir]=useState(".");
  const [mapDirectory,setMapDirectory]=useState(".");
  const browserInitialized=useRef(false);
  const [yamlFiles,setYamlFiles]=useState<string[]>([]);
  const [directories,setDirectories]=useState<string[]>([]);
  const [pcdFiles,setPcdFiles]=useState<string[]>([]);
  const [tomogramFiles,setTomogramFiles]=useState<string[]>([]);
  const [pcdPath,setPcdPath]=useState("");
  const [tomogramPath,setTomogramPath]=useState("");
  const [mapOutputDir,setMapOutputDir]=useState("new_mapping");
  const [oldPcdPath,setOldPcdPath]=useState("");
  const [enableAreaSearch,setEnableAreaSearch]=useState(false);
  const [pcdOnly,setPcdOnly]=useState(true);
  const [gps,setGps]=useState({latitude:"",longitude:"",altitude:"0"});
  const [gpsNote,setGpsNote]=useState("");
  const [gpsSelected,setGpsSelected]=useState("");
  const [gpsPoints,setGpsPoints]=useState<GpsPointsState|undefined>();
  const latestGpsPoints=useRef<GpsPointsState|undefined>();
  const gpsView=useRef(false);
  const lastGpsMarker=useRef<number|undefined>();
  const gpsBrowserInitialized=useRef(false);
  const [gpsFolderName,setGpsFolderName]=useState("");
  const [gpsFileName,setGpsFileName]=useState("");
  const [gpsTaskType,setGpsTaskType]=useState("single");
  const [gpsChecked,setGpsChecked]=useState<string[]>([]);
  const [taskPoints,setTaskPoints]=useState<TaskPoint[]>([]);
  const [manualTaskPoint,setManualTaskPoint]=useState({latitude:"",longitude:"",altitude:"0",note:""});
  const [area,setArea]=useState({x:"0",y:"0",length:"10",width:"10",yaw:"0"});
  const [grid,setGrid]=useState<Grid|undefined>();
  const [mask,setMask]=useState<number[]>([]);
  const [tool,setTool]=useState("initialpose");
  const [shape,setShape]=useState("point");
  const [brush,setBrush]=useState(2);
  const [fill,setFill]=useState(true);
  const [outputName,setOutputName]=useState("edited_map");
  const [initialPose,setInitialPose]=useState<Pose2D|undefined>();
  const [goalPose,setGoalPose]=useState<Pose2D|undefined>();
  const [initialFields,setInitialFields]=useState({x:"0",y:"0",z:"0",yaw:"0"});
  const [goalFields,setGoalFields]=useState({x:"0",y:"0",z:"0",yaw:"0"});
  const [polygonDraft,setPolygonDraft]=useState<Array<{x:number;y:number}>>([]);
  const [translate,setTranslate]=useState({x:"0",y:"0",z:"0",yaw:"0"});
  const [graph,setGraph]=useState<RoadGraph>({version:1,frame_id:mapFrame,nodes:[],edges:[]});
  const [history,setHistory]=useState<Snapshot[]>([]);
  const [future,setFuture]=useState<Snapshot[]>([]);
  const canvasRef=useRef<HTMLCanvasElement>(null);
  const dragStart=useRef<{x:number;y:number}|undefined>();
  const dragCells=useRef<Array<{x:number;y:number}>>([]);

  const fresh=clock-statusAt<2000 && statusAt>0;
  const control=fresh&&Boolean(status.control_enabled);
  const movement=control&&Boolean(status.motion_enabled)&&Boolean(status.localization_ready)
    && !["checking","sending","active","canceling"].includes(String(status.task_state));
  const writable=fresh&&Boolean(status.map_write_enabled)&&!Boolean(status.mode_running)
    && !(Array.isArray(status.external_nodes)&&status.external_nodes.length);
  const callService=async(name:string,request:unknown):Promise<any>=>{
    if(!active.current) throw new Error("Robot selection changed; pending command canceled.");
    if(!context.callService) throw new Error("This connection does not support ROS 2 services.");
    const current=latestStatus.current;
    const live=Date.now()-current.at<2000&&current.at>0;
    const canControl=live&&Boolean(current.value.control_enabled);
    if(["start_mode","stop_mode","cancel_task","save_map","set_initial_pose","send_goal","send_gps_task","send_gps_goal","start_area_search"].includes(name)
       && !canControl) throw new Error("Robot control disabled or status stale.");
    if(name==="save_editable_map"&&(!live||!writable))
      throw new Error("Map writes disabled or navigation is running.");
    if(["set_initial_pose","send_goal","send_gps_task","send_gps_goal","start_area_search"].includes(name)){
      if(!confirmed) throw new Error("Confirm coordinates and physical safety first.");
      if((name==="set_initial_pose"||name==="send_goal") && current.value.active_pcd && pcdPath && pcdPath!==current.value.active_pcd)
        throw new Error("所选 PCD 与当前运行地图不一致。");
      if(name==="set_initial_pose"&&!status.initial_pose_ready)throw new Error("Localization backend not ready.");
      if(name!=="set_initial_pose"&&!movement)throw new Error("Motion disabled, localization stale, or task pending.");
      request={...(request as Record<string,unknown>),confirmed:true};
      setConfirmed(false);
    }
    return await context.callService("/"+ns+"/manager/"+name,request);
  };
  const runBusy=async(label:string,action:()=>Promise<void>)=>{
    if(busyRef.current)return;
    busyRef.current=true;setBusy(true);setMessage(label);
    try{await action();}
    catch(error){setMessage(label+": "+(error instanceof Error?error.message:String(error)));}
    finally{busyRef.current=false;setBusy(false);}
  };

  // Serialize native clicks and button commands; consecutive endpoint clicks
  // must not be dropped by the panel's general-purpose busy flag.
  const queueRoad=<T,>(action:()=>Promise<T>):Promise<T>=>{
    const result=roadQueue.current.then(action);
    roadQueue.current=result.then(()=>undefined,()=>undefined);
    return result;
  };
  const selectGpsPoint=(point:GpsPoint)=>{
    setGpsSelected(point.id);
    setGps({latitude:String(point.latitude),longitude:String(point.longitude),altitude:String(point.altitude)});
    setGpsNote(point.note);
    setConfirmed(false);
  };
  const resetGpsPoint=()=>{
    setGpsSelected("");setGps({latitude:"",longitude:"",altitude:"0"});setGpsNote("");
    lastGpsMarker.current=undefined;setConfirmed(false);
  };
  const acceptGpsState=(value:GpsPointsState)=>{
    latestGpsPoints.current=value;setGpsPoints(value);
  };
  useLayoutEffect(()=>{gpsView.current=tab==="navigation"&&mode==="gps_navigation";},[tab,mode]);
  useEffect(()=>{
    if(gpsSelected&&!gpsPoints?.points.some(p=>p.id===gpsSelected))resetGpsPoint();
  },[gpsPoints,gpsSelected]);
  useEffect(()=>{setGpsChecked([]);},[gpsPoints?.directory,gpsPoints?.filename]);
  useLayoutEffect(()=>{roadView.current={tab,directory:mapDirectory,gpsReference:tab==="navigation"&&mode==="gps_navigation"&&gpsPlannerMode==="road"&&!status.mode_running};},[tab,mapDirectory,mode,gpsPlannerMode,status.mode_running]);

  useLayoutEffect(()=>{
    active.current=true;
    context.subscribe([{topic:"/"+ns+"/manager/status"},{topic:"/"+ns+"/manager/log"},{topic:"/"+ns+"/backend_status"},{topic:"/"+ns+"/operator/selection"},{topic:"/"+ns+"/operator/road_network_state"},{topic:"/"+ns+"/operator/gps_points_state"}]);
    context.watch("currentFrame");
    context.watch("topics");
    context.watch("variables");
    context.onRender=(renderState,done)=>{
      try{
        for(const event of renderState.currentFrame??[]){
          const msg=event.message as {data?:string};
          if(typeof msg.data!=="string")continue;
          if(event.topic==="/"+ns+"/manager/status"){
            const parsed=JSON.parse(msg.data) as Record<string,unknown>;
            latestStatus.current={value:parsed,at:Date.now()};setStatus(parsed);setStatusAt(Date.now());
            if(parsed.mode_running&&typeof parsed.active_mode==="string"){setMode(parsed.active_mode);if(parsed.active_mode==="gps_navigation")setGpsPlannerMode(parsed.map_source==="gps_road"?"road":"omni");}
          }else if(event.topic==="/"+ns+"/operator/selection")setDraftPick(JSON.parse(msg.data) as DraftPick);
          else if(event.topic==="/"+ns+"/operator/road_network_state"){
            const parsed=JSON.parse(msg.data) as RoadState;
            latestRoad.current=parsed;setRoadState(parsed);
          }
          else if(event.topic==="/"+ns+"/operator/gps_points_state")acceptGpsState(JSON.parse(msg.data) as GpsPointsState);
          else if(event.topic==="/"+ns+"/backend_status")setBackendStatus(msg.data);
          else if(event.topic==="/"+ns+"/manager/log"){
            const row=JSON.parse(msg.data) as LogRow;
            setLogs(old=>[...old,row].slice(-150));
          }
        }
        if(renderState.variables){
          const vars=renderState.variables;
          const read=(name:string):unknown=>typeof vars.get==="function"?vars.get(name):(vars as unknown as Record<string,unknown>)[name];
          const roadValue=read("road_selected_id");
          const generalValue=read("selected_id");
          const gpsValue=read("gps_selected_id");
          const previous=nativeVariables.current;
          const dedicatedChanged=roadValue!==previous.road;
          const generalChanged=generalValue!==previous.general;
          const gpsChanged=gpsValue!==previous.gps;
          nativeVariables.current={road:roadValue,general:generalValue,gps:gpsValue};
          if(gpsView.current&&(gpsChanged||generalChanged)){
            const raw=gpsChanged&&gpsValue!=null?gpsValue:generalValue;
            const id=typeof raw==="number"?raw:typeof raw==="string"&&/^\d+$/.test(raw)?Number(raw):undefined;
            const collection=latestGpsPoints.current;
            const point=collection?.reference&&collection.points.find(p=>p.marker_id===id);
            if(point&&id!==lastGpsMarker.current){
              lastGpsMarker.current=id;
              selectGpsPoint(point);
              setMessage("已选择 GPS 点："+(point.note||point.latitude+", "+point.longitude));
            }else if(!point){
              lastGpsMarker.current=undefined;
            }
          }
          const road=latestRoad.current;
          const view=roadView.current;
          if((view.tab==="road"||view.gpsReference)&&(dedicatedChanged||generalChanged)){
            // Prefer the topic-specific variable when both change. Keep the
            // native default as a fallback for existing user layouts.
            const raw=dedicatedChanged&&roadValue!=null?roadValue:generalValue;
            const id=typeof raw==="number"?raw:typeof raw==="string"&&/^\d+$/.test(raw)?Number(raw):undefined;
            if(id===undefined){
              lastMarker.current=undefined;
              setRoadPickFeedback("3D 未选中路网对象");
            }else if(!road?.previewed||road.error||road.directory!==view.directory){
              lastMarker.current=undefined;
              setRoadPickFeedback("收到 3D ID "+id+"，请先预览当前地图");
            }else if(!road.marker_ids?.includes(id)){
              lastMarker.current=undefined;
              setRoadPickFeedback("3D ID "+id+" 不是当前路网节点或线段");
            }else if(id!==lastMarker.current){
              lastMarker.current=id;
              const directory=road.directory;
              setRoadPickFeedback("收到 3D 路网 ID "+id+"，正在选择");
              // Do not overwrite the native selection variable before sending
              // the command: the 3D inspector owns that variable.
              void queueRoad(async()=>{
                const response=await callService("edit_road_network",{relative_directory:directory,operation:view.gpsReference?"select_reference_node":"select_marker",mode:"",marker_id:id});
                if(!response.success)throw new Error(response.message);
                setRoadPickFeedback("3D 路网 ID "+id+" · 已处理");
                setMessage(response.message);
              }).catch(error=>{
                lastMarker.current=undefined;
                setRoadPickFeedback("路网选择失败: "+String(error));
                setMessage("路网选择: "+String(error));
              });
            }
          }
        }
      }catch(error){setMessage(String(error));}
      done();
    };
    return ()=>{active.current=false;latestStatus.current={value:{},at:0};context.onRender=undefined;context.subscribe([]);};
  },[context,ns]);

  useEffect(()=>{const timer=setInterval(()=>setClock(Date.now()),250);return ()=>clearInterval(timer);},[]);
  useEffect(()=>{setConfirmed(false);},[mode,mapDirectory,initialPose,goalPose,gps,area,initialFields,goalFields]);
  useEffect(()=>{
    setGrid(undefined);setMask([]);setLoadedDirectory("");setMapRevision("");setInitialPose(undefined);setGoalPose(undefined);
    setGraph({version:1,frame_id:mapFrame,nodes:[],edges:[]});setGraphDirectory("");setHistory([]);setFuture([]);
  },[mapDirectory,mapFrame]);
  useEffect(()=>{setInitialPose(undefined);setGoalPose(undefined);setConfirmed(false);},[pcdPath,mapSource]);
  useEffect(()=>{
    if(!draftPick)return;
    setDraftPick(undefined);
    if(!fresh||draftPick.directory!==mapDirectory|| (pcdPath && draftPick.pcd!==pcdPath) || (status.active_pcd && draftPick.pcd!==status.active_pcd) || ![draftPick.x,draftPick.y,draftPick.yaw_deg].every(Number.isFinite)){
      setMessage("3D 选点已忽略：连接过期或预览地图与选择不一致。");return;
    }
    if(draftPick.kind!=="initialpose"&&draftPick.kind!=="goal")return;
    const fields=draftPick.kind==="initialpose"?initialFields:goalFields;
    const height=Number(fields.z);
    if(!Number.isFinite(height)||fields.z.trim()===""){setMessage("请先输入有效的 Z 高度。");return;}
    const next={x:draftPick.x,y:draftPick.y,z:height,yaw:draftPick.yaw_deg*Math.PI/180};
    const f={x:next.x.toFixed(3),y:next.y.toFixed(3),z:fields.z,yaw:draftPick.yaw_deg.toFixed(2)};
    if(draftPick.kind==="initialpose"){setInitialFields(f);setInitialPose(next);}else{setGoalFields(f);setGoalPose(next);}
    setConfirmed(false);setTab("navigation");
    setMessage("已接收 3D "+(draftPick.kind==="initialpose"?"初始位姿":"导航目标")+"草稿。核对 XYZ 和朝向，勾选确认后手动发送。");
  },[draftPick,fresh,mapDirectory,pcdPath,status.active_pcd,initialFields,goalFields]);
  useEffect(()=>{
    void runBusy("Reading robot manager status",async()=>{
      const response=await callService("get_status",{});
      if(!response.success)throw new Error(response.message);
      const parsed=JSON.parse(response.status_json) as Record<string,unknown>;
      latestStatus.current={value:parsed,at:Date.now()};setStatus(parsed);setStatusAt(Date.now());
      setBackendStatus(response.localization_status||"unknown");
      if(response.mode_running&&response.active_mode){setMode(response.active_mode);if(response.active_mode==="gps_navigation")setGpsPlannerMode(parsed.map_source==="gps_road"?"road":"omni");}
      setMessage("Robot manager connected.");
    });
    // eslint-disable-next-line react-hooks/exhaustive-deps
  },[]);

  const refreshDirectory=async(directory=browseDir)=>{
    const response=await callService("list_maps",{relative_directory:directory||"."});
    if(!response.success)throw new Error(response.message);
    setBrowseDir(response.current_directory||".");
    const strings = (value: unknown): string[] =>
      Array.isArray(value) ? value.filter((item): item is string => typeof item === "string") : [];
    setDirectories(strings(response.directories).filter(item => !item.startsWith(".")));
    setPcdFiles(strings(response.pcd_files));
    setTomogramFiles(strings(response.tomogram_files));
    setYamlFiles(strings(response.yaml_files));
  };
  const browseRoot=typeof status.browse_root==="string"?status.browse_root:".";
  const joinPath=(directory:string,file:string)=>directory==="."?file:directory+"/"+file;
  useEffect(()=>{
    if(!fresh||busy||browserInitialized.current)return;
    browserInitialized.current=true;
    if(browseRoot!=="."){
      setMapDirectory(browseRoot);
      setMapOutputDir(joinPath(browseRoot,"new_mapping"));
    }
    void runBusy("读取项目目录",async()=>refreshDirectory(browseRoot));
    // eslint-disable-next-line react-hooks/exhaustive-deps
  },[fresh,busy,browseRoot]);
  const previewPcd=async(directory:string,file:string)=>{
    // The service schedules disk IO off the ROS executor and reports completion on polling.
    if(roadState?.dirty&&roadState.directory!==directory){
      if(!window.confirm("当前路网未保存。放弃修改并切换地图？"))return;
      const result=await callService("edit_road_network",{relative_directory:roadState.directory,operation:"discard",mode:"",marker_id:0});
      if(!result.success)throw new Error(result.message);
    }
    const deadline=Date.now()+90000;
    while(Date.now()<deadline){
      const result=await callService("preview_map",{relative_directory:directory,pcd_path:file,
        gps_reference_origin:mode==="network_nav"||(mode==="gps_navigation"&&gpsPlannerMode==="road")});
      if(!result.success)throw new Error(result.message);
      if(result.ready){setMessage(result.message+" · "+result.points+" 点");return;}
      await new Promise<void>(resolve=>setTimeout(resolve,300));
    }
    throw new Error("PCD 预览等待超时，可重试。");
  };
  const selectDirectory=(directory:string)=>{
    setMapDirectory(directory);setBrowseDir(directory);setPcdPath("");setTomogramPath("");
    if(tab==="navigation"&&mode==="lidar_mapping")setOldPcdPath("");
    setMessage("已选择地图目录："+directory);
  };
  const selectPcd=(file:string)=>{
    const path=(browseDir==="."?"":browseDir+"/")+file;
    if(browseDir!==mapDirectory){setMapDirectory(browseDir);setTomogramPath("");}
    setPcdPath(path);
    if(tab==="navigation"&&mode==="lidar_mapping")setOldPcdPath(path);
    if(tab==="navigation"&&(mode==="network_nav"||mode==="gps_navigation"))setMapSource("pcd");
    setMessage("已选择 PCD："+path);
  };

  const startMode=()=>runBusy("Starting robot mode",async()=>{
    if(mode==="gps_navigation"&&gpsPlannerMode==="road"&&roadState?.directory===mapDirectory&&roadState.dirty)
      throw new Error("请先保存路网拓扑与 GPS 参考节点");
    const response=await callService("start_mode",{mode,map_directory:mapDirectory,map_source:mode==="gps_navigation"?"pcd":mapSource,
      global_planner_mode:mode==="gps_navigation"?gpsPlannerMode:globalPlannerMode,pcd_path:pcdPath,tomogram_path:mode==="gps_navigation"?"":tomogramPath,map_output_dir:mapOutputDir,old_map_path:oldPcdPath,
      enable_area_search:enableAreaSearch,pcd_only:pcdOnly});
    if(!response.success)throw new Error(response.message);
    setMessage("Started "+response.active_mode+"; launch PID "+response.launch_pid+". Wait for localization and action readiness.");
  });
  const stopMode=(force=false)=>runBusy("Stopping robot mode",async()=>{
    if(force&&!discard)throw new Error("Confirm stop without saving first.");
    setDiscard(false);
    const response=await callService("stop_mode",{save_mapping:!force&&activeMode==="lidar_mapping",confirm_discard:force});
    if(!response.success)throw new Error(response.message);
    setMessage(response.message);
  });
  const gpsPointAction=(operation:string, targetDirectory?:string, targetFile?:string)=>runBusy("GPS 常用点",async()=>{
    const editing=operation==="create"||operation==="update";
    if(editing&&Object.values(gps).some(v=>!v.trim()||!Number.isFinite(Number(v))))
      throw new Error("请输入有效的经纬高");
    const directory=targetDirectory||gpsPoints?.directory||browseRoot;
    const filename=targetFile??(operation==="create_folder"?"":operation==="create_json"?
      (gpsFileName.trim().toLowerCase().endsWith(".json")?gpsFileName.trim():gpsFileName.trim()+".json"):(gpsPoints?.filename||""));
    const response=await callService("gps_points",{
      relative_directory:"",operation,point_id:gpsSelected,
      latitude:editing?Number(gps.latitude):0,longitude:editing?Number(gps.longitude):0,
      altitude:editing?Number(gps.altitude):0,note:"",note_json:editing?encodeGpsNote(gpsNote):"",
      folder_name:"",filename:"",path_json:encodeGpsJson({directory,filename,folder_name:gpsFolderName})
    });
    if(!response.success)throw new Error(response.message);
    const result=JSON.parse(response.state_json) as GpsPointsState;
    acceptGpsState(result);
    if(editing){
      const point=result.points.find(p=>p.id===response.point_id);
      if(point)selectGpsPoint(point);
    }else{
      resetGpsPoint();
      setGpsChecked([]);
      if(operation==="create_folder")setGpsFolderName("");
      if(operation==="create_json")setGpsFileName("");
    }
    setMessage(response.message);
  });
  useEffect(()=>{
    if(mode==="gps_navigation"&&fresh&&!busy&&!gpsPoints?.directory&&!gpsBrowserInitialized.current){
      gpsBrowserInitialized.current=true;void gpsPointAction("load",browseRoot,"");
    }
    // eslint-disable-next-line react-hooks/exhaustive-deps
  },[mode,fresh,busy,gpsPoints?.directory,browseRoot]);
  const addTaskPoints=(points:TaskPoint[])=>{
    if(!points.length)return;
    const limit=gpsTaskType==="single"?1:gpsTaskType==="patrol_line"?2:Infinity;
    if(gpsTaskType!=="single"&&taskPoints.length+points.length>limit){
      setMessage("141 往返巡线需要且仅允许两个航点");return;
    }
    setTaskPoints(old=>gpsTaskType==="single"?[{...points[0]!}]:[...old,...points.map(p=>({...p}))]);
    setGpsChecked([]);setConfirmed(false);
  };
  const addManualTaskPoint=()=>{
    const {latitude,longitude,altitude,note}=manualTaskPoint;
    if([latitude,longitude,altitude].some(v=>!v.trim()||!Number.isFinite(Number(v)))||
       Math.abs(Number(latitude))>90||Math.abs(Number(longitude))>180){
      setMessage("请输入有效的经纬高");return;
    }
    addTaskPoints([{latitude:Number(latitude),longitude:Number(longitude),altitude:Number(altitude),note}]);
    setManualTaskPoint({latitude:"",longitude:"",altitude:"0",note:""});
  };
  const moveTaskPoint=(index:number, offset:number)=>{
    setTaskPoints(old=>{const next=[...old],j=index+offset;if(j<0||j>=next.length)return old;
      [next[index],next[j]]=[next[j]!,next[index]!];return next;});
    setConfirmed(false);
  };
  const sendGpsTask=()=>runBusy("发送 GPS 任务",async()=>{
    const response=await callService("send_gps_task",{task_type:gpsTaskType,
      waypoints:taskPoints.flatMap(p=>[p.latitude,p.longitude,p.altitude])});
    if(!response.success)throw new Error(response.message);
    setMessage("GPS 任务已提交："+response.task_id);
  });
  const startAreaSearch=()=>runBusy("Starting area search",async()=>{
    if(Object.values(area).some(v=>v.trim()===""||!Number.isFinite(Number(v))))throw new Error("Invalid area fields");
    const response=await callService("start_area_search",{center_x:Number(area.x),center_y:Number(area.y),
      length_m:Number(area.length),width_m:Number(area.width),yaw_deg:Number(area.yaw)});
    if(!response.success)throw new Error(response.message);
    setMessage("Area-search task "+response.task_id+" submitted.");
  });
  const cancelTask=()=>runBusy("Cancelling task",async()=>{
    const response=await callService("cancel_task",{});
    if(!response.success)throw new Error(response.message);
    setMessage(response.message);
  });
  const saveMapping=()=>runBusy("Saving optimized PCD map",async()=>{
    const response=await callService("save_map",{});
    if(!response.success)throw new Error(response.message);
    setMessage("保存请求已受理，请查看建图保存状态。");
  });

  const loadEditableMap=()=>runBusy("Loading editable occupancy map",async()=>{
    const response=await callService("load_editable_map",{relative_directory:mapDirectory, pcd_path:pcdPath});
    if(!response.success)throw new Error(response.message);
    const loaded=normalizeGrid(response.map);
    const road=await callService("load_road_network",{relative_directory:mapDirectory});
    setGraph(road.success
      ? JSON.parse(road.graph_json) as RoadGraph
      : {version:1,frame_id:mapFrame,nodes:[],edges:[]});
    setGraphDirectory(road.success?mapDirectory:"");
    if(!loaded.info.width||!loaded.info.height||loaded.data.length!==loaded.info.width*loaded.info.height)
      throw new Error("Returned OccupancyGrid is invalid.");
    setGrid(loaded);setLoadedDirectory(mapDirectory);setMapRevision(response.revision);
    const returnedMask=Array.from(response.keepout_mask??[]) as number[];
    setMask(returnedMask.length===loaded.data.length?returnedMask:new Array(loaded.data.length).fill(255));
    setHistory([]);setFuture([]);setPolygonDraft([]);
    setMessage("Loaded "+loaded.info.width+" × "+loaded.info.height+" grid from "+mapDirectory+".");
  });

  const snapshot=():Snapshot|undefined=>grid?{grid:structuredClone(grid),mask:[...mask],graph:structuredClone(graph)}:undefined;
  const pushHistory=()=>{
    const current=snapshot();
    if(current)setHistory(old=>[...old,current].slice(-10));
    setFuture([]);
  };
  const undo=()=>{
    if(!grid||!history.length)return;
    const current=snapshot()!;
    const previous=history[history.length-1]!;
    setFuture(old=>[...old,current]);setGrid({...previous.grid,data:Array.from(previous.grid.data)});
    setMask([...previous.mask]);setGraph(previous.graph);setHistory(old=>old.slice(0,-1));
  };
  const redo=()=>{
    if(!grid||!future.length)return;
    const current=snapshot()!;
    const next=future[future.length-1]!;
    setHistory(old=>[...old,current]);setGrid({...next.grid,data:Array.from(next.grid.data)});
    setMask([...next.mask]);setGraph(next.graph);setFuture(old=>old.slice(0,-1));
  };

  const geometry=(current:Grid)=>{
    const scale=Math.min(900/current.info.width,560/current.info.height);
    return {scale,dx:(900-current.info.width*scale)/2,dy:(560-current.info.height*scale)/2};
  };
  useEffect(()=>{
    const canvas=canvasRef.current;
    if(!canvas||!grid)return;
    const ctx=canvas.getContext("2d");
    if(!ctx)return;
    ctx.fillStyle="#151a22";ctx.fillRect(0,0,canvas.width,canvas.height);
    const width=grid.info.width,height=grid.info.height,data=Array.from(grid.data);
    const image=ctx.createImageData(width,height);
    for(let y=0;y<height;y++)for(let x=0;x<width;x++){
      const index=y*width+x,value=Number(data[index]??-1),blocked=Number(mask[index]??255)<=20;
      const color=blocked?[210,55,55]:value<0?[110,118,128]:value>=65?[25,30,38]:[232,235,238];
      const offset=((height-1-y)*width+x)*4;
      image.data[offset]=color[0]!;image.data[offset+1]=color[1]!;image.data[offset+2]=color[2]!;image.data[offset+3]=255;
    }
    const offscreen=document.createElement("canvas");offscreen.width=width;offscreen.height=height;
    offscreen.getContext("2d")?.putImageData(image,0,0);
    const g=geometry(grid);ctx.imageSmoothingEnabled=false;
    ctx.drawImage(offscreen,g.dx,g.dy,width*g.scale,height*g.scale);
    const originYaw=yawOf(grid.info.origin.orientation);
    const worldToCell=(x:number,y:number)=>{
      const dx=x-grid.info.origin.position.x,dy=y-grid.info.origin.position.y;
      return {x:(Math.cos(originYaw)*dx+Math.sin(originYaw)*dy)/grid.info.resolution,
        y:(-Math.sin(originYaw)*dx+Math.cos(originYaw)*dy)/grid.info.resolution};
    };
    const drawArrow=(pose:Pose2D,color:string)=>{
      const p=worldToCell(pose.x,pose.y),cx=g.dx+p.x*g.scale,cy=g.dy+(height-p.y)*g.scale;
      ctx.strokeStyle=color;ctx.lineWidth=3;ctx.beginPath();ctx.arc(cx,cy,9,0,Math.PI*2);ctx.stroke();
      ctx.beginPath();ctx.moveTo(cx,cy);ctx.lineTo(cx+Math.cos(originYaw-pose.yaw)*22,cy+Math.sin(originYaw-pose.yaw)*22);ctx.stroke();
    };
    if(initialPose)drawArrow(initialPose,"#38bdf8");
    if(goalPose)drawArrow(goalPose,"#fb923c");
    for(const node of graph.nodes){
      const p=worldToCell(node.x,node.y),cx=g.dx+p.x*g.scale,cy=g.dy+(height-p.y)*g.scale;
      ctx.fillStyle="#a78bfa";
      ctx.beginPath();ctx.arc(cx,cy,5,0,Math.PI*2);ctx.fill();
    }
    for(const edge of graph.edges){
      const a=graph.nodes.find(node=>node.id===edge.from),b=graph.nodes.find(node=>node.id===edge.to);
      if(!a||!b)continue;
      const pa=worldToCell(a.x,a.y),pb=worldToCell(b.x,b.y);
      ctx.strokeStyle="#a78bfa";ctx.lineWidth=2;ctx.beginPath();
      ctx.moveTo(g.dx+pa.x*g.scale,g.dy+(height-pa.y)*g.scale);
      ctx.lineTo(g.dx+pb.x*g.scale,g.dy+(height-pb.y)*g.scale);ctx.stroke();
    }
  },[grid,mask,initialPose,goalPose,graph]);

  const eventCell=(event:PointerEvent<HTMLCanvasElement>)=>{
    if(!grid||!canvasRef.current)return undefined;
    const rect=canvasRef.current.getBoundingClientRect();
    const px=(event.clientX-rect.left)*900/rect.width,py=(event.clientY-rect.top)*560/rect.height;
    const g=geometry(grid),x=Math.floor((px-g.dx)/g.scale),imageY=Math.floor((py-g.dy)/g.scale),y=grid.info.height-1-imageY;
    if(x<0||y<0||x>=grid.info.width||y>=grid.info.height)return undefined;
    return {x,y};
  };
  const cellWorld=(cell:{x:number;y:number})=>{
    if(!grid)return {x:0,y:0};
    const yaw=yawOf(grid.info.origin.orientation),lx=(cell.x+0.5)*grid.info.resolution,ly=(cell.y+0.5)*grid.info.resolution;
    return {x:grid.info.origin.position.x+Math.cos(yaw)*lx-Math.sin(yaw)*ly,
      y:grid.info.origin.position.y+Math.sin(yaw)*lx+Math.cos(yaw)*ly};
  };
  const brushCells=(center:{x:number;y:number})=>{
    if(!grid)return [] as number[];
    const result:number[]=[],radius=Math.max(0,brush-1);
    for(let dy=-radius;dy<=radius;dy++)for(let dx=-radius;dx<=radius;dx++){
      if(dx*dx+dy*dy>radius*radius+1)continue;
      const x=center.x+dx,y=center.y+dy;
      if(x>=0&&y>=0&&x<grid.info.width&&y<grid.info.height)result.push(y*grid.info.width+x);
    }
    return result;
  };
  const applyEdit=(cells:Array<{x:number;y:number}>,operation:string)=>{
    if(!grid||!cells.length||loadedDirectory!==mapDirectory)return;
    pushHistory();
    const nextData=Array.from(grid.data),nextMask=[...mask];
    for(const cell of cells)for(const index of brushCells(cell)){
      if(operation==="paint")nextData[index]=100;
      else if(operation==="erase")nextData[index]=0;
      else if(operation==="unscan")nextData[index]=-1;
      else if(operation==="keepout")nextMask[index]=0;
      else if(operation==="clear-keepout")nextMask[index]=255;
    }
    setGrid({...grid,data:nextData});setMask(nextMask);
  };
  const shapeCells=(start:{x:number;y:number},end:{x:number;y:number})=>{
    if(shape==="line")return bresenham(start,end);
    if(shape==="rect"){
      const minX=Math.min(start.x,end.x),maxX=Math.max(start.x,end.x),minY=Math.min(start.y,end.y),maxY=Math.max(start.y,end.y);
      const cells:Array<{x:number;y:number}>=[];
      if(fill){for(let y=minY;y<=maxY;y++)for(let x=minX;x<=maxX;x++)cells.push({x,y});}
      else cells.push(...bresenham({x:minX,y:minY},{x:maxX,y:minY}),...bresenham({x:maxX,y:minY},{x:maxX,y:maxY}),
        ...bresenham({x:maxX,y:maxY},{x:minX,y:maxY}),...bresenham({x:minX,y:maxY},{x:minX,y:minY}));
      return cells;
    }
    return [end];
  };

  const pointerDown=(event:PointerEvent<HTMLCanvasElement>)=>{
    const cell=eventCell(event);if(!cell||!grid)return;
    canvasRef.current?.setPointerCapture(event.pointerId);
    if(tool==="initialpose"||tool==="goal"){dragStart.current=cell;return;}
    if(shape==="polygon"){setPolygonDraft(old=>[...old,cell]);return;}
    dragStart.current=cell;dragCells.current=[cell];
  };
  const pointerMove=(event:PointerEvent<HTMLCanvasElement>)=>{
    const cell=eventCell(event);if(!cell||!dragStart.current)return;
    if(tool==="initialpose"||tool==="goal"||shape!=="point")return;
    const prev=dragCells.current[dragCells.current.length-1];
    dragCells.current.push(...(prev?bresenham(prev,cell).slice(1):[cell]));
  };
  const pointerUp=(event:PointerEvent<HTMLCanvasElement>)=>{
    if(!grid||!dragStart.current)return;
    const end=eventCell(event)||dragStart.current,start=dragStart.current;
    if(tool==="initialpose"||tool==="goal"){
      const a=cellWorld(start),b=cellWorld(end),yaw=Math.hypot(b.x-a.x,b.y-a.y)<0.05?0:Math.atan2(b.y-a.y,b.x-a.x);
      if(tool==="initialpose"){setInitialPose({x:a.x,y:a.y,z:Number(initialFields.z)||0,yaw});setInitialFields({x:a.x.toFixed(3),y:a.y.toFixed(3),z:initialFields.z,yaw:(yaw*180/Math.PI).toFixed(2)});}
      else{setGoalPose({x:a.x,y:a.y,z:Number(goalFields.z)||0,yaw});setGoalFields({x:a.x.toFixed(3),y:a.y.toFixed(3),z:goalFields.z,yaw:(yaw*180/Math.PI).toFixed(2)});}
    }else{
      const cells=shape==="point"?dragCells.current:shapeCells(start,end);
      applyEdit(cells,tool);
    }
    dragStart.current=undefined;dragCells.current=[];
  };
  const finishPolygon=()=>{
    if(!grid||polygonDraft.length<3){setPolygonDraft([]);return;}
    const minX=Math.min(...polygonDraft.map(p=>p.x)),maxX=Math.max(...polygonDraft.map(p=>p.x));
    const minY=Math.min(...polygonDraft.map(p=>p.y)),maxY=Math.max(...polygonDraft.map(p=>p.y));
    const cells:Array<{x:number;y:number}>=[];
    if(fill){for(let y=minY;y<=maxY;y++)for(let x=minX;x<=maxX;x++)if(inPolygon(x+0.5,y+0.5,polygonDraft))cells.push({x,y});}
    else for(let i=0;i<polygonDraft.length;i++)cells.push(...bresenham(polygonDraft[i]!,polygonDraft[(i+1)%polygonDraft.length]!));
    applyEdit(cells,tool);setPolygonDraft([]);
  };

  const applyInitialFields=()=>{
    const x=Number(initialFields.x),y=Number(initialFields.y),yaw=Number(initialFields.yaw)*Math.PI/180;
    if(!Number.isFinite(x)||!Number.isFinite(y)||!Number.isFinite(yaw)){setMessage("Initial pose coordinates must be finite.");return;}
    const z=Number(initialFields.z);
    if(!Number.isFinite(z)||Object.values(initialFields).some(v=>v.trim()==="")){setMessage("Invalid initial pose.");return;}
    setInitialPose({x,y,z,yaw});
  };
  const applyGoalFields=()=>{
    const x=Number(goalFields.x),y=Number(goalFields.y),yaw=Number(goalFields.yaw)*Math.PI/180;
    if(!Number.isFinite(x)||!Number.isFinite(y)||!Number.isFinite(yaw)){setMessage("Goal coordinates must be finite.");return;}
    const z=Number(goalFields.z);
    if(!Number.isFinite(z)||Object.values(goalFields).some(v=>v.trim()==="")){setMessage("Invalid goal pose.");return;}
    setGoalPose({x,y,z,yaw});
  };
  const sendInitialPose=()=>runBusy("Sending initial pose",async()=>{
    if(!initialPose)throw new Error("Select an initial pose on the map first.");
    const p=initialPose;
    const response=await callService("set_initial_pose",{relative_directory:mapDirectory,pcd_path:pcdPath,pose:{
      header:{frame_id:mapFrame},pose:{pose:{position:{x:p.x,y:p.y,z:p.z??0},
      orientation:{x:0,y:0,z:Math.sin(p.yaw/2),w:Math.cos(p.yaw/2)}},
      covariance:[0.0625,0,0,0,0,0,0,0.0625,0,0,0,0,0,0,0.0625,0,0,0,0,0,0,0.01,0,0,0,0,0,0,0.01,0,0,0,0,0,0,0.0676]}}
    });
    if(!response.success)throw new Error(response.message);setMessage(response.message);
  });
  const sendGoal=()=>runBusy("Sending navigation goal",async()=>{
    if(!goalPose)throw new Error("Select a navigation goal on the map first.");
    const p=goalPose,response=await callService("send_goal",{relative_directory:mapDirectory,pcd_path:pcdPath,goal:{
      header:{frame_id:mapFrame},pose:{position:{x:p.x,y:p.y,z:p.z??0},
      orientation:{x:0,y:0,z:Math.sin(p.yaw/2),w:Math.cos(p.yaw/2)}}
    }});
    if(!response.success)throw new Error(response.message);setMessage(response.message);
  });
  const saveEditedMap=()=>runBusy("Saving edited map bundle",async()=>{
    if(!grid)throw new Error("Load an editable map first.");
    if(loadedDirectory!==mapDirectory||!mapRevision)throw new Error("Reload the selected map before saving.");
    const response=await callService("save_editable_map",{relative_directory:mapDirectory,output_name:outputName,revision:mapRevision,
      graph_json:graphDirectory===mapDirectory?JSON.stringify(graph):"",map:{...grid,data:Array.from(grid.data)},keepout_mask:mask});
    if(!response.success)throw new Error(response.message);
    setMapDirectory(response.saved_relative_directory);setBrowseDir(response.saved_relative_directory);setMapSource("grid");setPcdPath("");setTomogramPath("");
    setMessage("Saved new map bundle: "+response.saved_relative_directory+" · "+response.message);
  });
  const transformMap=(rotate:boolean)=>{
    if(!grid||loadedDirectory!==mapDirectory)return;
    if(Object.values(translate).some(v=>v.trim()===""||!Number.isFinite(Number(v)))){setMessage("Invalid transform");return;}
    pushHistory();setInitialPose(undefined);setGoalPose(undefined);
    const next={...grid,info:{...grid.info,origin:{...grid.info.origin,position:{...grid.info.origin.position},
      orientation:{...grid.info.origin.orientation}}},data:Array.from(grid.data)};
    const origin=next.info.origin,oldYaw=yawOf(origin.orientation);
    if(rotate){
      const angle=Number(translate.yaw)*Math.PI/180;
      const cx=origin.position.x+Math.cos(oldYaw)*(grid.info.width*grid.info.resolution/2)-Math.sin(oldYaw)*(grid.info.height*grid.info.resolution/2);
      const cy=origin.position.y+Math.sin(oldYaw)*(grid.info.width*grid.info.resolution/2)+Math.cos(oldYaw)*(grid.info.height*grid.info.resolution/2);
      const newYaw=oldYaw+angle;
      origin.position.x=cx-Math.cos(newYaw)*(grid.info.width*grid.info.resolution/2)+Math.sin(newYaw)*(grid.info.height*grid.info.resolution/2);
      origin.position.y=cy-Math.sin(newYaw)*(grid.info.width*grid.info.resolution/2)-Math.cos(newYaw)*(grid.info.height*grid.info.resolution/2);
      origin.orientation.z=Math.sin(newYaw/2);origin.orientation.w=Math.cos(newYaw/2);
      setGraph(old=>({...old,nodes:old.nodes.map(node=>{const dx=node.x-cx,dy=node.y-cy;return {...node,x:cx+Math.cos(angle)*dx-Math.sin(angle)*dy,y:cy+Math.sin(angle)*dx+Math.cos(angle)*dy};})}));
    }else{
      const dx=Number(translate.x),dy=Number(translate.y);
      origin.position.x+=dx;origin.position.y+=dy;
      setGraph(old=>({...old,nodes:old.nodes.map(node=>({...node,x:node.x+dx,y:node.y+dy}))}));
    }
    setGrid(next);
  };

  const roadEdit=(operation:string,mode="")=>runBusy("路网编辑",async()=>{
    const response=await queueRoad(()=>callService("edit_road_network",{relative_directory:roadState?.directory||mapDirectory,operation,mode,marker_id:0}));
    if(!response.success)throw new Error(response.message);
    if(operation==="clear_selection"||operation==="undo"||operation==="discard"||operation==="set_mode"||operation==="delete_node"||operation==="delete_edge"){
      lastMarker.current=undefined;
    }
    setMessage(response.message);
  });
  const setRoadGpsReference=()=>{
    if(selectedRoadNode===undefined)return;
    const values=[roadGps.latitude,roadGps.longitude,roadGps.altitude];
    if(values.some(v=>!v.trim()||!Number.isFinite(Number(v)))||Math.abs(Number(values[0]))>90||Math.abs(Number(values[1]))>180){
      setMessage("请输入有效的 GPS 经纬高");return;
    }
    void roadEdit("set_gps_reference",JSON.stringify({node_id:selectedRoadNode,
      latitude:Number(values[0]),longitude:Number(values[1]),altitude:Number(values[2])}));
  };
  const saveRoadNetwork=()=>runBusy("保存路网",async()=>{
    const response=await queueRoad(()=>callService("save_road_network",{relative_directory:roadState?.directory||mapDirectory,graph_json:"",revision:""}));
    if(!response.success)throw new Error(response.message);
    setMapRevision("");setMessage(response.message);
  });
  const roadReady=Boolean(roadState?.directory===mapDirectory&&roadState.previewed&&!roadState.error);
  const running=Boolean(status.mode_running),activeMode=String(status.active_mode??"none");
  const taskBusy=["checking","sending","active","canceling"].includes(String(status.task_state));
  const saveBlock=!fresh?"等待机器人状态更新":!control?"机器人未启用控制":
    !running||activeMode!=="lidar_mapping"?"请先从面板启动激光建图":
    status.stopping?"建图正在停止":status.save_state==="saving"?"正在优化并保存，请等待完成":
    taskBusy?"请等待当前任务结束或取消完成":
    status.save_service_ready===false?"/"+ns+"/optimize_and_save_map 未就绪，请检查 lio_backend":"";
  const dirs=useMemo(()=>directories.filter(name=>!name.startsWith(".")),[directories]);

  const openDirectory=(directory:string)=>void runBusy("读取项目目录",async()=>refreshDirectory(directory));
  const parentDirectory=browseDir===browseRoot?browseRoot:(browseDir.split("/").slice(0,-1).join("/")||".");
  const fileBrowser=<div style={{...styles.panel,marginBottom:8}}>
    <strong>项目文件管理器</strong>
    <div style={styles.muted}>机器人项目目录 / {browseDir==="."?"":browseDir}</div>
    <div style={styles.row}>
      <button style={styles.button} disabled={busy||(tab!=="road"&&!fresh)} onClick={()=>openDirectory(browseRoot)}>项目根目录</button>
      <button style={styles.button} disabled={busy||(tab!=="road"&&!fresh)||browseDir===browseRoot} onClick={()=>openDirectory(parentDirectory)}>上一级</button>
      <button style={styles.button} disabled={busy||(tab!=="road"&&!fresh)} onClick={()=>openDirectory(browseDir)}>刷新</button>
    </div>
    <div style={{maxHeight:230,overflow:"auto",border:"1px solid var(--color-border, #8993a3)",borderRadius:4,padding:4}}>
      {dirs.map(dir=><button key={"dir/"+dir} style={{...styles.button,display:"block",width:"100%",textAlign:"left",marginBottom:3}}
        disabled={busy||(tab!=="road"&&!fresh)} onClick={()=>openDirectory(joinPath(browseDir,dir))}>📁 {dir} /</button>)}
      {pcdFiles.map(file=><button key={"pcd/"+file} style={{...styles.button,display:"block",width:"100%",textAlign:"left",marginBottom:3}}
        disabled={busy||(tab!=="road"&&!fresh)} onClick={()=>selectPcd(file)}>{pcdPath===joinPath(browseDir,file)?"✓ ":""}{file}</button>)}
      {(mode!=="gps_navigation"||tab!=="navigation")&&yamlFiles.filter(file=>file==="map.yaml").map(file=><button key={file} style={{...styles.button,display:"block",width:"100%",textAlign:"left",marginBottom:3}}
        disabled={busy||(tab!=="road"&&!fresh)} onClick={()=>{selectDirectory(browseDir);if(tab==="navigation"&&mode==="network_nav")setMapSource("grid");}}>{file} · 栅格地图</button>)}
      {tab==="navigation"&&mode==="network_nav"&&tomogramFiles.map(file=><button key={"tomo/"+file} style={{...styles.button,display:"block",width:"100%",textAlign:"left",marginBottom:3}}
        disabled={busy||!fresh} onClick={()=>{if(browseDir!==mapDirectory){setMapDirectory(browseDir);setPcdPath("");}setMapSource("pcd");setTomogramPath(joinPath(browseDir,file));}}>{tomogramPath===joinPath(browseDir,file)?"✓ ":""}{file} · Tomogram</button>)}
      {!dirs.length&&!pcdFiles.length&&!yamlFiles.includes("map.yaml")&&!(tab==="navigation"&&mode==="network_nav"&&tomogramFiles.length)&&<div style={styles.muted}>当前目录暂无可选地图文件或子目录</div>}
    </div>
    <div style={styles.row}>
      <button style={styles.button} disabled={busy||(tab!=="road"&&!fresh)} onClick={()=>selectDirectory(browseDir)}>选用当前目录</button>
      {tab==="navigation"&&mode==="lidar_mapping"&&<button style={styles.button} disabled={busy||!fresh||running} onClick={()=>setMapOutputDir(joinPath(browseDir,"new_mapping"))}>在此新建地图</button>}
      {(tab==="navigation"||tab==="road")&&<button style={styles.button} disabled={busy} onClick={()=>void runBusy("加载静态地图",async()=>previewPcd(mapDirectory,pcdPath))}>预览 PCD</button>}
    </div>
    <div style={styles.muted}>所选：{pcdPath||mapDirectory}{tomogramPath&&" · "+tomogramPath}</div>
    {tab==="navigation"&&<div style={styles.muted}>运行 PCD：{String(status.active_pcd||"无")} · 预览：{String(status.preview_pcd||"无")}</div>}
  </div>;

  return <div className="outdoor-nav-studio-root" style={styles.root}>
    <style>{".outdoor-nav-studio-root button:disabled{opacity:0.42;cursor:not-allowed!important}.outdoor-nav-studio-root button:not(:disabled):hover{filter:brightness(0.95)}"}</style>
    <div style={{...styles.row,justifyContent:"space-between"}}>
      <div><strong style={{fontSize:16}}>机器人操作台 · {ns}</strong>
         <button type="button" style={styles.button} disabled={busy} onClick={()=>{
           if(window.confirm("切换机器人会清除本面板草稿和确认状态，但不会停止上一台机器人的任务。请同步切换原生 3D/视频布局。继续？"))onSwitch();
         }}>切换机器人</button>
       </div>
      <strong style={{color:fresh&&running?"#16a34a":"#a16207"}}>{!fresh?"未连接 / 状态过期":running?(({network_nav:"地图导航",gps_navigation:"GPS 导航",lidar_mapping:"LiDAR 建图"} as Record<string,string>)[activeMode]??activeMode):"待机"}</strong>
    </div>
    <div style={styles.panel}>
      <div>定位：<strong>{!fresh?"未知":status.localization_ready?"已就绪":status.initial_pose_ready?"可重定位":running?"等待就绪":"未启动"}</strong> · 任务：{String(status.task_state??"idle")}</div>
      <div style={styles.muted}>{String(status.message??"")}</div>
      <details><summary style={styles.muted}>权限与诊断状态</summary>
        <div>控制 {String(control)} · 运动 {String(status.motion_enabled??false)} · 地图写入 {String(writable)}</div>
        <div>后端 {backendStatus} · PID {String(status.launch_pid??0)} · 保存 {String(status.save_state??"")}</div>
        <div>外部导航节点：{(status.external_nodes as string[]|undefined)?.join(", ")||"无"}</div>
      </details>
    </div>
    <div style={styles.row}>
      {([["navigation","导航与建图"],["road","路网拓扑"],["logs","日志"]] as string[][]).map(([key,label])=>
        <button key={key} style={tab===key?styles.activeTab:styles.tab} onClick={()=>setTab(key!)}>{label}</button>)}
    </div>

    {(tab==="navigation"||tab==="map")&&running&&<label style={styles.row}><input type="checkbox" checked={confirmed} onChange={e=>setConfirmed(e.target.checked)}/> 已核对坐标、地图及现场安全（每次发送重新确认）</label>}
    {tab==="navigation"&&<>
      <div style={styles.panel}>
        <strong>模式与地图</strong>
        {mode==="network_nav"&&mapSource==="pcd"&&<div style={styles.row}>
          <strong>重定位状态：</strong>
          <span>{({
            waiting_map:"等待点云地图",
            waiting_initialpose:"等待初始位姿",
            relocalization_in_progress:"正在进行 NDT 重定位",
            localization_committed:"重定位成功 · map → odom 已建立",
            localization_failed:"重定位失败",
            localization_rejected:"匹配结果被拒绝",
            localization_rejected_initialpose_range:"匹配结果超出初始位姿范围",
            localization_cleared:"定位修正已清除",
            unavailable:"定位修正不可用"
          } as Record<string,string>)[backendStatus]??backendStatus}</span>
          <span style={styles.muted}>· 后端状态：{backendStatus}</span>
        </div>}
        <div style={styles.row}>
          <label style={styles.field}>运行模式<select style={styles.input} value={mode} disabled={busy||running} onChange={e=>setMode(e.target.value)}>
            <option value="network_nav">PCD / 栅格地图导航</option><option value="gps_navigation">GPS 导航</option><option value="lidar_mapping">LiDAR 建图</option>
          </select></label>
          {mode==="network_nav"&&<label style={styles.field}>地图来源<select style={styles.input} value={mapSource} disabled={busy} onChange={e=>setMapSource(e.target.value)}>
            <option value="pcd">PCD</option><option value="grid">栅格地图</option><option value="auto">自动</option>
          </select></label>}
          {mode==="network_nav"&&<label style={styles.field}>全局规划方式<select style={styles.input} value={globalPlannerMode} disabled={busy||running} onChange={e=>setGlobalPlannerMode(e.target.value)}>
            <option value="omni">现有全局规划器</option><option value="road">路网规划 + Omni A*</option>
          </select></label>}
        </div>
        {mode==="gps_navigation"&&<label style={styles.field}>全局规划方式<select style={styles.input} value={gpsPlannerMode} disabled={busy||running} onChange={e=>setGpsPlannerMode(e.target.value)}>
          <option value="omni">原 GPS 直线规划</option><option value="road">点云地图 / 路网 + Omni A*</option>
        </select></label>}
        {(mode==="network_nav"||mode==="lidar_mapping"||(mode==="gps_navigation"&&gpsPlannerMode==="road"))&&fileBrowser}
        {mode==="gps_navigation"&&gpsPlannerMode==="road"&&<div style={styles.panel}>
          <strong>GPS 路网标定</strong>
          <div style={styles.muted}>选用 PCD 所在目录的 net.yaml。第一参考节点为 ENU 和 PCD 预览原点，所有参考节点共同拟合地图偏转角。3D 固定坐标系选择 operator_preview。</div>
          {roadState?.directory===mapDirectory&&roadState.gps_references&&<div>
            参考节点 {roadState.gps_references.length} 个
            {roadState.gps_references[0]&&" · 原点节点 "+roadState.gps_references[0].node_id}
            {roadState.gps_road_alignment&&" · 偏转角 "+roadState.gps_road_alignment.yaw_deg.toFixed(3)+"° · RMS "+roadState.gps_road_alignment.rms.toFixed(3)+" m"}
            {roadState.gps_alignment_error&&" · "+roadState.gps_alignment_error}
            {roadState.dirty&&" · 未保存"}
          </div>}
          <div style={styles.muted}>{roadReady?"在右侧 3D 面板 Select 路网节点，然后输入经纬高。":"先预览所选 PCD，加载对应路网。没有路网可进入路网拓扑新建。"} </div>
          {roadReady&&selectedRoadNode!==undefined&&<div style={styles.row}>
            <span>节点 {selectedRoadNode}</span>
            {([["latitude","纬度"],["longitude","经度"],["altitude","高度 (m)"]] as const).map(([key,label])=><label key={key} style={styles.field}>{label}
              <input style={styles.input} value={roadGps[key]} disabled={busy||!writable} onChange={e=>setRoadGps(old=>({...old,[key]:e.target.value}))}/></label>)}
          </div>}
          <div style={styles.row}>
            <button style={styles.button} disabled={busy||!writable||!roadReady||selectedRoadNode===undefined} onClick={setRoadGpsReference}>添加 / 更新参考节点</button>
            <button style={styles.button} disabled={busy||!writable||!roadReady||!selectedRoadGps} onClick={()=>void roadEdit("remove_gps_reference",JSON.stringify({node_id:selectedRoadNode}))}>删除参考节点</button>
            <button style={{...styles.button,...styles.primary}} disabled={busy||!writable||!roadReady||!roadState?.dirty} onClick={()=>void saveRoadNetwork()}>保存 net.yaml</button>
            <button style={styles.button} disabled={busy||running} onClick={()=>setTab("road")}>编辑路网拓扑</button>
          </div>
          <div style={{maxHeight:120,overflow:"auto"}}>
            {roadReady&&roadState?.gps_references?.map((r,i)=><div key={r.node_id}>节点 {r.node_id}{i===0?"（原点）":""} · {r.latitude.toFixed(8)}, {r.longitude.toFixed(8)}, {r.altitude.toFixed(3)} m</div>)}
          </div>
          <div style={styles.muted}>{roadPickFeedback}</div>
        </div>}
        <details><summary>高级：手动地图路径 / 地图编辑目录</summary>
          <div style={styles.row}>
            <label style={styles.field}>地图目录<input style={styles.input} value={mapDirectory} disabled={busy} onChange={e=>setMapDirectory(e.target.value)}/></label>
            <label style={styles.field}>PCD 路径<input style={styles.input} value={pcdPath} disabled={busy} onChange={e=>setPcdPath(e.target.value)}/></label>
            <label style={styles.field}>层析地图路径<input style={styles.input} value={tomogramPath} disabled={busy} onChange={e=>setTomogramPath(e.target.value)}/></label>
          </div>
        </details>
        {mode==="lidar_mapping"&&<>
          <div style={styles.row}>
            <label style={styles.field}>建图输出目录<input style={styles.input} value={mapOutputDir} onChange={e=>setMapOutputDir(e.target.value)}/></label>
            <label style={styles.field}>旧 PCD（可选）<input style={styles.input} value={oldPcdPath} onChange={e=>{const path=e.target.value;setOldPcdPath(path);setPcdPath(path);if(path.includes("/"))setMapDirectory(path.slice(0,path.lastIndexOf("/")));}}/></label>
          </div>
          <div style={styles.row}>
            <label><input type="checkbox" checked={enableAreaSearch} onChange={e=>setEnableAreaSearch(e.target.checked)}/> 区域搜索可用</label>
            <label><input type="checkbox" checked={pcdOnly} onChange={e=>setPcdOnly(e.target.checked)}/> 仅保存 PCD</label>
          </div>
        </>}
        <div style={styles.row}>
          <button style={{...styles.button,...styles.primary}} disabled={busy||running||!control||taskBusy||Boolean((status.external_nodes as string[]|undefined)?.length)} onClick={()=>void startMode()}>启动模式</button>
          <button style={{...styles.button,...styles.danger}} disabled={busy||!running||!control} onClick={()=>void stopMode()}>停止模式{activeMode==="lidar_mapping"?"并保存":""}</button>
          <button style={styles.button} disabled={busy||!control||!taskBusy} onClick={()=>void cancelTask()}>取消任务</button>
          {running&&<details><summary>{activeMode==="lidar_mapping"?"高级：不保存退出":"高级：结束导航进程"}</summary>
            <label><input type="checkbox" checked={discard} onChange={e=>setDiscard(e.target.checked)}/> {activeMode==="lidar_mapping"?"确认丢弃本次建图":"确认结束管理器启动的导航"}</label>
            <button style={{...styles.button,...styles.danger}} disabled={busy||!control||!discard} onClick={()=>void stopMode(true)}>{activeMode==="lidar_mapping"?"不保存退出（非急停）":"结束导航进程（非急停）"}</button>
          </details>}
          {mode==="lidar_mapping"&&<button style={styles.button} disabled={busy||Boolean(saveBlock)} onClick={()=>void saveMapping()}>保存优化 PCD</button>}
          {mode==="lidar_mapping"&&saveBlock&&<span style={styles.muted}>{saveBlock}</span>}
        </div>
      </div>
      {mode==="gps_navigation"&&<div style={styles.panel}>
        <strong>GPS 点管理</strong>
        <div style={styles.muted}>项目目录 / {gpsPoints?.directory||browseRoot}</div>
        <div style={styles.row}>
          <button style={styles.button} disabled={busy} onClick={()=>void gpsPointAction("load",browseRoot,"")}>项目根目录</button>
          <button style={styles.button} disabled={busy||!gpsPoints?.directory||gpsPoints.directory===browseRoot} onClick={()=>void gpsPointAction("load",gpsPoints?.directory.split("/").slice(0,-1).join("/")||".","")}>上一级</button>
          <button style={styles.button} disabled={busy} onClick={()=>void gpsPointAction("load")}>刷新</button>
        </div>
        <div style={{maxHeight:200,overflow:"auto",border:"1px solid var(--color-border, #8993a3)",borderRadius:4,padding:4}}>
          {gpsPoints?.directories.map(dir=><button key={dir} style={{...styles.button,display:"block",width:"100%",textAlign:"left",marginBottom:3}} disabled={busy} onClick={()=>void gpsPointAction("load",joinPath(gpsPoints.directory,dir),"")}>📁 {dir} /</button>)}
          {gpsPoints?.files.map(file=><button key={file} style={{...styles.button,...(file===gpsPoints.filename?styles.primary:{}),display:"block",width:"100%",textAlign:"left",marginBottom:3}} disabled={busy} onClick={()=>void gpsPointAction("load",gpsPoints.directory,file)}> {file}</button>)}
          {!gpsPoints?.directories.length&&!gpsPoints?.files.length&&<div style={styles.muted}>当前文件夹为空</div>}
        </div>
        <div style={styles.row}>
          <input style={{...styles.input,flex:1,width:"auto"}} value={gpsFolderName} onChange={e=>setGpsFolderName(e.target.value)} placeholder="新文件夹名称"/>
          <button style={styles.button} disabled={busy||!gpsFolderName.trim()||!status.map_write_enabled} onClick={()=>void gpsPointAction("create_folder")}>新建文件夹</button>
        </div>
        <div style={styles.row}>
          <input style={{...styles.input,flex:1,width:"auto"}} value={gpsFileName} onChange={e=>setGpsFileName(e.target.value)} placeholder="新 JSON 名称"/>
          <button style={styles.button} disabled={busy||!gpsFileName.trim()||!status.map_write_enabled} onClick={()=>void gpsPointAction("create_json")}>新建 JSON</button>
        </div>
        {gpsPoints?.filename&&<div style={styles.muted}>
          {gpsPoints.directory}/{gpsPoints.filename} · {gpsPoints.points.length} 个点
          {gpsPoints.reference?" · "+(gpsPoints.reference_source==="active"?"运行参考原点":gpsPoints.reference_source==="preview"?"路网预览参考原点":"配置参考原点")+" "+gpsPoints.reference.join(", "):" · "+(gpsPoints.reference_message||"未取得参考原点")}
        </div>}
        <label style={styles.field}>选择常用点<select style={styles.input} value={gpsSelected} onChange={e=>{
          const point=gpsPoints?.points.find(p=>p.id===e.target.value);
          if(point)selectGpsPoint(point);else resetGpsPoint();
        }}>
          <option value="">手动输入 / 新建点</option>
          {gpsPoints?.points.map(p=><option key={p.id} value={p.id}>{p.note||"未命名"} · {p.latitude.toFixed(7)}, {p.longitude.toFixed(7)}, {p.altitude} m</option>)}
        </select></label>
        <div style={styles.row}>
          {([["latitude","纬度"],["longitude","经度"],["altitude","高度 (m)"]] as const).map(([key,label])=><label key={key} style={styles.field}>{label}
            <input style={styles.input} value={gps[key]} onChange={e=>setGps(old=>({...old,[key]:e.target.value}))}/></label>)}
        </div>
        <label style={styles.field}>备注<input style={styles.input} value={gpsNote} onChange={e=>setGpsNote(e.target.value)} placeholder="例如：大门东侧"/></label>
        <div style={styles.row}>
          <button style={styles.button} disabled={busy} onClick={resetGpsPoint}>新建点</button>
          <button style={styles.button} disabled={busy||!gpsPoints?.filename||!status.map_write_enabled} onClick={()=>void gpsPointAction(gpsSelected?"update":"create")}>{gpsSelected?"保存修改":"保存新点"}</button>
          <button style={styles.button} disabled={busy||!gpsSelected||!status.map_write_enabled} onClick={()=>void gpsPointAction("delete")}>删除点</button>
        </div>
        <div style={styles.muted}>可在地图与路径 3D 面板用 Select 点击绿色 GPS 点或备注；选中只填充坐标，不发送导航目标。</div>
      </div>}
      {mode==="gps_navigation"&&<div style={styles.panel}>
        <strong>任务执行</strong>
        <label style={styles.field}>任务类型<select style={styles.input} value={gpsTaskType} disabled={taskBusy||busy} onChange={e=>{
          setGpsTaskType(e.target.value);setGpsChecked([]);setTaskPoints(old=>e.target.value==="single"?old.slice(0,1):e.target.value==="patrol_line"?old.slice(0,2):old);setConfirmed(false);
        }}><option value="single">140 · 单点导航</option><option value="patrol_line">141 · 两点往返巡线</option><option value="multi_point">145 · 多航点导航</option></select></label>
        <div style={styles.muted}>从上方打开的 JSON 逐个勾选航点，可切换不同文件继续添加。</div>
        <div style={{maxHeight:180,overflow:"auto"}}>
          {gpsPoints?.points.map(p=><label key={p.id} style={{display:"block",padding:4}}>
            <input type="checkbox" checked={gpsChecked.includes(p.id)} disabled={taskBusy||busy} onChange={e=>setGpsChecked(old=>e.target.checked?(gpsTaskType==="single"?[p.id]:[...old,p.id]):old.filter(id=>id!==p.id))}/>
            {p.note||"未命名"} · {p.latitude.toFixed(7)}, {p.longitude.toFixed(7)}, {p.altitude} m
          </label>)}
        </div>
        <button style={styles.button} disabled={taskBusy||busy||!gpsChecked.length} onClick={()=>addTaskPoints(gpsChecked.map(id=>gpsPoints?.points.find(p=>p.id===id)).filter((p):p is GpsPoint=>p!==undefined))}>添加选中点</button>
        <div style={styles.row}>
          {([["latitude","纬度"],["longitude","经度"],["altitude","高度 (m)"],["note","备注"]] as const).map(([key,label])=><label key={key} style={styles.field}>{label}
            <input style={styles.input} disabled={taskBusy||busy} value={manualTaskPoint[key]} onChange={e=>setManualTaskPoint(old=>({...old,[key]:e.target.value}))}/></label>)}
          <button style={styles.button} disabled={taskBusy||busy} onClick={addManualTaskPoint}>添加手动点</button>
        </div>
        <div>任务航点（{taskPoints.length}）{gpsTaskType==="patrol_line"?" · 两点往返一轮（先到最近端点）":gpsTaskType==="multi_point"?" · 按列表顺序依次到达":""}</div>
        {taskPoints.map((point,index)=><div key={index} style={styles.row}>
          <span style={{flex:1}}>{index+1}. {point.note||"手动点"} · {point.latitude.toFixed(7)}, {point.longitude.toFixed(7)}, {point.altitude} m</span>
          <button style={styles.button} disabled={busy||taskBusy||index===0} onClick={()=>moveTaskPoint(index,-1)}>上移</button>
          <button style={styles.button} disabled={busy||taskBusy||index===taskPoints.length-1} onClick={()=>moveTaskPoint(index,1)}>下移</button>
          <button style={styles.button} disabled={busy||taskBusy} onClick={()=>{setTaskPoints(old=>old.filter((_,i)=>i!==index));setConfirmed(false);}}>删除</button>
        </div>)}
        <div style={styles.row}>
          <button style={{...styles.button,...styles.primary}} disabled={busy||!running||activeMode!=="gps_navigation"||!movement||!confirmed||!taskPoints.length||(gpsTaskType==="single"&&taskPoints.length!==1)||(gpsTaskType==="patrol_line"&&taskPoints.length!==2)} onClick={()=>void sendGpsTask()}>发送任务</button>
          <button style={styles.button} disabled={busy||!control||!taskBusy} onClick={()=>void cancelTask()}>取消任务</button>
        </div>
        <div>任务状态：{String(status.task_state||"idle")} · {String(status.message||"")}</div>
        <div>进度：{String((status.progress as {progress?:number;phase?:string}|undefined)?.progress??0)}% · {String((status.progress as {phase?:string}|undefined)?.phase||"")}</div>
      </div>}
      {mode==="lidar_mapping"&&(enableAreaSearch||running)&&<div style={styles.panel}><strong>ENU 区域搜索</strong><div style={styles.row}>
        {(["x","y","length","width","yaw"] as const).map(key=><label key={key} style={styles.field}>{key}
          <input style={styles.input} value={area[key]} onChange={e=>setArea(old=>({...old,[key]:e.target.value}))}/></label>)}
        <button style={{...styles.button,...styles.primary}} disabled={busy||!running||!movement||!confirmed} onClick={()=>void startAreaSearch()}>开始区域搜索</button>
      </div></div>}
      {(mode==="network_nav"||mode==="lidar_mapping")&&<div style={styles.panel}><strong>{mode==="lidar_mapping"?"旧图重定位":"定位与导航目标"}</strong><div style={styles.row}>
        <button style={styles.button} disabled={busy||!initialPose||!control||!status.initial_pose_ready||!confirmed} onClick={()=>void sendInitialPose()}>发送初始位姿</button>
        {mode==="network_nav"&&<button style={{...styles.button,...styles.primary}} disabled={busy||!goalPose||!movement||!confirmed||activeMode!=="network_nav"} onClick={()=>void sendGoal()}>发送导航目标</button>}
      </div>
      <div>初始位姿：{initialPose?"x="+initialPose.x.toFixed(3)+", y="+initialPose.y.toFixed(3)+", yaw="+(initialPose.yaw*180/Math.PI).toFixed(1)+"°":"未选择"}</div>
      {mode==="network_nav"&&<div>导航目标：{goalPose?"x="+goalPose.x.toFixed(3)+", y="+goalPose.y.toFixed(3)+", yaw="+(goalPose.yaw*180/Math.PI).toFixed(1)+"°":"未选择"}</div>}
      <details><summary>手动坐标与高度</summary>
      <div style={styles.row}>
        {(["x","y","z","yaw"] as const).map(key=><label key={"initial-"+key} style={styles.field}>初始位姿 {key}{key==="yaw"?" (°)":""}
          <input style={styles.input} value={initialFields[key]} onChange={e=>setInitialFields(old=>({...old,[key]:e.target.value}))}/></label>)}
        <button style={styles.button} onClick={applyInitialFields}>应用初始坐标</button>
      </div>
      {mode==="network_nav"&&<div style={styles.row}>
        {(["x","y","z","yaw"] as const).map(key=><label key={"goal-"+key} style={styles.field}>目标 {key}{key==="yaw"?" (°)":""}
          <input style={styles.input} value={goalFields[key]} onChange={e=>setGoalFields(old=>({...old,[key]:e.target.value}))}/></label>)}
        <button style={styles.button} onClick={applyGoalFields}>应用目标坐标</button>
      </div>}
      </details>
      <div style={styles.muted}>PCD 选点：3D 的 Fixed / Display frame 选 {mapFrame}，Publish 类型选择 2D pose estimate（初始位姿）或 2D pose（目标），在地图上拖出朝向。只回填草稿，不会自动发送。Z 高度请手动核对；无栅格地图也可使用 3D 选点。</div>
      <details><summary style={styles.muted}>发送条件</summary><div style={styles.muted}>机器人端检查 TF、定位就绪、实际地图一致性和当前代价地图硬障碍；未知区域由规划器原有策略处理。</div></details></div>}
    </>}

    {tab==="map"&&<div style={styles.panel}>
      <strong>二维栅格地图编辑</strong>
      {fileBrowser}
      <div style={styles.row}>
        <button style={styles.button} disabled={busy} onClick={()=>void loadEditableMap()}>加载当前地图</button>
        <button style={styles.button} disabled={!history.length} onClick={undo}>撤销</button>
        <button style={styles.button} disabled={!future.length} onClick={redo}>重做</button>
        <label style={styles.field}>新地图目录名<input style={styles.input} value={outputName} onChange={e=>setOutputName(e.target.value)}/></label>
        <button style={{...styles.button,...styles.primary}} disabled={busy||!grid||!writable||!mapRevision||loadedDirectory!==mapDirectory} onClick={()=>void saveEditedMap()}>另存为新地图</button>
      </div>
      <div style={styles.row}>
        <label style={styles.field}>工具<select style={styles.input} value={tool} onChange={e=>setTool(e.target.value)}>
          <option value="initialpose">初始位姿</option><option value="goal">导航目标</option><option value="paint">绘制障碍</option>
          <option value="erase">擦除 / 自由空间</option><option value="unscan">设为未知</option><option value="keepout">禁区遮罩</option><option value="clear-keepout">擦除禁区</option>
        </select></label>
        <label style={styles.field}>图形<select style={styles.input} value={shape} onChange={e=>setShape(e.target.value)}>
          <option value="point">笔刷</option><option value="line">直线</option><option value="rect">矩形</option><option value="polygon">多边形</option>
        </select></label>
        <label style={styles.field}>笔刷半径<input style={styles.input} type="number" min="1" max="60" value={brush} onChange={e=>setBrush(Math.max(1,Math.min(60,Number(e.target.value))))}/></label>
        <label><input type="checkbox" checked={fill} onChange={e=>setFill(e.target.checked)}/> 区域填充</label>
        {shape==="polygon"&&<button style={styles.button} onClick={finishPolygon}>完成多边形</button>}
        <button style={styles.button} onClick={()=>setPolygonDraft([])}>清除草稿</button>
      </div>
      <canvas ref={canvasRef} width={900} height={560} style={styles.canvas}
        onPointerDown={pointerDown} onPointerMove={pointerMove} onPointerUp={pointerUp} onPointerCancel={()=>{dragStart.current=undefined;dragCells.current=[];}} onDoubleClick={finishPolygon}/>
      <div style={styles.muted}>{grid?grid.info.width+" × "+grid.info.height+", "+grid.info.resolution.toFixed(3)+" m/cell":"尚未加载 map.yaml/PGM"} · 红色为禁区遮罩；保存时禁区合并为占据栅格。路网编辑：先在路网页选中节点，再选择“路网节点选点”并在地图上点击以移动节点。</div>
      <div style={styles.row}>
        <label style={styles.field}>平移 X<input style={styles.input} value={translate.x} onChange={e=>setTranslate(old=>({...old,x:e.target.value}))}/></label>
        <label style={styles.field}>平移 Y<input style={styles.input} value={translate.y} onChange={e=>setTranslate(old=>({...old,y:e.target.value}))}/></label>
        <button style={styles.button} disabled={!grid} onClick={()=>transformMap(false)}>应用平移</button>
        <label style={styles.field}>旋转角度 °<input style={styles.input} value={translate.yaw} onChange={e=>setTranslate(old=>({...old,yaw:e.target.value}))}/></label>
        <button style={styles.button} disabled={!grid} onClick={()=>transformMap(true)}>绕中心旋转</button>
      </div>
      <div style={styles.row}>
        <button style={styles.button} disabled={busy||!initialPose||!control||!status.initial_pose_ready||!confirmed} onClick={()=>void sendInitialPose()}>发送初始位姿</button>
        <button style={{...styles.button,...styles.primary}} disabled={busy||!goalPose||!movement||!confirmed||activeMode!=="network_nav"} onClick={()=>void sendGoal()}>发送导航目标</button>
      </div>
    </div>}

    {tab==="road"&&<div style={styles.panel}>
      <strong>3D 路网编辑</strong>
      {fileBrowser}
      <div style={styles.row}>
        {([["select","选择"],["add","添加节点"],["connect","连接节点"],["move","移动节点"]] as const).map(([mode,label])=>
          <button key={mode} style={roadState?.mode===mode?styles.activeTab:styles.button}
            disabled={busy||!roadReady} onClick={()=>void roadEdit("set_mode",mode)}>{label}</button>)}
      </div>
      <div style={styles.row}>
        <button style={roadState?.mode==="delete_node"?styles.activeTab:styles.button} disabled={busy||!roadReady} onClick={()=>void roadEdit("delete_node")}>{roadState?.mode==="delete_node"?"退出删点":"删除节点"}</button>
        <button style={roadState?.mode==="delete_edge"?styles.activeTab:styles.button} disabled={busy||!roadReady} onClick={()=>void roadEdit("delete_edge")}>{roadState?.mode==="delete_edge"?"退出删线":"删除线段"}</button>
        <button style={styles.button} disabled={busy||!roadReady||!roadState?.selected} onClick={()=>void roadEdit("clear_selection")}>取消选中</button>
        <button style={styles.button} disabled={busy||!roadReady||!roadState?.undo} onClick={()=>void roadEdit("undo")}>撤销</button>
        <button style={styles.button} disabled={busy||!roadReady||!roadState?.dirty} onClick={()=>void roadEdit("discard")}>放弃修改</button>
        <button style={{...styles.button,...styles.primary}} disabled={busy||!roadState?.directory||Boolean(roadState.error)||!status.map_write_enabled} onClick={()=>void saveRoadNetwork()}>保存 net.yaml</button>
      </div>
      {roadState?.directory&&<div style={styles.muted}>
        {roadState.directory} ·
        节点 {roadState.nodes} · 边 {roadState.edges} · {roadState.dirty?"未保存":"未修改"}
        {roadState.selected&&" · 选中 "+(roadState.selected[0]==="node"?"节点 ":"线段 ")+roadState.selected[1]}
        {roadState.error&&" · "+roadState.error}
        {roadState.source==="road_network.json"&&" · 旧 JSON 拓扑导入，保存为 net.yaml；旧文件保留"}
      </div>}
      <div style={styles.panel}>
        <strong>GPS 参考节点（{roadState?.gps_references?.length??0}）</strong>
        <div style={styles.muted}>选中实际测量位置对应的路网节点，填写经纬高。至少两个不同位置即可自动求解；更多参考节点会一起拟合。移动或删除节点会清除其 GPS 参考。</div>
        {selectedRoadNode!==undefined&&<div style={styles.row}>
          <span>节点 {selectedRoadNode}</span>
          {([["latitude","纬度"],["longitude","经度"],["altitude","高度 (m)"]] as const).map(([key,label])=><label key={key} style={styles.field}>{label}
            <input style={styles.input} value={roadGps[key]} disabled={busy||!status.map_write_enabled} onChange={e=>setRoadGps(old=>({...old,[key]:e.target.value}))}/></label>)}
          <button style={styles.button} disabled={busy||!roadReady||!status.map_write_enabled} onClick={setRoadGpsReference}>设置 / 更新参考节点</button>
          <button style={styles.button} disabled={busy||!roadReady||!status.map_write_enabled||!selectedRoadGps} onClick={()=>void roadEdit("remove_gps_reference",JSON.stringify({node_id:selectedRoadNode}))}>取消 GPS 参考</button>
        </div>}
        <div style={{maxHeight:150,overflow:"auto"}}>
          {roadState?.gps_references?.map((r,i)=><div key={r.node_id}>节点 {r.node_id}{i===0?"（预览 / ENU 原点）":""} · {r.latitude.toFixed(8)}, {r.longitude.toFixed(8)}, {r.altitude.toFixed(3)} m</div>)}
        </div>
        {roadState?.gps_road_alignment?<div>
          <div>ENU 原点：{roadState.gps_road_alignment.origin.map((v,i)=>v.toFixed(i===2?3:8)).join(", ")}</div>
          <div>地图偏转角：{roadState.gps_road_alignment.yaw_deg.toFixed(3)}°</div>
          <div>固定原点拟合 RMS：{roadState.gps_road_alignment.rms.toFixed(3)} m · 最大残差 {roadState.gps_road_alignment.max_error.toFixed(3)} m</div>
        </div>:<div style={styles.muted}>{(roadState?.gps_references?.length??0)<2?"至少需要两个 GPS 参考节点":roadState?.gps_alignment_error||"等待配准结果"}</div>}
      </div>
      <div style={styles.muted}>{roadPickFeedback}</div>
      <div style={styles.muted}>{roadState?.mode==="delete_node"?"删点模式：直接点击节点（Select），或发布节点附近的 2D point；同时删除相连线段。":roadState?.mode==="delete_edge"?"删线模式：直接点击线段（Select），或发布线段附近的 2D point；保留两端节点。":roadState?.mode==="add"?"新增：3D 面板 Publish → 2D point，点击新节点位置。":roadState?.mode==="connect"?(roadState.selected?.[0]==="node"?"连接：已选起点，使用 3D Select 点击终点。":"连接：使用 3D Select 依次点击两个节点。"):roadState?.mode==="move"?"移动：3D Select 选节点，再用 Publish → 2D point 点击新位置。":"选择：使用 3D 面板右侧 Select，直接点击节点或线段。若点云遮挡，可暂时隐藏预览点云，或使用 2D point 吸附选择。"}
        {(roadState?.mode==="add"||roadState?.mode==="move"||roadState?.mode==="delete_node"||roadState?.mode==="delete_edge")&&" 发布话题 /"+ns+"/operator/pick_road_node。"}</div>
    </div>}

    {tab==="logs"&&<div style={styles.panel}>
      <div style={styles.row}><strong>机器人管理日志</strong><button style={styles.button} onClick={()=>setLogs([])}>清空</button></div>
      <div style={{maxHeight:520,overflow:"auto",fontFamily:"monospace",fontSize:11}}>
        {logs.map((row,index)=><div key={index} style={{padding:"3px 0",borderBottom:"1px solid var(--color-border, #8993a3)",
          color:row.level==="error"?"#ef4444":row.level==="warning"?"#d97706":"var(--color-text-primary, inherit)"}}>
          {row.level.toUpperCase()} {row.message}
        </div>)}
        {!logs.length&&<div style={styles.muted}>尚未收到管理节点日志。</div>}
      </div>
    </div>}

    <div style={styles.panel}><strong>操作反馈</strong><div style={{whiteSpace:"pre-wrap",marginTop:4}}>{message}</div>
      <div style={styles.muted}>本面板只调用白名单 manager 服务。导航速度指令不经 Foxglove 转发。</div></div>
  </div>;
}

function NamespacePicker({context,onSelect}:{context:PanelExtensionContext;onSelect:(ns:string)=>void}):ReactElement{
  const [available,setAvailable]=useState<string[]>([]);
  const [selected,setSelected]=useState("");
  useLayoutEffect(()=>{
    context.watch("topics");
    context.onRender=(state,done)=>{
      try{
        if(state.topics!==undefined)setAvailable(managerNamespaces(state.topics.map(topic=>topic.name)));
      }finally{done();}
    };
    return ()=>{context.onRender=undefined;context.subscribe([]);};
  },[context]);
  const valid=isRobotNamespace(selected);
  return <div style={styles.root}>
    <strong style={{fontSize:16}}>选择目标机器人</strong>
    <p>从当前连接发现的 manager/status 选择机器人。未选择前不会订阅控制状态或调用服务。</p>
    {available.map(name=><button key={name} style={{...styles.button,marginRight:8,marginBottom:8}} onClick={()=>setSelected(name)}>{name}</button>)}
    {!available.length&&<p style={styles.muted}>等待发现机器人；也可明确输入命名空间。</p>}
    <label style={styles.field}>机器人命名空间<input style={styles.input} value={selected} onChange={event=>setSelected(event.target.value)} placeholder="robot_2"/></label>
    <button style={{...styles.button,...styles.primary,marginTop:8}} disabled={!valid} onClick={()=>{if(valid)onSelect(selected);}}>确认选择 {valid?selected:""}</button>
    <p style={styles.muted}>原生 3D、图像和图表面板请导入相同命名空间的布局；切换本面板不会自动重写其他面板。</p>
  </div>;
}

function RobotSelection({context}:{context:PanelExtensionContext}):ReactElement{
  const [ns,setNamespace]=useState<string>(()=>{
    const value=(context.initialState as {namespace?:unknown}|undefined)?.namespace;
    return isRobotNamespace(value)?value:"";
  });
  const select=(name:string)=>{
    if(!isRobotNamespace(name))return;
    context.saveState({namespace:name});
    setNamespace(name);
  };
  const clear=()=>{context.saveState({namespace:""});setNamespace("");};
  return ns?<OutdoorNavStudioPanel key={ns} context={context} ns={ns} onSwitch={clear}/>:<NamespacePicker context={context} onSelect={select}/>;
}

export function initOutdoorNavStudioPanel(context: PanelExtensionContext): () => void {
  const root=createRoot(context.panelElement);
  root.render(<RobotSelection context={context}/>);
  return ()=>root.unmount();
}
