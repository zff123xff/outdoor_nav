import type { PanelExtensionContext } from "@foxglove/extension";
import { useLayoutEffect, useMemo, useRef, useState } from "react";
import type { CSSProperties, ReactElement } from "react";
import { createRoot } from "react-dom/client";

const LEVELS = ["DEBUG","INFO","WARN","ERROR","FATAL","UNKNOWN"] as const;
type Level = typeof LEVELS[number];
type LogRow = { id: number; node: string; level: Level; message: string; time: string };
const MAX_ROWS=1500;
const field: CSSProperties={display:"flex",flexDirection:"column",gap:4,minWidth:120,flex:1};
const control: CSSProperties={width:"100%",boxSizing:"border-box",minHeight:30,padding:"5px 8px",border:"1px solid var(--color-border, #8993a3)",borderRadius:4,background:"var(--color-panel, transparent)",color:"inherit"};
const button: CSSProperties={...control,width:"auto",cursor:"pointer"};

function logLevel(value: unknown): Level {
  switch(value){
    case 10: return "DEBUG";
    case 20: return "INFO";
    case 30: return "WARN";
    case 40: return "ERROR";
    case 50: return "FATAL";
    default: return "UNKNOWN";
  }
}

function formatStamp(value: unknown): string {
  if(!value||typeof value!=="object")return "";
  const stamp=value as {sec?:unknown;nanosec?:unknown;nsec?:unknown};
  const nsec=stamp.nanosec??stamp.nsec;
  if(typeof stamp.sec!=="number"||!Number.isFinite(stamp.sec)||typeof nsec!=="number"||!Number.isFinite(nsec))return "";
  const time=new Date(stamp.sec*1000+nsec/1e6);
  if(!Number.isFinite(time.getTime()))return "";
  return time.toLocaleTimeString([], {hour:"2-digit",minute:"2-digit",second:"2-digit",hour12:false})+"."+String(time.getMilliseconds()).padStart(3,"0");
}

function parseLog(value: unknown,id: number): LogRow|undefined {
  if(!value||typeof value!=="object")return undefined;
  const row=value as Record<string,unknown>;
  if(typeof row.name!=="string"||!row.name.trim()||typeof row.msg!=="string")return undefined;
  return {id,node:row.name,level:logLevel(row.level),message:row.msg,time:formatStamp(row.stamp)};
}

function RuntimeLogPanel({context}:{context:PanelExtensionContext}): ReactElement {
  const [logs,setLogs]=useState<LogRow[]>([]);
  const [node,setNode]=useState("");
  const [level,setLevel]=useState<""|Level>("");
  const [search,setSearch]=useState("");
  const [follow,setFollow]=useState(true);
  const sequence=useRef(0);
  const scroll=useRef<HTMLDivElement>(null);
  const nodes=useMemo(()=>Array.from(new Set([...logs.map(row=>row.node),...(node?[node]:[])])).sort(),[logs,node]);
  const visible=useMemo(()=>{
    const query=search.trim().toLowerCase();
    return logs.filter(row=>(!node||row.node===node)&&(!level||row.level===level)&&(!query||row.message.toLowerCase().includes(query)||row.node.toLowerCase().includes(query)));
  },[logs,node,level,search]);

  useLayoutEffect(()=>{
    context.subscribe([{topic:"/rosout"}]);
    context.watch("currentFrame");
    context.watch("didSeek");
    context.onRender=(renderState,done)=>{
      try{
        const incoming:LogRow[]=[];
        for(const event of renderState.currentFrame??[]){
          if(event.topic!=="/rosout")continue;
          const row=parseLog(event.message,sequence.current++);
          if(row)incoming.push(row);
        }
        const didSeek=renderState.didSeek===true;
        if(didSeek||incoming.length){
          setLogs(old=>[...(didSeek?[]:old),...incoming].slice(-MAX_ROWS));
        }
      }finally{done();}
    };
    return ()=>{context.onRender=undefined;context.subscribe([]);};
  },[context]);

  useLayoutEffect(()=>{
    if(follow&&scroll.current)scroll.current.scrollTop=scroll.current.scrollHeight;
  },[visible,follow]);

  return <div style={{height:"100%",boxSizing:"border-box",display:"flex",flexDirection:"column",padding:10,gap:8,fontFamily:"sans-serif",fontSize:13,color:"var(--color-text-primary, inherit)"}}>
    <div style={{display:"flex",gap:8,flexWrap:"wrap",alignItems:"end"}}>
      <label style={field}>节点 / Logger<select style={control} value={node} onChange={e=>setNode(e.target.value)}>
        <option value="">全部节点</option>{nodes.map(name=><option key={name} value={name}>{name}</option>)}
      </select></label>
      <label style={field}>日志等级<select style={control} value={level} onChange={e=>setLevel(e.target.value as ""|Level)}>
        <option value="">全部等级</option>{LEVELS.map(name=><option key={name} value={name}>{name}</option>)}
      </select></label>
      <label style={{...field,flex:2}}>关键词<input style={control} placeholder="TEB_STAGE_PERF / FAST_LIO…" value={search} onChange={e=>setSearch(e.target.value)}/></label>
      <button style={button} onClick={()=>{setNode("");setLevel("");setSearch("");}}>重置筛选</button>
      <button style={button} onClick={()=>setLogs([])}>清空</button>
    </div>
    <div style={{display:"flex",alignItems:"center",justifyContent:"space-between",gap:8,fontSize:12}}>
      <span>显示 {visible.length} / {logs.length} 条 · /rosout · 最多保留 {MAX_ROWS} 条</span>
      <label><input type="checkbox" checked={follow} onChange={e=>setFollow(e.target.checked)}/> 自动滚动</label>
    </div>
    <div ref={scroll} style={{flex:1,minHeight:0,overflow:"auto",border:"1px solid var(--color-border, #8993a3)",borderRadius:4,padding:6,fontFamily:"monospace",fontSize:12}}>
      {visible.map(row=><div key={row.id} style={{padding:"4px 2px",borderBottom:"1px solid var(--color-border, #8993a3)",whiteSpace:"pre-wrap",overflowWrap:"anywhere",color:row.level==="ERROR"||row.level==="FATAL"?"#ef4444":row.level==="WARN"?"#d97706":"inherit"}}>
        [{row.level}]{row.time&&" ["+row.time+"]"} [{row.node}] {row.message}
      </div>)}
      {!visible.length&&<div>{logs.length?"没有符合当前筛选条件的日志。":"尚未收到 /rosout 日志，请检查连接和话题。"}</div>}
    </div>
  </div>;
}

export function initRuntimeLogPanel(context: PanelExtensionContext): () => void {
  const root=createRoot(context.panelElement);
  root.render(<RuntimeLogPanel context={context}/>);
  return ()=>root.unmount();
}
