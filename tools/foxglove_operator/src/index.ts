import type { ExtensionContext, PanelExtensionContext } from "@foxglove/extension";

type Dict = Record<string, unknown>;
type MapInfo = { directory: string; pcd: string; grid: boolean; tomograms: string[] };
type Grid = {
  directory: string; revision: string; width: number; height: number;
  resolution: number; origin: [number, number, number]; cells: string; mask?: string;
};
type Status = {
  control_enabled: boolean; motion_enabled: boolean; map_write_enabled: boolean;
  running: boolean; localization_ready: boolean; stopping: boolean;
  mode: string; map_directory: string; map_source: string;
  task_id: string; task_state: string; message: string; save_state: string;
  progress: Dict; external_nodes: string[];
};
type Rpc = { success: boolean; message: string; result_json: string };
type Tool = "initial" | "goal" | "occupied" | "free" | "unknown" | "keepout" | "erase";
type Pixel = { x: number; y: number };
type Snapshot = { cells: Uint8Array; mask: Uint8Array };
const BUSY = new Set(["checking", "sending", "active", "canceling"]);

function decode(encoded: string): Uint8Array {
  return Uint8Array.from(atob(encoded), c => c.charCodeAt(0));
}
function encode(bytes: Uint8Array): string {
  // Avoid overflowing the JS argument stack for large grids.
  const chunks: string[] = [];
  for (let i = 0; i < bytes.length; i += 8192) {
    chunks.push(String.fromCharCode(...bytes.subarray(i, i + 8192)));
  }
  return btoa(chunks.join(""));
}
function element<K extends keyof HTMLElementTagNameMap>(tag: K, text?: string): HTMLElementTagNameMap[K] {
  const e = document.createElement(tag);
  if (text != undefined) e.textContent = text;
  return e;
}
function field(parent: HTMLElement, name: string, value = "", type = "text"): HTMLInputElement {
  const label = element("label", name);
  const input = element("input");
  input.type = type; input.value = value;
  if (type === "number") input.step = "any";
  input.style.minWidth = "0";
  label.append(input); parent.append(label);
  return input;
}
function choice(parent: HTMLElement, name: string, items: [string, string][]): HTMLSelectElement {
  const label = element("label", name);
  const select = element("select");
  for (const [value, text] of items) {
    const opt = element("option", text); opt.value = value; select.append(opt);
  }
  label.append(select); parent.append(label);
  return select;
}
function initPanel(context: PanelExtensionContext): () => void {
  const root = element("div");
  root.style.cssText = "padding:12px;overflow:auto;height:100%;box-sizing:border-box;font:13px system-ui,sans-serif";
  const style = element("style");
  style.textContent = "label{display:flex;flex-direction:column;gap:4px;min-width:100px}" +
    ".operator-row{display:flex;gap:8px;flex-wrap:wrap;align-items:end;margin:8px 0}" +
    "input,select,button{font:inherit;padding:6px;max-width:100%;box-sizing:border-box}" +
    "fieldset{border:1px solid #7781; margin:10px 0;padding:8px;min-width:0}" +
    "button:disabled{opacity:.45} pre{white-space:pre-wrap;word-break:break-word}";
  root.append(style);
  context.panelElement.append(root);
  context.setDefaultPanelTitle("Outdoor Navigation Operator");
  const state = (context.initialState ?? {}) as { namespace?: string };
  const title = element("h3", "Outdoor Navigation · 控制与地图");
  root.append(title);
  const rows = (parent: HTMLElement): HTMLDivElement => {
    const row = element("div"); row.className = "operator-row"; parent.append(row); return row;
  };
  const section = (name: string): HTMLFieldSetElement => {
    const box = element("fieldset"); box.append(element("legend", name)); root.append(box); return box;
  };
  const connection = rows(root);
  const ns = field(connection, "命名空间", state.namespace ?? "robot_1");
  let activeNs = ns.value;
  const statusText = element("pre", "等待机器人状态");
  const resultText = element("pre", "");
  root.append(statusText, resultText);
  let status: Status | undefined;
  let statusAt = 0;
  let closed = false;
  let pending = false;
  let grid: Grid | undefined;
  let cells = new Uint8Array();
  let mask = new Uint8Array();
  let undo: Snapshot[] = [];
  let dirty = false;
  let maps: MapInfo[] = [];
  const enabledButtons: Array<{ button: HTMLButtonElement; enabled: () => boolean }> = [];
  const connected = (): boolean => ns.value === activeNs && status != undefined && Date.now() - statusAt < 2000;
  const service = (): string => "/" + activeNs + "/operator/command";
  const say = (message: string): void => { resultText.textContent = message; };
  function refreshButtons(): void {
    for (const { button, enabled } of enabledButtons) button.disabled = pending || !enabled();
    const st = status;
    if (!st || !connected()) {
      statusText.textContent = "状态流未连接或已过期；操作禁用。";
      return;
    }
    statusText.textContent =
      "模式: " + (st.mode || "未启动") + "  管理进程: " + (st.running ? "运行" : "停止") +
      "  定位: " + (st.localization_ready ? "READY" : "等待") +
      "\n地图: " + (st.map_directory || "-") + "  任务: " + st.task_state +
      "  保存: " + st.save_state + "\n" + st.message + "\n" +
      (st.external_nodes.length ? "外部导航进程: " + st.external_nodes.join(", ") + "\n" : "") +
      "操作许可: " + st.control_enabled + "  运动许可: " + st.motion_enabled +
      "  地图写入: " + st.map_write_enabled + "\n" + JSON.stringify(st.progress);
  }
  async function rpc(operation: string, args: Dict = {}): Promise<Dict> {
    if (!context.callService) throw new Error("当前数据源不支持 Service");
    if (ns.value !== activeNs || !/^[A-Za-z][A-Za-z0-9_]*$/.test(activeNs)) throw new Error("请先确认切换命名空间");
    if (pending) throw new Error("已有请求尚未返回");
    pending = true; refreshButtons();
    try {
      const response = await context.callService(service(), { operation, arguments_json: JSON.stringify(args) }) as Rpc;
      if (closed) return {};
      if (!response.success) throw new Error(response.message);
      say(response.message);
      return JSON.parse(response.result_json || "{}") as Dict;
    } finally {
      pending = false;
      if (!closed) refreshButtons();
    }
  }
  function button(parent: HTMLElement, text: string, fn: () => void | Promise<void>,
                  enabled: () => boolean = () => true): HTMLButtonElement {
    const b = element("button", text); parent.append(b);
    enabledButtons.push({ button: b, enabled });
    b.onclick = () => {
      if (b.disabled || closed) return;
      Promise.resolve().then(fn).catch((error: unknown) => { if (!closed) say(String(error)); });
    };
    return b;
  }
  const isIdle = (): boolean => connected() && !!status && !BUSY.has(status.task_state)
    && status.save_state !== "saving" && !status.stopping;
  const canStart = (): boolean => isIdle() && !!status?.control_enabled && !status.running
    && status.external_nodes.length === 0;
  const canMove = (): boolean => isIdle() && !!status?.motion_enabled && status.running && status.localization_ready;
  const canControl = (): boolean => connected() && !!status?.control_enabled && status.running && !status.stopping;
  const canEdit = (): boolean => connected() && !!status?.map_write_enabled && !status.running
    && status.external_nodes.length === 0;

  function subscribe(): void {
    if (!/^[A-Za-z][A-Za-z0-9_]*$/.test(ns.value)) throw new Error("无效 namespace");
    if (dirty) throw new Error("请先保存或丢弃地图编辑");
    activeNs = ns.value;
    status = undefined; statusAt = 0;
    grid = undefined; cells = new Uint8Array(); mask = new Uint8Array(); undo = [];
    maps = []; directory.replaceChildren(); pcd.value = ""; tomogram.replaceChildren();
    canvas.width = 1; canvas.height = 1; selection = undefined;
    confirmed.checked = false;
    context.saveState({ namespace: activeNs });
    context.subscribe([{ topic: "/" + activeNs + "/operator/status" }]);
    refreshButtons();
  }
  ns.oninput = refreshButtons;
  button(connection, "切换", () => { subscribe(); });
  button(connection, "刷新状态", async () => {
    status = await rpc("status") as unknown as Status; statusAt = Date.now(); refreshButtons();
  });

  const config = section("模式与地图");
  const c = rows(config);
  const mode = choice(c, "模式", [["network_nav", "PCD / 栅格导航"], ["gps_navigation", "GPS 导航"], ["lidar_mapping", "雷达建图"]]);
  const directory = choice(c, "地图", [["", "无（新建图/GPS）"]]);
  const source = choice(c, "定位来源", [["auto", "自动"], ["pcd", "PCD"], ["grid", "AMCL 栅格"]]);
  const pcd = field(c, "PCD 文件（可选）");
  const tomogram = choice(c, "Tomogram", [["", "无"]]);
  const out = field(c, "新建图输出目录", "mapping_" + Date.now());
  const autoArea = field(c, "自动区域搜索", "", "checkbox"); autoArea.checked = true;
  function selected(): MapInfo | undefined { return maps.find(m => m.directory === directory.value); }
  function updateMapChoices(): void {
    pcd.value = selected()?.pcd ?? "";
    tomogram.replaceChildren();
    for (const name of ["", ...(selected()?.tomograms ?? [])]) {
      const opt = element("option", name || "无"); opt.value = name; tomogram.append(opt);
    }
  }
  async function refreshMaps(): Promise<void> {
    const selectedName = directory.value;
    maps = (await rpc("list_maps")).maps as MapInfo[];
    directory.replaceChildren();
    for (const m of [{ directory: "", pcd: "", grid: false, tomograms: [] }, ...maps]) {
      const opt = element("option", m.directory || "无（新建图/GPS）");
      opt.value = m.directory; directory.append(opt);
    }
    directory.value = maps.some(m => m.directory === selectedName) ? selectedName : "";
    updateMapChoices(); refreshButtons();
  }
  directory.onchange = () => { updateMapChoices(); confirmed.checked = false; refreshButtons(); };
  button(c, "刷新地图列表", refreshMaps, connected);
  button(c, "发布静态 PCD 预览", async () => {
    await rpc("preview_pcd", { directory: directory.value, pcd: pcd.value });
  }, () => connected() && !!directory.value && !status?.running && !status?.external_nodes.length);
  button(c, "启动", async () => {
    await rpc("start", { mode: mode.value, directory: directory.value, source: source.value,
      pcd: pcd.value, tomogram: tomogram.value, output: out.value, area_search: autoArea.checked });
  }, canStart);
  button(c, "停止（建图先保存）", async () => { await rpc("stop"); }, canControl);
  button(c, "取消任务", async () => { await rpc("cancel"); }, () => canControl() && BUSY.has(status?.task_state ?? ""));
  button(c, "保存建图", async () => { await rpc("save_map"); },
    () => canControl() && isIdle() && status?.mode === "lidar_mapping");
  const discard = field(c, "不保存停止确认（输入 STOP WITHOUT SAVING）");
  button(c, "停止且不保存", async () => {
    await rpc("stop_without_save", { confirm: discard.value }); discard.value = "";
  }, () => canControl() && discard.value === "STOP WITHOUT SAVING");
  discard.oninput = refreshButtons;

  const task = section("定位与任务");
  const t = rows(task);
  const x = field(t, "X / East (m)", "0", "number");
  const y = field(t, "Y / North (m)", "0", "number");
  const z = field(t, "Z (m)", "0", "number");
  const yaw = field(t, "Yaw (deg)", "0", "number");
  const length = field(t, "搜索长 (m)", "10", "number");
  const width = field(t, "搜索宽 (m)", "10", "number");
  const latitude = field(t, "纬度", "", "number");
  const longitude = field(t, "经度", "", "number");
  const altitude = field(t, "海拔 (m)", "", "number");
  const confirmed = field(t, "已确认现场安全与坐标正确", "", "checkbox");
  confirmed.onchange = refreshButtons;
  for (const input of [x, y, z, yaw, length, width, latitude, longitude, altitude]) {
    input.oninput = () => { confirmed.checked = false; refreshButtons(); };
  }
  mode.onchange = () => { confirmed.checked = false; refreshButtons(); };
  const val = (input: HTMLInputElement): number => {
    if (input.value.trim() === "" || !Number.isFinite(Number(input.value))) throw new Error("坐标字段无效");
    return Number(input.value);
  };
  const pose = (): Dict => ({ directory: directory.value, x: val(x), y: val(y), z: val(z), yaw_deg: val(yaw) });
  async function submit(op: string, args: Dict): Promise<void> {
    if (!confirmed.checked) throw new Error("请先确认现场安全");
    confirmed.checked = false;
    await rpc(op, args);
  }
  button(t, "发送初始位姿", () => submit("initialpose", pose()), () =>
    canControl() && isIdle() && confirmed.checked && !!directory.value &&
    status?.map_directory === directory.value && status.mode !== "gps_navigation");
  button(t, "发送地图/ENU目标", () => submit("goal", pose()), () =>
    canMove() && confirmed.checked && (status?.mode === "gps_navigation" ||
      (status?.mode === "network_nav" && status.map_directory === directory.value)));
  button(t, "发送 GPS 目标", () => submit("gps_goal", {
    latitude: val(latitude), longitude: val(longitude), altitude: val(altitude)
  }), () => canMove() && confirmed.checked && status?.mode === "gps_navigation");
  button(t, "发送区域搜索", () => submit("area_search", { x: val(x), y: val(y),
    length: val(length), width: val(width), yaw_deg: val(yaw) }),
    () => canMove() && confirmed.checked && status?.mode === "lidar_mapping");

  const editor = section("二维栅格编辑 · 不修改当前导航地图");
  const e = rows(editor);
  const tool = choice(e, "工具", [["initial", "选初始位姿"], ["goal", "选目标"], ["occupied", "占用"],
    ["free", "空闲"], ["unknown", "未知"], ["keepout", "绘制禁区"], ["erase", "擦除禁区"]]);
  const radius = field(e, "笔刷半径（格）", "2", "number");
  const newName = field(e, "新地图版本名");
  const saveConfirm = field(e, "确认另存并将禁区写成障碍", "", "checkbox");
  saveConfirm.onchange = refreshButtons;
  const info = element("p", "先从列表加载带 map.yaml 的地图；PCD-only 可用原生 3D 查看。");
  editor.append(info);
  const canvas = element("canvas");
  canvas.style.cssText = "display:block;max-width:100%;width:100%;height:auto;image-rendering:pixelated;touch-action:none;cursor:crosshair;background:#555";
  editor.append(canvas);
  const context2d = canvas.getContext("2d");
  if (!context2d) throw new Error("Canvas 2D unavailable");
  const ctx: CanvasRenderingContext2D = context2d;
  let frameRequest = 0;
  let start: Pixel | undefined;
  let last: Pixel | undefined;
  let selection: { start: Pixel; end: Pixel; kind: Tool } | undefined;

  function redraw(): void {
    if (closed || frameRequest) return;
    frameRequest = requestAnimationFrame(() => {
      frameRequest = 0;
      const g = grid;
      if (!g) return;
      const image = ctx.createImageData(g.width, g.height);
      for (let i = 0; i < cells.length; i++) {
        const v = cells[i] === 0 ? 245 : cells[i] === 100 ? 12 : 130;
        const off = i * 4;
        image.data[off] = mask[i] ? 220 : v;
        image.data[off + 1] = mask[i] ? 30 : v;
        image.data[off + 2] = mask[i] ? 30 : v;
        image.data[off + 3] = 255;
      }
      ctx.putImageData(image, 0, 0);
      if (selection) {
        ctx.strokeStyle = selection.kind === "initial" ? "#00bfff" : "#ff9900";
        ctx.lineWidth = Math.max(1, g.width / 300);
        ctx.beginPath(); ctx.arc(selection.start.x + .5, selection.start.y + .5, 2, 0, Math.PI * 2); ctx.stroke();
        ctx.beginPath(); ctx.moveTo(selection.start.x + .5, selection.start.y + .5);
        ctx.lineTo(selection.end.x + .5, selection.end.y + .5); ctx.stroke();
      }
      info.textContent = g.directory + " · " + g.width + " × " + g.height + " @ " +
        g.resolution + " m · " + (dirty ? "有未保存修改" : "未修改");
      refreshButtons();
    });
  }
  button(e, "加载选中栅格", async () => {
    if (dirty) throw new Error("请先保存或使用“丢弃修改”");
    const value = await rpc("load_grid", { directory: directory.value }) as unknown as Grid;
    const data = decode(value.cells);
    if (!Number.isInteger(value.width) || !Number.isInteger(value.height) || data.length !== value.width * value.height ||
        data.length > 1_000_000 || value.resolution <= 0) throw new Error("地图数据无效");
    grid = value; cells = data; mask = value.mask ? decode(value.mask) : new Uint8Array(data.length);
    if (mask.length !== data.length) throw new Error("禁区数据尺寸错误");
    canvas.width = value.width; canvas.height = value.height; undo = []; dirty = false; selection = undefined; redraw();
  }, () => connected() && !!directory.value);
  button(e, "撤销", () => {
    const snap = undo.pop(); if (!snap) return;
    cells = snap.cells; mask = snap.mask; dirty = true; redraw();
  }, () => undo.length > 0);
  button(e, "丢弃修改", () => {
    if (!grid) return;
    cells = decode(grid.cells); mask = grid.mask ? decode(grid.mask) : new Uint8Array(cells.length);
    undo = []; dirty = false; selection = undefined; redraw();
  }, () => !!grid && dirty);
  button(e, "另存新版本", async () => {
    if (!grid || !saveConfirm.checked) throw new Error("请确认地图另存");
    if (grid.directory !== directory.value) throw new Error("请重新选择正在编辑的地图");
    await rpc("save_grid", { directory: grid.directory, revision: grid.revision, cells: encode(cells),
      mask: encode(mask), name: newName.value });
    // Source remains unchanged. Reload to continue editing; don't silently switch the active map.
    saveConfirm.checked = false; dirty = false; undo = []; grid = undefined;
    canvas.width = 1; canvas.height = 1; info.textContent = "新版本已保存，请刷新/选择新地图。";
    await refreshMaps();
  }, () => canEdit() && !!grid && dirty && saveConfirm.checked);
  function pixel(ev: PointerEvent): Pixel | undefined {
    if (!grid) return undefined;
    const r = canvas.getBoundingClientRect();
    if (r.width <= 0 || r.height <= 0) return undefined;
    return { x: Math.max(0, Math.min(grid.width - 1, Math.floor((ev.clientX - r.left) / r.width * grid.width))),
      y: Math.max(0, Math.min(grid.height - 1, Math.floor((ev.clientY - r.top) / r.height * grid.height))) };
  }
  function world(p: Pixel): Pixel {
    if (!grid) throw new Error("No map");
    const [ox, oy, angle] = grid.origin;
    const gx = (p.x + .5) * grid.resolution, gy = (grid.height - p.y - .5) * grid.resolution;
    return { x: ox + Math.cos(angle) * gx - Math.sin(angle) * gy,
      y: oy + Math.sin(angle) * gx + Math.cos(angle) * gy };
  }
  function paint(p: Pixel): void {
    if (!grid) return;
    const kind = tool.value as Tool;
    const r = Math.max(0, Math.min(50, Math.floor(Number(radius.value) || 0)));
    for (let dy = -r; dy <= r; dy++) for (let dx = -r; dx <= r; dx++) {
      const px = p.x + dx, py = p.y + dy;
      if (dx * dx + dy * dy > r * r || px < 0 || py < 0 || px >= grid.width || py >= grid.height) continue;
      const i = py * grid.width + px;
      if (kind === "keepout") mask[i] = 1;
      else if (kind === "erase") mask[i] = 0;
      else if (kind === "occupied") cells[i] = 100;
      else if (kind === "free") cells[i] = 0;
      else if (kind === "unknown") cells[i] = 255;
    }
    dirty = true;
  }
  canvas.onpointerdown = ev => {
    if (!grid || ev.button !== 0 || directory.value !== grid.directory) return;
    const p = pixel(ev); if (!p) return;
    start = last = p; canvas.setPointerCapture(ev.pointerId);
    if (tool.value === "initial" || tool.value === "goal") {
      selection = { start: p, end: p, kind: tool.value as Tool };
    } else {
      if (!canEdit()) { say("请停止导航并在机器人端允许地图编辑"); start = last = undefined; return; }
      undo.push({ cells: cells.slice(), mask: mask.slice() }); if (undo.length > 10) undo.shift();
      paint(p);
    }
    redraw();
  };
  canvas.onpointermove = ev => {
    const p = pixel(ev);
    if (!start || !last || !p) return;
    if (tool.value === "initial" || tool.value === "goal") {
      selection = { start, end: p, kind: tool.value as Tool };
    } else {
      const count = Math.max(Math.abs(p.x - last.x), Math.abs(p.y - last.y), 1);
      for (let i = 1; i <= count; i++) paint({ x: Math.round(last.x + (p.x - last.x) * i / count),
        y: Math.round(last.y + (p.y - last.y) * i / count) });
    }
    last = p; redraw();
  };
  canvas.onpointerup = ev => {
    const p = pixel(ev);
    if (start && p && (tool.value === "initial" || tool.value === "goal")) {
      const a = world(start), b = world(p);
      x.value = a.x.toFixed(4); y.value = a.y.toFixed(4);
      if (start.x !== p.x || start.y !== p.y) yaw.value = (Math.atan2(b.y - a.y, b.x - a.x) * 180 / Math.PI).toFixed(2);
      selection = { start, end: p, kind: tool.value as Tool };
      confirmed.checked = false;
      say("已选择坐标与朝向，尚未发送；请在定位与任务区域确认。");
    }
    start = last = undefined; redraw();
  };
  canvas.onpointercancel = () => { start = last = undefined; redraw(); };

  context.watch("currentFrame");
  context.onRender = (renderState, done) => {
    try {
      for (const event of renderState.currentFrame ?? []) {
        if (event.topic !== "/" + activeNs + "/operator/status") continue;
        const message = event.message as { data?: string };
        if (typeof message.data === "string") {
          status = JSON.parse(message.data) as Status;
          statusAt = Date.now();
        }
      }
      refreshButtons();
    } catch (error) { say(String(error)); status = undefined; }
    finally { done(); }
  };
  const timer = setInterval(refreshButtons, 500);
  subscribe();
  refreshButtons();
  return () => {
    closed = true;
    clearInterval(timer);
    if (frameRequest) cancelAnimationFrame(frameRequest);
    context.unsubscribeAll();
    context.onRender = undefined;
    root.remove();
  };
}

export function activate(context: ExtensionContext): void {
  context.registerPanel({ name: "outdoor-operator", initPanel });
}
