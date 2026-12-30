import assert from "node:assert/strict";
import { test } from "node:test";
import { readFileSync } from "node:fs";
const auto = readFileSync(new URL("../layouts/auto.json", import.meta.url), "utf8");
test("auto layout has only stable view paths, stable draft inputs and no saved robot frame",()=>{
  const config=JSON.parse(auto).configById;
  assert.ok(!/robot_[12]/.test(auto));
  assert.ok(auto.includes("/outdoor_nav/view/manager/status"));
  assert.ok(auto.includes("/outdoor_nav/view/front_camera/preview/compressed"));
  for(const [id,panel] of Object.entries(config)){
    if(!id.startsWith("3D!"))continue;
    assert.equal(panel.fixedFrame,undefined);
    assert.equal(panel.followTf,undefined);
    assert.equal(panel.publish.poseTopic,"/outdoor_nav/input/pick_goal");
    assert.equal(panel.publish.poseEstimateTopic,"/outdoor_nav/input/pick_initialpose");
  }
});

test("unique robot is automatically aliased and ambiguous or absent sources are not", async()=>{
  const ts = (await import("typescript")).default;
  const source = readFileSync(new URL("../src/robotNamespace.ts", import.meta.url), "utf8");
  const js = ts.transpileModule(source,{compilerOptions:{module:ts.ModuleKind.ESNext,target:ts.ScriptTarget.ES2020}}).outputText;
  const {uniqueManagerNamespace,robotViewAliases}=await import("data:text/javascript;base64,"+Buffer.from(js).toString("base64"));
  for(const ns of ["robot_1","robot_2"]){
    const status="/"+ns+"/manager/status";
    const odom="/"+ns+"/mavros/odom";
    assert.equal(uniqueManagerNamespace([status, "/outdoor_nav/view/manager/status"]),ns);
    assert.deepEqual(robotViewAliases([status,odom,"/"+ns+"/operator/pick_goal"]),[
      {name:"/outdoor_nav/view/manager/status",sourceTopicName:status},
      {name:"/outdoor_nav/view/mavros/odom",sourceTopicName:odom},
    ]);
  }
  assert.equal(uniqueManagerNamespace(["/robot_1/manager/status","/robot_2/manager/status"]),undefined);
  assert.deepEqual(robotViewAliases(["/robot_1/manager/status","/robot_2/manager/status"]),[]);
  assert.deepEqual(robotViewAliases([]),[]);
});
