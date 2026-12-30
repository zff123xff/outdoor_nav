import { readFileSync } from "node:fs";
import assert from "node:assert/strict";
import { test } from "node:test";
import { spawnSync } from "node:child_process";
const path = (name) => new URL("../layouts/" + name + ".json", import.meta.url);
test("robot_2 native topics, TF and custom-panel selection are generated consistently", () => {
  const one = readFileSync(path("robot_1"), "utf8");
  const two = readFileSync(path("robot_2"), "utf8");
  assert.equal(two, one.replaceAll("robot_1", "robot_2"));
  assert.ok(!two.includes("robot_1"));
  const config = JSON.parse(two).configById;
  const key = Object.keys(config).find(k => k.startsWith("outdoor-nav-studio.outdoor-nav-studio!"));
  assert.equal(config[key].namespace, "robot_2");
  assert.ok(two.includes("/robot_2/manager/status"));
  assert.ok(two.includes("robot_2/map"));
  assert.ok(two.includes("/robot_2/operator/pick_goal"));
});
test("layout generator rejects invalid namespaces", () => {
  const script = new URL("../scripts/generate-layout.mjs", import.meta.url);
  const result = spawnSync(process.execPath, [script.pathname, "../bad"], { encoding: "utf8" });
  assert.equal(result.status, 2);
});
