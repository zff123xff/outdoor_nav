// Use the version-controlled robot_1 template, including all topic and TF fields.
import { readFileSync, writeFileSync } from "node:fs";
const ns = process.argv[2];
if (!ns || !/^[A-Za-z][A-Za-z0-9_]*$/.test(ns)) {
  console.error("Usage: node scripts/generate-layout.mjs <robot_namespace>");
  process.exit(2);
}
const template = new URL("../layouts/robot_1.json", import.meta.url);
const layout = readFileSync(template, "utf8").replaceAll("robot_1", ns);
JSON.parse(layout);
const output = new URL("../layouts/" + ns + ".json", import.meta.url);
writeFileSync(output, layout);
console.log(output.pathname);
