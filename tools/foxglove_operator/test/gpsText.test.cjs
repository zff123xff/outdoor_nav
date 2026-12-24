const test = require("node:test");
const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const ts = require("typescript");
const vm = require("node:vm");

const source = fs.readFileSync(path.join(__dirname, "../src/gpsText.ts"), "utf8");
const compiled = ts.transpileModule(source, { compilerOptions: { module: ts.ModuleKind.CommonJS } }).outputText;
const context = { exports: {} };
vm.runInNewContext(compiled, context);
const { encodeGpsNote, encodeGpsJson } = context.exports;

test("GPS note transport preserves Chinese, emoji, punctuation and empty strings", () => {
  for (const note of ["教学楼东侧停车点", "中文备注 ABC 123 🚗", '双引号 "测试" 反斜杠 \\ 换行\n下一行', ""]) {
    const wire = encodeGpsNote(note);
    assert.equal(wire.length, Buffer.byteLength(wire, "utf8"));
    assert.match(wire, /^[\x00-\x7f]*$/);
    assert.equal(JSON.parse(wire), note);
  }
});

test("GPS directory and JSON names survive Unicode transport", () => {
  const paths = {directory:"校园巡检/东区",filename:"测试🚗.json",folder_name:"新文件夹"};
  const wire = encodeGpsJson(paths);
  assert.equal(wire.length, Buffer.byteLength(wire, "utf8"));
  assert.deepEqual(JSON.parse(wire), paths);
});
