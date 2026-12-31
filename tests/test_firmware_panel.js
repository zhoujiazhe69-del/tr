const assert = require("node:assert/strict");
const path = require("node:path");
const { test } = require("node:test");
const { readTargets, targetCommands } = require("../tools/firmware-panel/targets");
const presets = require("../CMakePresets.json");

const root = path.resolve("/workspace/Robocon Code");

test("only lists canonical configured board targets", () => {
    const targets = readTargets(presets, root);
    assert.equal(targets.length, presets.buildPresets.length - 2);
    assert.deepEqual([...new Set(targets.map(target => target.board))], ["F407", "H723"]);
    assert(!targets.some(target => ["Debug", "Release"].includes(target.name)));
    assert(targets.every(target => target.buildDir === path.join(root, "build", target.name)));
    assert.equal(readTargets({ ...presets, vendor: {} }, root).length, 0);
});

test("new CMake target appears without discovering files or adding a second list", () => {
    const updated = structuredClone(presets);
    updated.configurePresets.push(
        { name: "f407-new-test", displayName: "F407｜新上板测试", inherits: "f407-debug" },
        { name: "f407-validation", inherits: "f407-debug", binaryDir: "${sourceDir}/build/ai/validation" },
    );
    updated.buildPresets.push(
        { name: "f407-new-test", configurePreset: "f407-new-test" },
        { name: "f407-validation", configurePreset: "f407-validation" },
    );
    const targets = readTargets(updated, root);
    assert.equal(targets.find(target => target.name === "f407-new-test").label, "新上板测试");
    assert(!targets.some(target => target.name === "f407-validation"));
});

test("all operations use only the clicked preset and its build directory", () => {
    const target = readTargets(presets, root).find(target => target.name === "f407-pump-test");
    const connection = { port: "/dev/ttyUSB1", reset: "ch340c" };
    const configure = ["cmake", ["--preset", target.name, "-B", target.buildDir]];
    const script = [path.join(root, "tools", "flash.py"), "--build-dir", target.buildDir];
    const preview = ["python3", [...script, "--show-target"]];
    assert.deepEqual(targetCommands(target, "preview"), [configure, preview]);
    assert.deepEqual(targetCommands(target, "build"), [
        configure, ["cmake", ["--build", target.buildDir, "--target", "serial-hex"]],
    ]);
    assert.deepEqual(targetCommands(target, "uart", connection), [
        configure, preview, ["python3", [...script, "--serial-port", connection.port, "--serial-reset", "ch340c"]],
    ]);
    assert.deepEqual(targetCommands(target, "dap"), [
        configure, preview, ["cmake", ["--build", target.buildDir]], ["python3", script],
    ]);
    assert.throws(() => targetCommands(target, "invalid"));
});
