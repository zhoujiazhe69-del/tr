const path = require("node:path");

const projectKey = "robocon.local/firmware-panel/1.0";

function readTargets(presets, root) {
    if (!presets.vendor?.[projectKey]) {
        return [];
    }

    const configurations = new Map(presets.configurePresets.map(preset => [preset.name, preset]));
    const buildable = new Set(presets.buildPresets.filter(preset => !preset.hidden)
        .map(preset => preset.configurePreset));
    const targets = new Map();
    for (const preset of configurations.values()) {
        if (preset.hidden || !buildable.has(preset.name)) {
            continue;
        }

        const configuration = resolvePreset(preset, configurations, new Set());
        const board = configuration.cacheVariables.BOARD?.toUpperCase();
        if (!board || !configuration.binaryDir) {
            continue;
        }
        const buildDir = path.resolve(root, configuration.binaryDir
            .replaceAll("${sourceDir}", () => root)
            .replaceAll("${presetName}", () => preset.name));
        const directoryName = path.basename(buildDir);
        if (path.dirname(buildDir) !== path.join(root, "build")
            || directoryName.includes("$") || ["ai", "host-tests"].includes(directoryName)) {
            continue;
        }

        const prefix = `${board}｜`;
        const label = preset.displayName || preset.name;
        const target = {
            root, name: preset.name, board, buildDir,
            label: label.startsWith(prefix) ? label.slice(prefix.length) : label,
        };
        // Prefer the canonical preset when an old alias points to the same directory.
        if (!targets.has(buildDir) || path.basename(buildDir) === preset.name) {
            targets.set(buildDir, target);
        }
    }
    return [...targets.values()].sort((left, right) => left.board.localeCompare(right.board));
}

function resolvePreset(preset, presets, visiting) {
    if (visiting.has(preset.name)) {
        throw new Error(`CMake 预设存在循环继承（${preset.name}）`);
    }

    visiting.add(preset.name);
    let binaryDir;
    const cacheVariables = {};
    const parents = Array.isArray(preset.inherits) ? [...preset.inherits] : [preset.inherits].filter(Boolean);
    for (const name of parents.reverse()) {
        const parent = presets.get(name);
        if (!parent) {
            throw new Error(`找不到 CMake 预设 ${name}`);
        }
        const values = resolvePreset(parent, presets, visiting);
        binaryDir = values.binaryDir ?? binaryDir;
        Object.assign(cacheVariables, values.cacheVariables);
    }
    visiting.delete(preset.name);

    for (const [name, value] of Object.entries(preset.cacheVariables || {})) {
        cacheVariables[name] = value && typeof value === "object" ? value.value : value;
    }
    return { binaryDir: preset.binaryDir ?? binaryDir, cacheVariables };
}

function targetCommands(target, action, connection) {
    const configure = ["cmake", ["--preset", target.name, "-B", target.buildDir]];
    const build = ["cmake", ["--build", target.buildDir]];
    const flash = ["python3", [path.join(target.root, "tools", "flash.py"), "--build-dir", target.buildDir]];
    const inspect = ["python3", [...flash[1], "--show-target"]];

    if (action === "preview") {
        return [configure, inspect];
    }
    if (action === "build") {
        return [configure, ["cmake", [...build[1], "--target", "serial-hex"]]];
    }
    if (action === "uart") {
        return [
            configure,
            inspect,
            ["python3", [...flash[1], "--serial-port", connection.port, "--serial-reset", connection.reset]],
        ];
    }
    if (action === "dap") {
        return [configure, inspect, build, flash];
    }
    throw new Error(`未知固件操作 ${action}`);
}

module.exports = { projectKey, readTargets, targetCommands };
