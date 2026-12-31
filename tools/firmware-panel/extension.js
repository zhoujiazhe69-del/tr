const { spawn } = require("node:child_process");
const { readFileSync } = require("node:fs");
const path = require("node:path");
const vscode = require("vscode");
const { projectKey, readTargets, targetCommands } = require("./targets");

const commands = "roboconFirmware";
const presetsFile = "CMakePresets.json";
const actions = {
    preview: { label: "预览固件", description: "查看用途与烧录路径" },
    build: { label: "生成 HEX", description: "编译当前程序" },
    uart: { label: "串口烧录", description: "USB 转串口" },
    dap: { label: "DAPLink 烧录", description: "SWD" },
    serial: { label: "串口设置", description: "端口与复位方式" },
};

async function activate(context) {
    const folder = vscode.workspace.workspaceFolders?.find(({ uri }) => {
        try {
            return uri.scheme === "file" && JSON.parse(readFileSync(path.join(uri.fsPath, presetsFile), "utf8")).vendor?.[projectKey];
        } catch {
            return false;
        }
    });
    if (!folder) {
        return;
    }

    const panel = new FirmwarePanel(folder, context);
    const view = vscode.window.createTreeView(`${commands}.targets`, { treeDataProvider: panel });
    const watcher = vscode.workspace.createFileSystemWatcher(new vscode.RelativePattern(folder, presetsFile));
    context.subscriptions.push(
        view,
        panel.changed,
        panel.log,
        watcher,
        watcher.onDidChange(() => panel.refresh()),
        watcher.onDidCreate(() => panel.refresh()),
        watcher.onDidDelete(() => panel.refresh()),
        vscode.commands.registerCommand(`${commands}.actions`, target => panel.chooseAction(target)),
        vscode.commands.registerCommand(`${commands}.preview`, target => panel.perform(target, "preview")),
        vscode.commands.registerCommand(`${commands}.flash`, target => panel.chooseAction(target, ["uart", "dap"])),
        vscode.commands.registerCommand(`${commands}.log`, () => panel.log.show()),
    );
    panel.refresh();
    await vscode.commands.executeCommand("setContext", `${commands}.workspace`, true);
}

class FirmwarePanel {
    constructor(folder, context) {
        this.folder = folder;
        this.store = context.workspaceState;
        this.changed = new vscode.EventEmitter();
        this.onDidChangeTreeData = this.changed.event;
        this.log = vscode.window.createOutputChannel("Robocon 固件烧录");
        this.targets = [];
    }

    refresh() {
        try {
            const root = this.folder.uri.fsPath;
            this.targets = readTargets(JSON.parse(readFileSync(path.join(root, presetsFile), "utf8")), root);
            this.readError = undefined;
        } catch (error) {
            this.targets = [];
            this.readError = error.message;
            this.log.appendLine(error.message);
        }
        this.changed.fire();
    }

    getChildren(parent) {
        if (parent?.kind === "board") {
            return this.targets.filter(target => target.board === parent.board);
        }
        if (parent) {
            return [];
        }
        if (this.targets.length === 0) {
            return [{ kind: "empty", label: this.readError || "暂无可烧录的 CMake 预设" }];
        }
        return [...new Set(this.targets.map(target => target.board))]
            .map(board => ({ kind: "board", board }));
    }

    getTreeItem(node) {
        if (node.kind === "board") {
            const item = new vscode.TreeItem(node.board, vscode.TreeItemCollapsibleState.Expanded);
            item.id = node.board;
            item.iconPath = new vscode.ThemeIcon("circuit-board");
            return item;
        }
        if (node.kind === "empty") {
            return new vscode.TreeItem(node.label);
        }

        const item = new vscode.TreeItem(node.label);
        item.id = node.name;
        item.contextValue = `${commands}.target`;
        item.iconPath = new vscode.ThemeIcon("file-binary");
        item.command = { command: `${commands}.actions`, title: "选择操作", arguments: [node] };
        const last = this.store.get(`last-flash.${node.name}`);
        if (this.busy?.name === node.name) {
            item.description = this.busy.label;
        } else if (last) {
            item.description = last.success ? "烧录成功" : "烧录失败";
        }
        item.tooltip = [`${node.board}｜${node.label}`, node.name, node.buildDir,
            last && `${last.transport} · ${new Date(last.time).toLocaleString()}`].filter(Boolean).join("\n");
        return item;
    }

    async chooseAction(node, choices = Object.keys(actions)) {
        if (!node) {
            const picked = await vscode.window.showQuickPick(this.targets.map(target => ({
                label: `${target.board}｜${target.label}`, target,
            })), { title: "选择固件" });
            node = picked?.target;
        }
        if (!node) {
            return;
        }
        const picked = await vscode.window.showQuickPick(choices.map(key => ({ ...actions[key], key })), {
            title: `${node.board}｜${node.label}`,
        });
        if (picked) {
            await this.perform(node, picked.key);
        }
    }

    async serialConnection(board, edit = false) {
        const key = `serial.${board}`;
        const saved = this.store.get(key);
        if (saved && !edit) {
            return saved;
        }
        const port = await vscode.window.showInputBox({
            title: `${board} 串口设备`,
            value: saved?.port || "/dev/ttyUSB0",
            validateInput: value => value.trim() ? undefined : "请输入串口设备路径",
        });
        if (!port) {
            return;
        }
        const reset = await vscode.window.showQuickPick([
            { label: "手动 BOOT0 / RESET", value: "manual" },
            { label: "CH340C 自动复位", value: "ch340c" },
        ], { title: `${board} 串口复位方式` });
        if (reset) {
            const connection = { port: port.trim(), reset: reset.value };
            await this.store.update(key, connection);
            return connection;
        }
    }

    async perform(node, action) {
        const target = this.targets.find(target => target.name === node?.name);
        if (!target) {
            return;
        }
        if (this.busy) {
            await vscode.window.showInformationMessage("已有固件操作正在运行。");
            return;
        }

        this.busy = { name: target.name, label: actions[action].label };
        this.changed.fire();
        let startedFlash = false;
        const isFlash = action === "uart" || action === "dap";
        try {
            if (action === "serial") {
                await this.serialConnection(target.board, true);
                return;
            }
            const connection = action === "uart" ? await this.serialConnection(target.board) : undefined;
            if (action === "uart" && !connection) {
                return;
            }
            const [configure, ...stages] = targetCommands(target, action, connection);
            const title = `${target.board}｜${target.label}`;
            this.log.appendLine(`\n${title} · ${actions[action].label}`);
            await vscode.window.withProgress({
                location: vscode.ProgressLocation.Notification, title,
            }, async progress => {
                progress.report({ message: "正在读取构建配置" });
                await this.run(target, configure);
                if (isFlash || action === "preview") {
                    const details = (await this.run(target, stages.shift(), true)).trim();
                    if (action === "preview") {
                        await vscode.window.showInformationMessage(title, { modal: true, detail: details });
                        return;
                    }
                    const connectionDetails = action === "uart"
                        ? `串口  ${connection.port} · ${connection.reset === "manual" ? "手动 BOOT0 / RESET" : "CH340C 自动复位"}`
                        : "下载器  DAPLink / SWD";
                    const picked = await vscode.window.showInformationMessage("构建并写入固件", {
                        modal: true,
                        detail: `${details}\n${connectionDetails}`,
                    }, "构建并烧录");
                    if (!picked) {
                        return;
                    }
                    startedFlash = true;
                }
                progress.report({ message: isFlash ? "正在构建并烧录" : "正在生成 HEX" });
                for (const stage of stages) {
                    await this.run(target, stage);
                }
                if (isFlash) {
                    await this.recordFlash(target, action, true);
                    vscode.window.showInformationMessage(`${title} · 烧录成功`);
                } else {
                    vscode.window.showInformationMessage(`${title} · HEX 已生成`);
                }
            });
        } catch (error) {
            if (startedFlash) {
                await this.recordFlash(target, action, false);
            }
            this.log.appendLine(error.message);
            const selected = await vscode.window.showErrorMessage(error.message, "查看日志");
            if (selected) {
                this.log.show();
            }
        } finally {
            this.busy = undefined;
            this.changed.fire();
        }
    }

    recordFlash(target, action, success) {
        const transport = action === "uart" ? "UART" : "DAPLink";
        return this.store.update(`last-flash.${target.name}`, { success, transport, time: Date.now() });
    }

    run(target, [command, args], capture = false) {
        this.log.appendLine(`${command} ${args.map(value => JSON.stringify(value)).join(" ")}`);
        return new Promise((resolve, reject) => {
            let stdout = "";
            const child = spawn(command, args, { cwd: target.root, windowsHide: true, stdio: ["ignore", "pipe", "pipe"] });
            child.stdout.setEncoding("utf8");
            child.stderr.setEncoding("utf8");
            child.stdout.on("data", chunk => {
                this.log.append(chunk);
                if (capture) {
                    stdout += chunk;
                }
            });
            child.stderr.on("data", chunk => this.log.append(chunk));
            child.on("error", error => reject(new Error(`${command} 启动失败（${error.message}）`)));
            child.on("close", (code, signal) => {
                if (code === 0) {
                    resolve(stdout);
                } else {
                    reject(new Error(`${target.board}｜${target.label} · ${command} 执行失败（${signal || code}）`));
                }
            });
        });
    }
}

module.exports = { activate };
