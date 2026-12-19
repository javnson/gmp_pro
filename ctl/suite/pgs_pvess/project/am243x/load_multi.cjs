/* run.bat load_multi.cjs <.../multi/double|float32> [--stats].
 * A fresh System Reset is necessary before re-opening CPSW/UDMA. */
const path = require("node:path");
const fs = require("node:fs");
const root = path.resolve(process.argv[3]);
const precision = path.basename(root);
if (!["double", "float32"].includes(precision)) throw Error("Expected a double or float32 build directory");
const roles = [
    ["coordinator", /MAIN_Cortex_R5_0_0$/, 0x70080000, 0x70140000],
    ["pv", /MAIN_Cortex_R5_0_1$/, 0x70140000, 0x70180000],
    ["ess", /MAIN_Cortex_R5_1_0$/, 0x70180000, 0x701C0000],
];
const images = roles.map(([name, core, begin, end]) => {
    const file = path.join(root, name, "pvess_" + precision + ".out");
    const map = fs.readFileSync(file.replace(/\.out$/, ".map"), "utf8");
    const elf = fs.readFileSync(file);
    if (elf.toString("hex", 0, 6) !== "7f454c460101" || elf.readUInt16LE(18) !== 40 ||
        elf.readUInt16LE(42) !== 32 || !elf.readUInt16LE(44)) throw Error("Expected ARM ELF32");
    let vectors = false, code = false;
    for (let i = 0; i < elf.readUInt16LE(44); i++) {
        const h = elf.readUInt32LE(28) + 32 * i;
        if (elf.readUInt32LE(h) !== 1) continue;
        const addr = elf.readUInt32LE(h + 12);
        const limit = addr + elf.readUInt32LE(h + 20);
        if (addr !== elf.readUInt32LE(h + 8)) throw Error("Unexpected VMA");
        if (addr === 0 && limit === 64) vectors = true;
        else if (addr >= begin && limit <= end) code = true;
        else throw Error("Invalid " + name + " load address 0x" + addr.toString(16));
    }
    if (!vectors || !code) throw Error("Missing vector table or text in " + file);
    const stack = map.match(/^\.stack\s+0\s+([a-f0-9]+)\s+([a-f0-9]+)\s+UNINITIALIZED/im);
    if (!stack) throw Error("No stack in " + file);
    const address = parseInt(stack[1],16), size = parseInt(stack[2],16);
    if (address < begin || address + size > end || size % 4) throw Error("Invalid stack address");
    console.log(name, "RAM layout OK", file);
    return {name, core, file, map, address, size};
});
if (process.argv[2] === "--check") return;
const stats = process.argv[4] === "--stats";
if (process.argv[4] && !stats) throw Error("Unexpected option");
const sleep = ms => Atomics.wait(new Int32Array(new SharedArrayBuffer(4)), 0, 0, ms);
const ds = initScripting();
ds.setScriptingTimeout(45000);
try {
    ds.configure(path.resolve(__dirname, "../../../../../csp/am243x/launchpad/targetConfigs/LP_AM243.ccxml"));
    const sessions = [];
    for (const image of images) {
        const s = ds.openSession(image.core);
        sessions.push(s);
        s.target.connect();
        s.target.halt();
        if (!stats && image.name === "coordinator") {
            if (!s.target.getResets()["System Reset"]) throw Error("System Reset unavailable");
            s.target.reset("System Reset");
            sleep(2400);
            if (s.target.isConnected()) s.target.disconnect();
            s.target.connect();
            s.target.halt();
        }
        console.log(image.name, "PC 0x" + s.registers.read("PC").toString(16));
    }
    const fill = 0xdeadbeef;
    for (const [index, image] of images.entries()) {
        const s = sessions[index];
        if (stats) {
            if (index === 0) {
                const base = image.map.match(/^([0-9a-f]+)\s+g_pvess_stats\s*$/im)[1];
                const words = s.memory.read(BigInt("0x" + base), 7, 32).map(Number);
                const keys = ["cpu_hz","cycles_per_ms","received","sent","rejected","io_errors","stack_used_bytes"];
                console.log(JSON.stringify(Object.fromEntries(keys.map((key,i)=>[key,words[i]]))));
            } else {
                const data = s.memory.read(BigInt(image.address), image.size / 4, 32);
                const changed = data.findIndex(value => value !== BigInt(fill));
                console.log(image.name, "task stack used (bytes)", changed < 0 ? 0 : image.size - changed * 4);
            }
        } else {
            s.target.reset();
            s.memory.loadProgram(image.file);
            if (index) s.memory.write(BigInt(image.address), Array(image.size / 4).fill(fill), 32);
            console.log("Loaded", image.name, "at PC 0x" + s.registers.read("PC").toString(16));
        }
    }
    // Ready the workers before starting the coordinator's initial barrier.
    for (const i of [1, 2, 0]) sessions[i].target.run(false);
    if (!stats) sleep(1500);
    for (const s of sessions.reverse()) s.target.disconnect();
} finally {
    ds.shutdown();
}

