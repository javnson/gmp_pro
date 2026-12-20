/* Shared XDS110 RAM loader for LP-AM243. Never programs external flash. */
const fs = require("node:fs");
const path = require("node:path");

const target = path.join(__dirname, "launchpad", "targetConfigs", "LP_AM243.ccxml");
const sleep = ms => Atomics.wait(new Int32Array(new SharedArrayBuffer(4)), 0, 0, ms);

/** Reject an invalid ARM ELF or any segment outside the core's own memory before connecting. */
function checkElf(file, begin, end) {
    const elf = fs.readFileSync(file);
    if (elf.length < 52 || elf.toString("hex", 0, 6) !== "7f454c460101" ||
        elf.readUInt16LE(16) !== 2 || elf.readUInt16LE(18) !== 40 || elf.readUInt16LE(42) !== 32)
        throw Error("Expected a little-endian ARM ELF32 executable: " + file);
    const table = elf.readUInt32LE(28), count = elf.readUInt16LE(44);
    if (table + count * 32 > elf.length) throw Error("Truncated program header table");
    let vectors = false, code = false;
    for (let i = 0; i < count; i++) {
        const h = table + i * 32;
        if (elf.readUInt32LE(h) !== 1) continue;
        const addr = elf.readUInt32LE(h + 12), size = elf.readUInt32LE(h + 16);
        const bytes = elf.readUInt32LE(h + 20);
        if (elf.readUInt32LE(h + 8) !== addr || size > bytes || elf.readUInt32LE(h + 4) + size > elf.length)
            throw Error("Invalid load segment: " + file);
        if (addr === 0 && size === 64 && bytes === 64) vectors = true;
        else if (addr >= begin && addr + bytes <= end) {
            if (size && (elf.readUInt32LE(h + 24) & 1)) code = true;
        } else throw Error("Unexpected load address 0x" + addr.toString(16) + " in " + file);
    }
    if (!vectors || !code) throw Error("Missing vectors or executable MSRAM segment: " + file);
}

/** Restart the SBL_NULL initialization sequence before reusing CPSW/UDMA. */
function systemReset(session) {
    if (!session.target.getResets()["System Reset"]) throw Error("System Reset unavailable");
    session.target.reset("System Reset");
    sleep(2400);
    if (session.target.isConnected()) session.target.disconnect();
    session.target.connect();
    session.target.halt();
}

/** Check, load or inspect one known single-core image. */
function single(allowed, inspect) {
    const image = process.argv[3] && path.resolve(process.argv[3]);
    const option = process.argv[4];
    if (!image || !allowed.test(path.basename(image))) throw Error("Expected a matching RAM .out file");
    if (process.argv.length > 5 || (option && option !== "--system-reset" && !(inspect && option === "--stats")))
        throw Error("Unexpected loader option");
    checkElf(image, 0x70080000, 0x701e0000);
    if (process.argv[2] === "--check") {
        console.log("RAM layout OK: " + image);
        return;
    }
    const ds = initScripting();
    ds.setScriptingTimeout(45000);
    try {
        ds.configure(target);
        const s = ds.openSession(/MAIN_Cortex_R5_0_0$/);
        s.target.connect();
        s.target.halt();
        console.log("R5FSS0-0 PC 0x" + s.registers.read("PC").toString(16) +
                    ", MAIN_DEVSTAT 0x" + s.memory.readOne(0x43000030n, 32).toString(16));
        if (option === "--stats") {
            try {
                inspect(s, image);
            } finally {
                s.target.run(false);
                s.target.disconnect();
            }
            return;
        }
        if (option === "--system-reset") systemReset(s);
        s.target.reset();
        s.memory.loadProgram(image);
        console.log("Loaded " + image + " at PC 0x" + s.registers.read("PC").toString(16));
        s.target.run(false);
        sleep(1200); // Avoid a debugger halt during clock calibration.
        s.target.disconnect();
    } finally {
        ds.shutdown();
    }
}

module.exports = {checkElf, single, sleep, systemReset, target};
