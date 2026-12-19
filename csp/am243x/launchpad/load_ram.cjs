/* Invoke with CCS 20 scripting/run.bat after the board has booted SBL_NULL.
 * Restrict loads to this project's RAM-linked tests. No flash programming. */
const path = require("node:path");
const fs = require("node:fs");
const image = process.argv[3] && path.resolve(process.argv[3]);
if (!image || !/^gmp_am243x_(uart|udp)\.(release|debug)\.out$/.test(path.basename(image)) ||
    !fs.existsSync(image)) {
    throw Error("Pass the path to a built gmp_am243x_{uart,udp}.{release,debug}.out");
}
// Verify ELF32 little-endian ARM segments before opening the debugger.
// The two SDK layouts use only the vector table and the MSRAM window.
const elf = fs.readFileSync(image);
if (elf.toString("hex", 0, 6) !== "7f454c460101" || elf.readUInt16LE(18) !== 40 ||
    elf.readUInt16LE(42) !== 32 || !elf.readUInt16LE(44)) {
    throw Error("Expected a little-endian Cortex-R5 ELF32 image");
}
let foundVectors = false;
for (let i = 0; i < elf.readUInt16LE(44); i++) {
    const h = elf.readUInt32LE(28) + 32 * i;
    if (elf.readUInt32LE(h) !== 1) continue;
    const addr = elf.readUInt32LE(h + 12);
    const limit = addr + elf.readUInt32LE(h + 20);
    const vectors = addr === 0 && limit === 0x40;
    if (elf.readUInt32LE(h + 8) !== addr ||
        !(vectors || (addr >= 0x70080000 && limit <= 0x701e0000))) {
        throw Error("Unexpected load segment at 0x" + addr.toString(16));
    }
    foundVectors ||= vectors;
}
if (!foundVectors) throw Error("Missing R5 vector table");
if (process.argv[2] === "--check") {
    console.log("RAM layout OK: " + image);
    return;
}
const ds = initScripting();
ds.setScriptingTimeout(45000);
try {
    ds.configure(path.join(__dirname, "targetConfigs", "LP_AM243.ccxml"));
    const s = ds.openSession(/MAIN_Cortex_R5_0_0$/);
    s.target.connect();
    s.target.halt();
    console.log("R5FSS0-0 PC 0x" + s.registers.read("PC").toString(16) +
                ", MAIN_DEVSTAT 0x" + s.memory.readOne(0x43000030n, 32).toString(16));
    s.target.reset();
    s.memory.loadProgram(image);
    console.log("Loaded " + image + " at PC 0x" + s.registers.read("PC").toString(16));
    s.target.run(false);
    s.target.disconnect();
    console.log("Disconnected. Verify the running image with check.py.");
} finally {
    ds.shutdown();
}
