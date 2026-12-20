/* CCS scripting/run.bat load_ram.cjs <image.out> [--system-reset|--stats] */
const fs = require("node:fs");
const ram = require("../../../../../csp/am243x/ram.cjs");

ram.single(/^pvess_(double|float32)\.out$/, (session, image) => {
    const map = fs.readFileSync(image.replace(/\.out$/, ".map"), "utf8");
    const match = map.match(/^([0-9a-f]+)\s+g_pvess_stats\s*$/mi);
    if (!match) throw Error("g_pvess_stats missing in linker map");
    const raw = session.memory.read(BigInt("0x" + match[1]), 7, 32).map(Number);
    const names = ["cpu_hz", "cycles_per_ms", "received", "sent", "rejected", "io_errors", "stack_used_bytes"];
    console.log(JSON.stringify(Object.fromEntries(names.map((name, i) => [name, raw[i]]))));
});
