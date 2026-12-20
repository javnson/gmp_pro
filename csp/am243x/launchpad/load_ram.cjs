/* CCS scripting/run.bat load_ram.cjs <image.out> [--system-reset] */
require("../ram.cjs").single(/^gmp_am243x_(uart|udp)\.(release|debug)\.out$/);
