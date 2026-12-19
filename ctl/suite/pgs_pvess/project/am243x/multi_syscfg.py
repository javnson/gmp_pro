"""Stage MCU+ SDK 10.01 SysConfig templates into a separate build directory."""
from pathlib import Path
import re
import subprocess
import sys

sdk, tools = map(Path, sys.argv[1:])
ipc = sdk / "examples/drivers/ipc/ipc_notify_echo/am243x-lp"
network = sdk / "source/networking/enet/core/examples/lwip/enet_cpsw_udpclient/am243x-lp"
roles = {"coordinator": "r5fss0-0", "pv": "r5fss0-1", "ess": "r5fss1-0"}


def replace(text, pattern, value):
    updated, count = re.subn(pattern, value, text, flags=re.M)
    if count != 1:
        raise ValueError(f"Unexpected SDK template for {pattern} ({count})")
    return updated


def stage(role, core):
    if role == "coordinator":
        src = (network / (core + "_freertos") / "example.syscfg").read_text()
        src = re.sub(r"^.*@v2CliArgs.*$", "", src, flags=re.M)
        src = replace(src, r"region1.memory_region\[3\].size\s*= .*?;", "region1.memory_region[3].size = 0xC0000;")
        src = replace(src, r"region1.memory_region\[4\].size\s*= .*?;", "region1.memory_region[4].size = 0x80000;")
        src += """
const ipc = scripting.addModule("/drivers/ipc/ipc");
const shared = mpu_armv7.addInstance();
shared.$name = "CONFIG_PIL_SHARED";
shared.size = 16;
shared.baseAddr = 0x701D0000;
shared.attributes = "NonCached";
shared.allowExecute = false;
"""
    else:
        src = (ipc / (core + "_nortos") / "example.syscfg").read_text()
        # Unused logging and RPMessage sections refer to the SDK's five-core map.
        src = re.sub(r"^(?:const section(?:8|9|10) |section(?:8|9|10)\.|ipc\.|debug_log.enableSharedMemLog).*", "", src, flags=re.M)
        begin = "0x70140000" if role == "pv" else "0x70180000"
        src = replace(src, r"region1.memory_region\[4\].manualStartAddress\s*= .*?;",
                      f"region1.memory_region[4].manualStartAddress = {begin};")
        src += "\ngeneral1.stack_size = 24576;\n"
    src += '\nipc.r5fss1_1 = "NONE";\nipc.m4fss0_0 = "NONE";\n'
    for target in roles.values():
        if target != core:
            src += 'ipc.' + target.replace('-', '_') + ' = "notify";\n'
    out = Path(role)
    out.mkdir(exist_ok=True)
    (out / "pvess.syscfg").write_text(src)
    return ["--script", str(out / "pvess.syscfg"), "--context", core, "--output", str(out / "generated")]


cmd = [tools / "nodejs/node.exe", tools / "dist/cli.js", "--product", sdk / ".metadata/product.json"]
for role, core in reversed(roles.items()):
    cmd.extend(stage(role, core))
subprocess.run(cmd, check=True)


for role in roles:
    cfg = Path(role, "generated")
    drivers = (cfg / "ti_drivers_config.c").read_text()
    if "notifyParams.numCores = 2;" not in drivers:
        raise RuntimeError(f"Wrong IPC core list for {role}")
    mpu = (cfg / "ti_dpl_config.c").read_text()
    attrs = mpu.partition(".baseAddr = 0x701D0000u,")[2].partition("}")[0]
    for item in ("MpuP_RegionSize_64K", ".isCacheable = 0", ".isSharable = 1", ".isExecuteNever = 1"):
        if item not in attrs:
            raise RuntimeError(f"Unexpected shared MPU attributes for {role}")
