"""Bridge CCS build configurations to the same AM243x SDK rules used offline.

Run from the imported project directory. Building a boot image never programs
the board. Only clean directories marked as products of this builder.
"""

import argparse
import os
from pathlib import Path
import shutil
import subprocess
import sys


CSP = Path(__file__).resolve().parent
LP = CSP / "launchpad"
PIL = CSP.parents[1] / "ctl/suite/pgs_pvess/project/am243x"
ROLES = ("coordinator", "pv", "ess")


def tool_path(key: str, default: Path) -> Path:
    """Use CCS's installed product and compiler locations when supplied."""
    return Path(os.getenv(key) or default).resolve()


def build(project: Path, mode: str, clean: bool) -> None:
    """Build one isolated configuration and validate its actual ARM outputs."""
    pil = project == PIL
    if project not in (LP, PIL):
        raise ValueError("Import the project in place, without copying it into the workspace.")
    variants = ["RAM_Debug", "FLASH_Release"]
    extra = "MULTI_" if pil else "UART_"
    if mode not in variants + [extra + key for key in variants]:
        raise ValueError(f"Unknown build configuration: {mode}")
    directory = project / mode
    if directory.resolve().parent != project or directory.is_symlink() or directory.resolve() != directory:
        raise ValueError(f"Unsafe build directory: {directory}")
    marker = directory / ".gmp-am243x-build"
    if marker.is_symlink() or (marker.exists() and marker.read_text(encoding="ascii") != mode):
        raise ValueError(f"Invalid configuration marker: {marker}")
    if clean:
        if marker.is_file():
            shutil.rmtree(directory)
        return
    directory.mkdir(exist_ok=True)
    if not marker.exists() and any(p.name != ".clangd" for p in directory.iterdir()):
        raise ValueError(f"Refusing to use an existing nonempty directory: {directory}")
    marker.write_text(mode, encoding="ascii")
    multi = mode.startswith("MULTI_")
    flash = mode.endswith("Release")
    profile = "release" if flash else "debug"
    test = "uart" if mode.startswith("UART_") else "udp"
    settings = directory / "sdpe_mgr"
    precision = "double"
    tree = directory / precision if multi else directory
    target = f"pvess_{precision}.out" if pil else f"gmp_am243x_{test}.{profile}.out"
    roles = ROLES if multi else ("single",)
    outputs = [tree / role / target if multi else tree / target for role in roles]
    stem = directory / ("pvess_multi" if multi else outputs[0].stem)
    # Remove old deliverables before any failing tool can leave a mixed set of cores.
    for image in outputs:
        if image.resolve() != image:
            raise ValueError(f"Redirected build output: {image}")
    if flash:
        for suffix in (".appimage", ".appimage.hs_fs"):
            (directory / (stem.name + suffix)).unlink(missing_ok=True)
    for image in outputs:
        image.unlink(missing_ok=True)
        image.with_suffix(".map").unlink(missing_ok=True)

    ccs = tool_path("IDE_ROOT", Path("C:/ti/ccs2002/ccs"))
    sdk = tool_path("SDK_ROOT", Path("C:/ti/mcu_plus_sdk_am243x_10_01_00_32"))
    compiler = tool_path("COMPILER_ROOT", ccs / "tools/compiler/ti-cgt-armllvm_4.0.1.LTS")
    syscfg = tool_path("SYSCFG_PATH", sdk.parent / "sysconfig_1.21.2")
    make = ccs / "utils/bin/gmake.exe"
    node = ccs / "tools/node/node.exe"
    for tool in (make, node, compiler / "bin/tiarmclang.exe", sdk / "imports.mak", syscfg / "dist/cli.js"):
        if not tool.is_file():
            raise FileNotFoundError(f"Missing TI tool or SDK file: {tool}")
    if any(" " in str(p) for p in (directory, ccs, sdk, compiler, syscfg)):
        raise ValueError("TI SDK makefiles require paths without spaces.")
    # A nested make must not inherit the IDE targets or invoke this bridge again.
    env = os.environ.copy()
    for key in ("CCS_CONFIG", "MAKEFLAGS", "MAKEOVERRIDES", "MFLAGS", "GNUMAKEFLAGS", "MAKELEVEL"):
        env.pop(key, None)

    def run(*args, cwd=directory):
        subprocess.run(args, cwd=cwd, env=env, check=True)

    if pil:
        run(sys.executable, "-B", PIL.parents[1] / "sdpe_general/generate.py", "am243x", settings)
    if multi:
        tree.mkdir(exist_ok=True)
        run(sys.executable, "-B", PIL / "multi_syscfg.py", sdk, syscfg, cwd=tree)
    for role, image in zip(roles, outputs):
        folder = image.parent
        # The SDK debug network archives alone overflow the 768 KiB coordinator
        # partition. Keep the application debuggable and link the compact SDK
        # archives there. Never borrow memory from a running worker.
        libraries = "release" if role == "coordinator" else profile
        run(make, "-C", folder, f"ConfigName={libraries}", "-j4", "-f", project / "makefile", f"TEST={test}", f"PROFILE={profile}",
            f"ROLE={role}", f"PRECISION={precision}", f"SDPE_DIR={settings.as_posix()}",
            f"CCS_PATH={ccs.as_posix()}", f"MCU_PLUS_SDK_PATH={sdk.as_posix()}",
            f"CGT_TI_ARM_CLANG_PATH={compiler.as_posix()}", f"SYSCFG_PATH={syscfg.as_posix()}")
        if not image.is_file() or not image.with_suffix(".map").is_file():
            raise RuntimeError(f"Missing ELF or linker map for {target}")
    if multi:
        run(node, PIL / "load_multi.cjs", "--check", tree)
    else:
        run(node, project / "load_ram.cjs", "--check", outputs[0])
    if flash:
        run(sys.executable, "-B", LP / "bootimage.py", "--ccs", ccs, "--sdk", sdk, "--out", stem, *outputs)
    print(f"GMP AM243x build verified: {mode}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode")
    parser.add_argument("action", choices=("all", "clean"))
    args = parser.parse_args()
    try:
        build(Path.cwd().resolve(), args.mode, args.action == "clean")
    except (OSError, ValueError, RuntimeError, subprocess.CalledProcessError) as error:
        sys.exit(f"error: AM243x build failed: {error}")
