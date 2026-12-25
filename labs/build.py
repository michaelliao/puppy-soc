#!/usr/bin/env python3
#-*- coding: utf-8 -*-

"""
处理Gowin工程的命令行工具，执行配置/综合/布线/烧录等。

用法:

    cd labs/uart
    ../build.py --flow clean --flow gsyn --flow gpnr

自动在当前目录查找<project>.gprj文件，若找不到或有多个则报错。

--flow <action>参数说明：

gcfg: 生成默认的配置文件 impl/<project>_process_config.json
gsyn: 用Gowin EDA综合
gpnr: 用Gowin EDA布线
burn: 用Gowin programmer_cli烧录到板子，自动检测USB
clean: 删除sim目录；删除impl目录但保留config文件
floor: 用fpga-tools/floor_planner/floor_planner.py根据rtl/top.sv的端口生成管脚约束文件src/<project>.cst
isyn: 用iverilog编译rtl和tb目录(tb可选)下的源文件，每个testbench编译成一个sim/build/<tb>.vvp，只编译不运行
test: 依次运行isyn编译出的sim/build/<tb>.vvp，用-t <tb>指定只运行某个testbench
"""


import argparse
import os
import re
import shutil
import stat
import subprocess
import sys
import time
from pathlib import Path
from types import SimpleNamespace
import xml.etree.ElementTree as ET


# ANSI colors:
RED = "\033[31m"
YELLOW = "\033[33m"
GREEN = "\033[32m"
CYAN = "\033[36m"
RESET = "\033[0m"


# 如果环境变量 FPGA_BOARD 不存在，就用 DEFAULT_FPGA_BOARD:
DEFAULT_FPGA_BOARD = "Xiaomeige_ACG720_138K_GW5AT-LV138PG484A.ini"


def info(message: str) -> None:
    print(f"{CYAN}[INFO]{RESET} {message}")


def warn(message: str) -> None:
    print(f"{YELLOW}[WARN]{RESET} {message}")


def error(message: str) -> None:
    print(f"{RED}[ERROR]{RESET} {message}", file=sys.stderr)


def fail(message: str) -> None:
    error(message)
    raise SystemExit(1)


def find_project(project_arg: str | None, current_dir: Path) -> Path:
    """
    查找指定gprj文件，或者在当前目录查找*.gprj
    """
    if project_arg:
        project = Path(project_arg).expanduser()
        if not project.is_absolute():
            project = current_dir / project
        project = project.resolve()

        if not project.is_file():
            fail(f"Project file not found: {project}")
        if project.suffix.lower() != ".gprj":
            fail(f"Invalid project file (expected .gprj): {project}")
        return project

    projects = sorted(
        (path for path in current_dir.glob("*.gprj") if path.is_file()),
        key=lambda path: path.name.lower(),
    )

    if not projects:
        fail(f"No .gprj project found in current directory: {current_dir}")

    if len(projects) > 1:
        paths = "\n".join(f"  {path}" for path in projects)
        fail(f"Multiple .gprj projects found:\n{paths}\nSpecify --project.")

    return projects[0].resolve()


def locate_gowin() -> SimpleNamespace:
    """
    查找并返回Gowin的安装目录/gw_sh.exe路径/qt plugin目录/programmer_cli路径

    先查找环境变量GOWIN_HOME，没设置就在C:\\Gowin中搜索子目录Gowin_V*
    """
    gowin_home = ""
    configured_home = os.environ.get("GOWIN_HOME", "").strip()
    if configured_home:
        gowin_home = Path(configured_home).expanduser().resolve()
        info(f"Found env GOWIN_HOME={configured_home}")
    else:
        gowin_base = Path(r"C:\Gowin")
        if gowin_base.is_dir():
            # search sub dir by name "Gowin_V*":
            candidates = sorted(
                (path for path in gowin_base.glob("Gowin_V*") if path.is_dir()),
                key=lambda path: path.name.lower(),
            )
            if not candidates:
                fail(f"No Gowin_V* installation found in {gowin_base}.")
            if len(candidates) > 1:
                paths = "\n".join(f"  {path}" for path in candidates)
                fail(
                    "Multiple Gowin installations found:\n"
                    f"{paths}\n"
                )
            gowin_home = candidates[0].resolve()

    gw_sh = gowin_home / "IDE" / "bin" / "gw_sh.exe"
    qt_plugin_path = gowin_home / "IDE" / "plugins" / "qt" / "platforms"
    qwindows = qt_plugin_path / "qwindows.dll"
    programmer_cli = gowin_home / "Programmer" / "bin" / "programmer_cli.exe"

    if not gw_sh.is_file():
        fail(f"Cannot find gw_sh.exe: {gw_sh}")

    if not qwindows.is_file():
        fail(f"Cannot find qwindows.dll: {qwindows}")

    if not programmer_cli.is_file():
        fail(f"Cannot find programmer_cli: {programmer_cli}")

    return SimpleNamespace(
        gowin_home = gowin_home,
        gw_sh = gw_sh,
        qt_plugin_path = qt_plugin_path,
        programmer_cli = programmer_cli
    )


def locate_oss() -> SimpleNamespace:
    """
    查找并返回OSS CAD Suite的安装目录/iverilog.exe路径/vvp.exe路径/gtkwave.exe路径/yosys.exe路径

    先查找环境变量OSS_HOME，没设置就依次在C:\\, ~\\, ~\\Applications下搜索子目录oss-cad-suite
    """
    oss_home = ""
    configured_home = os.environ.get("OSS_HOME", "").strip()
    if configured_home:
        oss_home = Path(configured_home).expanduser().resolve()
        info(f"Found env OSS_HOME={configured_home}")
    else:
        search_dirs = ("C:\\", "~\\", "~\\Applications")
        # search sub dir by name "oss-cad-suite":
        for search_dir in search_dirs:
            candidate = Path(search_dir).expanduser() / "oss-cad-suite"
            if candidate.is_dir():
                oss_home = candidate.resolve()
                break
        if not oss_home:
            fail(f"No oss-cad-suite installation found in: {', '.join(search_dirs)}.")

    bin_dir = oss_home / "bin"
    iverilog = bin_dir / "iverilog.exe"
    vvp = bin_dir / "vvp.exe"
    gtkwave = bin_dir / "gtkwave.exe"
    yosys = bin_dir / "yosys.exe"

    if not iverilog.is_file():
        fail(f"Cannot find iverilog.exe: {iverilog}")

    if not vvp.is_file():
        fail(f"Cannot find vvp.exe: {vvp}")

    if not gtkwave.is_file():
        fail(f"Cannot find gtkwave.exe: {gtkwave}")

    if not yosys.is_file():
        fail(f"Cannot find yosys.exe: {yosys}")

    return SimpleNamespace(
        oss_home = oss_home,
        iverilog = iverilog,
        vvp = vvp,
        gtkwave = gtkwave,
        yosys = yosys
    )


def locate_gcfg(project_file: Path) -> Path:
    " 根据 project 工程文件定位 config 文件路径 "
    project_name = project_file.stem
    return project_file.parent / "impl" / f"{project_name}_process_config.json"


def is_testbench(path: Path) -> bool:
    " 文件名以 _tb 结尾的是 testbench "
    return path.stem.lower().endswith("_tb")


def find_sim_srcs(project_file: Path) -> list[Path]:
    """
    递归收集 rtl 和 tb 目录(tb 可选)下的 *.sv / *.v 文件

    排序: *_pkg.sv 在最前(iverilog 按命令行顺序解析 package), 然后是其余 rtl 文件, tb 中的辅助文件, *_tb.sv 在最后
    """
    project_dir = project_file.parent
    srcs = []
    for src_dir in (project_dir / "rtl", project_dir / "tb"):
        if src_dir.is_dir():
            srcs += (path for path in src_dir.rglob("*")
                     if path.is_file() and path.suffix.lower() in (".sv", ".v"))

    def order(path: Path):
        name = path.name.lower()
        if name == "pkg.sv" or name.endswith("_pkg.sv"):
            group = 0
        elif is_testbench(path):
            group = 3
        else:
            group = 1 if path.is_relative_to(project_dir / "rtl") else 2
        return (group, str(path).lower())

    return sorted(srcs, key=order)


def remove_readonly(func, path, _exc):
    " shutil.rmtree 的 onexc 回调: 清除只读属性后重试; Gowin 生成的 *.bin / *.binx / *.fs 带只读属性, 否则删除时报 WinError 5 "
    os.chmod(path, stat.S_IWRITE)
    func(path)


def run_clean(project_file: Path):
    " 执行 clean: 删除 sim 目录; 删除 impl 目录但保留 config 文件 "
    project_dir = project_file.parent

    sim_dir = project_dir / "sim"
    if sim_dir.exists():
        shutil.rmtree(sim_dir, onexc=remove_readonly)
        info(f"Deleted: {sim_dir}")
    else:
        info(f"Not found: {sim_dir}")

    impl_dir = project_dir / "impl"
    config_path = locate_gcfg(project_file)
    if impl_dir.exists():
        for path in impl_dir.iterdir():
            if path == config_path:
                continue
            if path.is_dir():
                shutil.rmtree(path, onexc=remove_readonly)
            else:
                path.unlink()
            info(f"Deleted: {path}")
        if not config_path.exists():
            impl_dir.rmdir()
            info(f"Deleted: {impl_dir}")
    else:
        info(f"Not found: {impl_dir}")


def run_floor(project_file: Path):
    " 执行 floor: 用 floor_planner.py 根据 rtl/top.sv 的端口生成管脚约束文件 src/<project>.cst "
    project_dir = project_file.parent

    floor_planner_path = Path(__file__).resolve().parent.parent / "fpga-tools" / "floor_planner"
    board_name = os.environ.get("FPGA_BOARD", DEFAULT_FPGA_BOARD).strip()
    top_file = project_dir / "rtl" / "top.sv"
    cst_file = project_dir / "src" / f"{project_file.stem}.cst"

    if not cst_file.parent.exists():
        cst_file.parent.mkdir(parents=True, exist_ok=True)
        info(f"Created: {cst_file.parent}")

    floor_cmd = [sys.executable, str(floor_planner_path / "floor_planner.py"),
                 "-ini", str(floor_planner_path / "board" / board_name),
                 "-v", str(top_file),
                 "-cst", str(cst_file)]
    info("Run: " + " ".join(floor_cmd))
    subprocess.run(floor_cmd, check=True)


def run_gcfg(project_file: Path):
    " 执行 gcfg: 生成默认配置文件 "
    config_path = locate_gcfg(project_file)
    parent_dir = config_path.parent
    if not parent_dir.exists():
        parent_dir.mkdir(parents=True, exist_ok=True)
        info(f"Created: {parent_dir}")

    # write config file:
    config = f"""{{
    "OUTPUT_BASE_NAME": "{project_file.stem}",
    "Process_Configuration_Verion": "1.0",
    "TopModule": "top",
    "Verilog_Standard": "Vlg_Std_Sysv2017"
}}
"""
    config_path.write_text(config, encoding="utf-8", newline="\n")
    info(f"Wrote to: {config_path}")
    print(config)


def run_gsyn_gpnr(gowin_env: SimpleNamespace, project_file: Path, syn: bool, pnr: bool):
    # Generate script "<projectName>.tmp.tcl" in the current directory.
    build_tcl = project_file.parent / f"{project_file.stem}.tmp.tcl"
    tcl_content = f"cd {{{project_file.parent}}}\n" + f"open_project {{{project_file}}}\n"
    if syn:
        tcl_content += "run syn\n"
    if pnr:
        tcl_content += "run pnr\n"
    build_tcl.write_text(tcl_content, encoding="utf-8", newline="\n")

    info(f"Content of build script: {build_tcl}")
    print(tcl_content)
    print()

    env = os.environ.copy()
    env["QT_QPA_PLATFORM_PLUGIN_PATH"] = str(gowin_env.qt_plugin_path)

    info(f"Run: {gowin_env.gw_sh} {build_tcl}")
    subprocess.run([str(gowin_env.gw_sh), str(build_tcl)], env=env, check=True)


def run_burn(gowin_env: SimpleNamespace, project_file: Path):
    # detect device:
    root = ET.parse(project_file).getroot()
    device_node = root.find("Device")
    device = device_node.attrib.get("name") if device_node is not None else ""
    pos = device.find("-")
    series = device[:pos] if pos > 0 else ""

    # detect fs:
    fs = project_file.parent / "impl" / "pnr" / f"{project_file.stem}.fs"

    if not series:
        fail(f"Cannot detect series from: {project_file}")
    if not device:
        fail(f"Cannot detect device from: {project_file}")
    if not fs.is_file():
        fail(f"Cannot find FS file: {fs}")
    info(f"Series  : {series}")
    info(f"Device  : {device}")
    info(f"FS File : {fs}")

    cable = scan_cables(gowin_env)
    if not cable:
        fail("Cannot detect USB cable.")
    info(f"Detect USB cable: type={cable.type}, port={cable.port}, index={cable.index}, location={cable.location}")

    burn_cmd = [str(gowin_env.programmer_cli),
                "--fsFile", str(fs),
                "--device", device,
                "--cable-index", str(cable.index),
                "--location", str(cable.location),
                "--run", "2" # 2 = SRAM Program
               ]
    info("Run: " + " ".join(burn_cmd))
    subprocess.run(burn_cmd, check=True)


def scan_cables(gowin_env: SimpleNamespace):
    _CABLE_RE = re.compile(r"Cable found:\s*(?P<port>(?P<type>[^(]+\([^)]+\))/[^/\s]+/(?P<loc>\d+)/[^\s]+)\s*\(USB location:(?P<loc2>\d+)\)")
    info(f"Run: {gowin_env.programmer_cli} --scan-cables")
    proc = subprocess.run(
        [str(gowin_env.programmer_cli), "--scan-cables"],
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        timeout=5000,
    )
    output = f"{proc.stdout}\n{proc.stderr}"
    print(output)
    for line in output.splitlines():
        m = _CABLE_RE.search(line)
        if m:
            loc = int(m.group("loc2"))
            return SimpleNamespace(
                type=m.group("type").strip(),
                port=m.group("port").strip(),
                index=cable_index_by_type(m.group("type")),
                location=loc,
            )
    return None


def cable_index_by_type(cable_type: str) -> int:
    if "GWU2X" in cable_type:
        return 0
    if "FT2CH" in cable_type:
        return 1
    if "LPT" in cable_type:
        return 2
    if "Digilent" in cable_type:
        return 3
    if "Debugger" in cable_type:
        return 4
    if "WINUSB" in cable_type:
        return 5
    fail(f"Cannot parse cable index by type: {cable_type}")


def oss_runtime_env(oss_env: SimpleNamespace) -> dict:
    " 返回启动 iverilog / vvp 用的环境变量: 同 oss-cad-suite 的 environment 脚本, 其 bin / lib 排在 PATH 最前 "
    env = os.environ.copy()
    env["PATH"] = f"{oss_env.oss_home / 'bin'};{oss_env.oss_home / 'lib'};{env['PATH']}"
    return env


def run_isyn(oss_env: SimpleNamespace, project_file: Path):
    " 执行 isyn: 用 iverilog 编译 rtl 和 tb 目录下的源文件, 每个 testbench 编译成一个 sim/build/<tb>.vvp, 只编译不运行 "
    project_dir = project_file.parent
    srcs = find_sim_srcs(project_file)
    if not srcs:
        fail(f"No source file found in: {project_dir / 'rtl'}, {project_dir / 'tb'}")

    build_dir = project_dir / "sim" / "build"
    if not build_dir.exists():
        build_dir.mkdir(parents=True, exist_ok=True)
        info(f"Created: {build_dir}")

    env = oss_runtime_env(oss_env)
    iv_flags = ["-g2012", "-Wall", f"-I{project_dir / 'rtl'}", f"-I{project_dir / 'tb'}"]

    # one .vvp per testbench, with -s <tb> making it the top; without any testbench, compile the rtl alone:
    other_srcs = [path for path in srcs if not is_testbench(path)]
    targets = [(path.stem, other_srcs + [path], ["-s", path.stem]) for path in srcs if is_testbench(path)]
    if not targets:
        targets = [(project_file.stem, other_srcs, [])]

    for top, top_srcs, top_flags in targets:
        vvp_file = build_dir / f"{top}.vvp"
        info("Run: " + " ".join([str(oss_env.iverilog), *iv_flags, "-o", str(vvp_file), *top_flags,
                                 f"({len(top_srcs)} source files)"]))
        subprocess.run([str(oss_env.iverilog), *iv_flags, "-o", str(vvp_file), *top_flags, *(str(src) for src in top_srcs)],
                       env=env, check=True)


def run_test(oss_env: SimpleNamespace, project_file: Path, testbenches: list[str] | None):
    " 执行 test: 依次运行 isyn 编译出的 sim/build/<tb>.vvp; testbenches 为空时运行全部 "
    project_dir = project_file.parent
    build_dir = project_dir / "sim" / "build"

    if testbenches:
        tb_names = testbenches
    else:
        tb_names = [path.stem for path in find_sim_srcs(project_file) if is_testbench(path)]
    if not tb_names:
        fail(f"No testbench found in: {project_dir / 'tb'}")

    for tb in tb_names:
        if not (build_dir / f"{tb}.vvp").is_file():
            fail(f"Testbench not found: {build_dir / f'{tb}.vvp'} (compile it first with -f isyn)")

    # $readmemh reads the hex files by bare name, so they must sit next to the .vvp:
    rtl_dir = project_dir / "rtl"
    if rtl_dir.is_dir():
        for hex_src in rtl_dir.rglob("*.hex"):
            if hex_src.is_file():
                shutil.copy2(hex_src, build_dir / hex_src.name)

    env = oss_runtime_env(oss_env)
    failed = []
    for tb in tb_names:
        info(f"Run: {oss_env.vvp} -i {tb}.vvp")
        errors = 0
        start = time.monotonic()
        # -i: unbuffered stdio, so the output shows up while a long testbench runs:
        with subprocess.Popen([str(oss_env.vvp), "-i", f"{tb}.vvp"], cwd=build_dir, env=env,
                              stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                              text=True, encoding="utf-8", errors="replace") as proc:
            # vvp exits 0 even after $error, so a run is judged by its "ERROR:" lines:
            for line in iter(proc.stdout.readline, ""):
                if line.startswith("ERROR:"):
                    errors += 1
                print(line, end="", flush=True)
        if errors or proc.returncode != 0:
            error(f"{tb}: FAILED ({errors} error(s), {time.monotonic() - start:.1f} s)")
            failed.append(tb)
        else:
            info(f"{tb}: PASSED ({time.monotonic() - start:.1f} s)")

    if failed:
        fail(f"{len(failed)} of {len(tb_names)} testbench(es) failed: {', '.join(failed)}")


def main():
    parser = argparse.ArgumentParser(
        description="Build a Gowin FPGA project using gw_sh.exe."
    )
    parser.add_argument(
        "--project",
        "-p",
        help="Gowin .gprj project file (default: the only .gprj in current directory).",
    )
    parser.add_argument(
        "--flow",
        "-f",
        choices=("gcfg", "gsyn", "gpnr", "burn", "clean", "floor", "isyn", "test"),
        action="append",
        required=True,
        help="Build flow (can be specified multiple): gcfg, gsyn, gpnr, burn, clean, floor, isyn, test.",
    )
    parser.add_argument(
        "--testbench",
        "-t",
        action="append",
        help="Testbench to run with -f test (can be specified multiple); default: all.",
    )
    args = parser.parse_args()
    flows = list(set(args.flow))

    current_dir = Path.cwd()
    gowin_env = locate_gowin()
    oss_env = locate_oss()
    project_file = find_project(args.project, current_dir)

    info(f"Gowin Home     : {gowin_env.gowin_home}")
    info(f"OSS Home       : {oss_env.oss_home}")
    info(f"Qt Plugins     : {gowin_env.qt_plugin_path}")
    info(f"Programmer Cli : {gowin_env.programmer_cli}")
    info(f"Flow           : {flows}")
    info(f"Project Dir    : {project_file.parent}")
    info(f"Project File   : {project_file}")
    info(f"Project name   : {project_file.stem}")
    print()

    if "clean" in flows:
        run_clean(project_file)

    if "floor" in flows:
        run_floor(project_file)

    if "gcfg" in flows:
        run_gcfg(project_file)

    if "gsyn" in flows or "gpnr" in flows:
        run_gsyn_gpnr(gowin_env, project_file, syn="gsyn" in flows, pnr="gpnr" in flows)

    if "burn" in flows:
        run_burn(gowin_env, project_file)

    if "isyn" in flows:
        run_isyn(oss_env, project_file)

    if "test" in flows:
        run_test(oss_env, project_file, args.testbench)

    print()
    info(f"Gowin {flows} completed.")


if __name__ == "__main__":
    main()
