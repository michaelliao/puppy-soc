#!/usr/bin/env python3
#-*- coding: utf-8 -*-

import argparse
import hashlib
import os
import sys
from collections import defaultdict
from pathlib import Path


# 只扫描这些扩展名（不区分大小写）
EXTENSIONS = {".v", ".sv", ".svh", ".ipc", ".mod"}

# 排除以下文件名:
EXCLUDES = {"top.sv", "top_tb.sv", "uart_cmd.sv"}

CHUNK_SIZE = 1024 * 1024


# ANSI colors:
RED = "\033[31m"
YELLOW = "\033[33m"
RESET = "\033[0m"


def file_hash(path: Path) -> str:
    """计算文件 SHA256，分块读取。"""
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(CHUNK_SIZE), b""):
            h.update(chunk)
    return h.hexdigest()


def scan(root: Path):
    # 文件名 -> 文件路径列表
    files_by_name = defaultdict(list)

    def on_error(error):
        print(f"Warning: {error}", file=sys.stderr)

    # 第一阶段：收集文件，不计算哈希
    for current, _, filenames in os.walk(root, onerror=on_error):
        current_path = Path(current)

        for filename in filenames:
            if Path(filename).name.lower() in EXCLUDES:
                continue
            if Path(filename).suffix.lower() not in EXTENSIONS:
                continue

            files_by_name[filename].append(current_path / filename)

    # 第二阶段：只处理存在重名的文件
    for filename in sorted(files_by_name):
        files = files_by_name[filename]

        if len(files) < 2:
            continue

        # SHA256 -> [目录列表]
        versions = defaultdict(list)

        for path in files:
            try:
                digest = file_hash(path)
            except OSError as e:
                print(f"Warning: cannot read {path}: {e}",
                      file=sys.stderr)
                continue

            rel_dir = path.parent.relative_to(root)
            dir_name = str(rel_dir).replace("\\", "/") or "."

            versions[digest].append(dir_name)

        # 所有文件内容相同，不输出
        if len(versions) <= 1:
            continue

        print(f"{RED}{filename}{RESET}: {len(files)} files")

        # 按版本文件数量降序排列
        sorted_versions = sorted(
            versions.values(),
            key=lambda dirs: (-len(dirs), sorted(dirs))
        )

        for dirs in sorted_versions:
            dirs.sort()
            colored_dirs = [f"{YELLOW}{d}{RESET}" for d in dirs]
            print(f"    {len(dirs)}: {', '.join(colored_dirs)}")


def main():
    parser = argparse.ArgumentParser(
        description="Find same-name files with different contents."
    )

    parser.add_argument(
        "directory",
        nargs="?",
        default=".",
        help="Root directory to scan (default: current directory)"
    )

    args = parser.parse_args()
    root = Path(args.directory).resolve()

    if not root.is_dir():
        parser.error(f"Not a directory: {root}")

    scan(root)


if __name__ == "__main__":
    main()
