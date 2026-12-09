#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""check_foxglove_layout.py —— 导入前静态校验 Foxglove 布局文件

为什么需要它
--------------------------------------------------------------------
Foxglove 布局里最容易错的就是 layout 字段的类型：
  - 写成 JSON 字符串 -> 导入报 "Unknown panel type: {\"first\":..."
  - 写成对象         -> 正确
而错误的报错信息完全看不出根因（它把整段文本当面板 ID 按 `!` 切开）。
本脚本按 schema 逐节点检查，在导入前把这类错误挡掉。

校验项
--------------------------------------------------------------------
1. 顶层键必须是 configById / globalVariables / userNodes /
   playbackConfig / layout
2. layout 必须是 JSON 对象（不是字符串）
3. 分支节点必须恰好含 first / second / direction / splitPercentage
4. direction 只能是 row 或 column
5. splitPercentage 必须在 (0, 100) 区间
6. 叶节点必须是 "PanelType!id" 形式，且存在于 configById
7. configById 的每个键都要是 "PanelType!id" 形式
8. 不允许有未被布局引用的孤立面板

用法
--------------------------------------------------------------------
    /usr/bin/python3 tools/check_foxglove_layout.py            # 校验默认两个布局
    /usr/bin/python3 tools/check_foxglove_layout.py a.json b.json
退出码 0 表示全部通过，1 表示存在问题。
"""

import json
import os
import re
import sys

PANEL_ID = re.compile(r"^[A-Za-z0-9_]+!.+$")
BRANCH_KEYS = {"first", "second", "direction", "splitPercentage"}
TOP_KEYS = {"configById", "globalVariables", "userNodes", "playbackConfig", "layout"}

DEFAULT_FILES = ["模拟ROS布局.json", "C++启动模拟布局.json"]

errors = []


def check_node(node, path, ids):
    """返回 (叶节点数, 分叉数)；错误累积到全局 errors。"""
    if isinstance(node, str):
        if not PANEL_ID.match(node):
            errors.append(f"{path}: 叶节点格式非法 {node!r}（应为 PanelType!id）")
        elif node not in ids:
            errors.append(f"{path}: 引用了不存在的面板 {node!r}")
        return 1, 0

    if not isinstance(node, dict):
        errors.append(f"{path}: 节点既不是字符串也不是对象，而是 {type(node).__name__}")
        return 0, 0

    extra = set(node) - BRANCH_KEYS
    missing = BRANCH_KEYS - set(node)
    if extra:
        errors.append(f"{path}: 分支节点有多余键 {sorted(extra)}")
    if missing:
        errors.append(f"{path}: 分支节点缺键 {sorted(missing)}")
        return 0, 1

    if node["direction"] not in ("row", "column"):
        errors.append(f"{path}: direction={node['direction']!r}，只能是 row 或 column")

    sp = node["splitPercentage"]
    if not isinstance(sp, (int, float)) or not (0 < sp < 100):
        errors.append(f"{path}: splitPercentage={sp!r} 必须在 0~100 之间")

    leaves = branches = 0
    for side in ("first", "second"):
        leaf, branch = check_node(node[side], f"{path}.{side}", ids)
        leaves += leaf
        branches += branch
    return leaves, branches + 1


def check_file(path):
    name = os.path.basename(path)

    if not os.path.exists(path):
        errors.append(f"{name}: 文件不存在")
        return

    with open(path, encoding="utf-8") as f:
        try:
            doc = json.load(f)
        except json.JSONDecodeError as e:
            errors.append(f"{name}: JSON 解析失败 {e}")
            return

    top = set(doc)
    if top != TOP_KEYS:
        errors.append(
            f"{name}: 顶层键不符，多 {sorted(top - TOP_KEYS) or '无'}，"
            f"缺 {sorted(TOP_KEYS - top) or '无'}"
        )

    layout = doc.get("layout")
    if not isinstance(layout, dict):
        errors.append(
            f"{name}: layout 必须是对象，实际是 {type(layout).__name__}"
            "（写成字符串会导致导入时报 Unknown panel type）"
        )
        print(f"--- {name}: 致命错误，跳过树校验")
        return

    ids = set(doc.get("configById", {}))
    types = set()
    for key in ids:
        if not PANEL_ID.match(key):
            errors.append(f"{name}: configById 的键 {key!r} 格式非法")
        else:
            types.add(key.split("!")[0])

    # Image 面板的配置必须是 {"imageMode": {"imageTopic": "..."}}（嵌套对象）。
    # Foxglove 2.42 运行时读的是 config.imageMode.imageTopic；一旦把 imageMode
    # 写成字符串（例如 "image"），这个表达式得到 undefined，面板会永远空白，
    # 而且不报任何错误——比报错更难查，所以这里强制校验。
    #
    # 另外 Image 面板内部走 ThreeDeeRender，默认 config 就是 asar 里 ru("image")
    # 的返回值：imageMode / scene / imageAnnotations / transforms / topics / layers。
    # "Import from file" 是整份替换不合并默认值，少一个键都可能让订阅逻辑抛
    # TypeError（表现同样是空白零报错），因此这里要求 6 个键齐全。
    IMAGE_KEYS = ("imageMode", "scene", "imageAnnotations", "transforms", "topics", "layers")
    for key, cfg in doc.get("configById", {}).items():
        if not key.startswith("Image!"):
            continue
        cfg = cfg or {}
        im = cfg.get("imageMode")
        if not isinstance(im, dict):
            errors.append(
                f"{name}: {key} 的 imageMode 必须是对象，实际是 "
                f"{type(im).__name__}（正确写法 {{\"imageMode\": {{\"imageTopic\": \"/xxx\"}}}}）"
            )
        elif not im.get("imageTopic"):
            errors.append(f"{name}: {key} 的 imageMode.imageTopic 为空，面板会空白")
        lacked = [k for k in IMAGE_KEYS if k not in cfg]
        if lacked:
            errors.append(f"{name}: {key} 缺少默认 config 键 {lacked}（导入是整份替换，"
                          f"缺键会让面板订阅逻辑抛异常 → 空白零报错）")

    leaves, branches = check_node(layout, "layout", ids)
    used = set()

    def collect(n):
        if isinstance(n, str):
            used.add(n)
        else:
            collect(n["first"])
            collect(n["second"])

    collect(layout)
    unused = ids - used
    if unused:
        errors.append(f"{name}: 有面板未被布局引用 {sorted(unused)}")

    print(f"--- {name}")
    print(f"    面板类型: {sorted(types)}")
    print(f"    叶节点 {leaves} / 分叉 {branches} / 未引用面板 {sorted(unused) or '无'}")

    # 二叉树的不变量：n 个叶子必然对应 n-1 个分叉
    if leaves and branches != leaves - 1:
        errors.append(f"{name}: 树不平衡，{leaves} 个叶节点应对应 {leaves - 1} 个分叉，实际 {branches}")


def main():
    args = sys.argv[1:]
    paths = args if args else DEFAULT_FILES

    # 允许在任意目录下调用，默认按脚本所在项目的根目录找文件
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    paths = [p if os.path.isabs(p) or os.path.exists(p) else os.path.join(root, p) for p in paths]

    for p in paths:
        check_file(p)

    print()
    if errors:
        print(f"发现 {len(errors)} 个问题：")
        for e in errors:
            print("  -", e)
        return 1

    print("校验通过：layout 为对象，树结构、面板 ID、splitPercentage 全部符合 schema")
    return 0


if __name__ == "__main__":
    sys.exit(main())
