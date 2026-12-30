"""项目路径工具。"""

from pathlib import Path


def project_root() -> Path:
    """返回项目根目录。"""
    return Path(__file__).resolve().parents[2]


def resolve_from_root(relative_path: str) -> Path:
    """把相对项目根目录的路径转成绝对路径。"""
    return (project_root() / relative_path).resolve()
