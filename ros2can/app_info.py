"""ロゴ/バージョン/GitHubリンクなど、アプリ全体の静的情報。

main_window.py と about_dialog.py から参照する。
(NejiQuad 専用版では本家の RRST/創機立動ロゴとデスクトップアイコンの登録を外した)
"""

from __future__ import annotations

import os
import xml.etree.ElementTree as ET
from typing import Optional

from ament_index_python.packages import get_package_share_directory

PACKAGE_NAME = 'ros2can'


def _package_xml_root() -> ET.Element:
    share_dir = get_package_share_directory(PACKAGE_NAME)
    return ET.parse(os.path.join(share_dir, 'package.xml')).getroot()


def package_version() -> str:
    """git の short hash を優先する(setup.py がビルド時に resources/git_version.txt
    へ焼き込む。colcon build のたびに最新コミットへ自動で追従する)。取得できなければ
    package.xml の <version> にフォールバック。"""
    try:
        share_dir = get_package_share_directory(PACKAGE_NAME)
        with open(os.path.join(share_dir, 'resources', 'git_version.txt')) as f:
            git_hash = f.read().strip()
        if git_hash:
            return git_hash
    except Exception:
        pass
    try:
        version_el = _package_xml_root().find('version')
        if version_el is not None and version_el.text:
            return version_el.text.strip()
    except Exception:
        pass
    return '?'


def repo_url() -> Optional[str]:
    """package.xml の <url type="repository"> を返す(無ければ他のurlタグで代用)。"""
    try:
        urls = _package_xml_root().findall('url')
        for u in urls:
            if u.get('type') == 'repository' and u.text:
                return u.text.strip()
        for u in urls:
            if u.text:
                return u.text.strip()
    except Exception:
        pass
    return None


def stylesheet_text() -> str:
    """resources/style.qss (モダンダークテーマ) を読み込む。読めない場合は
    空文字を返す(Fusionスタイルのみで動作継続)。"""
    try:
        share_dir = get_package_share_directory(PACKAGE_NAME)
        path = os.path.join(share_dir, 'resources', 'style.qss')
        with open(path, 'r', encoding='utf-8') as f:
            return f.read()
    except Exception:
        return ''
