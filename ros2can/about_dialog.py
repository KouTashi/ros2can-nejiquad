"""バージョンとリンクを表示する About ダイアログ。"""

from __future__ import annotations

from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import QDialog, QVBoxLayout, QLabel, QDialogButtonBox

from .app_info import package_version, repo_url

UPSTREAM_URL = "https://github.com/RRST-NHK-Project/ros2can"


class AboutDialog(QDialog):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setWindowTitle("NejiQuad コントローラについて")
        layout = QVBoxLayout(self)

        title = QLabel(f"<b>NejiQuad コントローラ</b>(ros2can-nejiquad v{package_version()})")
        title.setAlignment(Qt.AlignCenter)
        layout.addWidget(title)

        base = QLabel(f'<a href="{UPSTREAM_URL}">RRST-NHK-Project/ros2can</a> をもとに作っています(MIT)')
        base.setOpenExternalLinks(True)
        base.setAlignment(Qt.AlignCenter)
        base.setStyleSheet("color: #5f6368;")
        layout.addWidget(base)

        url = repo_url()
        if url:
            link = QLabel(f'<a href="{url}">{url}</a>')
            link.setOpenExternalLinks(True)
            link.setAlignment(Qt.AlignCenter)
            layout.addWidget(link)

        buttons = QDialogButtonBox(QDialogButtonBox.Ok)
        buttons.accepted.connect(self.accept)
        layout.addWidget(buttons)
