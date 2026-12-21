"""Application entry point."""
import sys

from PySide6.QtCore import QCoreApplication, Qt
from PySide6.QtWidgets import QApplication

# ui -> map_widget meng-import QtWebEngine; ini WAJIB terjadi sebelum QApplication dibuat.
from ui import MainWindow


def main() -> int:
    QCoreApplication.setAttribute(Qt.ApplicationAttribute.AA_ShareOpenGLContexts)  # wajib untuk QtWebEngine (peta)
    app = QApplication(sys.argv)
    app.setApplicationName("Buoy Detection System")
    app.setOrganizationName("Local ASV Project")
    window = MainWindow()
    window.show()
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
