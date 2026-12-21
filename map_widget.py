"""Panel peta Leaflet di dalam GUI (QtWebEngine).

Posisi kapal datang dari GPS Pixhawk (mavlink.py -> ui.py -> MapWidget),
lalu digambar oleh map/map.html: ikon kapal mengikuti heading + garis jejak.
Gambar latar (satelit Esri / OpenStreetMap) dimuat Leaflet dari internet.
Tanpa internet latar menjadi gelap, tetapi kapal dan jejaknya tetap tampil.

PENTING: modul ini harus di-import SEBELUM QApplication dibuat (lihat main.py).
"""
from __future__ import annotations  # aktifkan penulisan tipe data gaya baru di Python lama

import functools  # functools.partial untuk mengisi parameter folder ke handler server
import json  # json untuk mengirim teks dengan aman ke JavaScript
import math  # math untuk cek NaN pada heading
import threading  # threading untuk menjalankan server peta di latar belakang
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer  # server web bawaan Python (menyajikan file map/)

from PySide6.QtCore import QUrl, QUrlQuery, Qt  # QUrl = alamat web; QUrlQuery = parameter ?a=b; Qt = konstanta
from PySide6.QtWidgets import QLabel, QVBoxLayout, QWidget  # komponen GUI: label, layout vertikal, widget dasar

from config import (  # ambil pengaturan peta dari config.py
    MAP_CACHE_DIR,  # folder cache gambar peta
    MAP_DEFAULT_CENTER,  # titik tengah awal peta
    MAP_DEFAULT_LAYER,  # lapisan awal (satelit/jalan)
    MAP_DEFAULT_ZOOM,  # zoom awal
    MAP_FIX_ZOOM,  # zoom saat GPS pertama kali fix
    MAP_HTML,  # lokasi file map.html
    MAP_TRACK_MAX_POINTS,  # jumlah maksimal titik jejak
    MAP_TRACK_MIN_STEP_M,  # jarak minimal antar titik jejak (meter)
    MAP_USER_AGENT,  # User-Agent untuk server peta
)  # tutup import

try:  # coba import QtWebEngine (browser di dalam Qt)
    from PySide6.QtWebEngineCore import QWebEnginePage, QWebEngineProfile  # halaman web dan profil browser
    from PySide6.QtWebEngineWidgets import QWebEngineView  # widget penampil halaman web

    WEBENGINE_ERROR = ""  # tidak ada error import
except Exception as exc:  # PySide6 tanpa modul WebEngine
    QWebEngineView = None  # tanda bahwa peta tidak bisa dipakai
    WEBENGINE_ERROR = str(exc)  # simpan pesan error untuk ditampilkan

_SERVER = None  # server peta (dibuat sekali saja)


class _QuietHandler(SimpleHTTPRequestHandler):  # handler server yang tidak mencetak log ke terminal
    def log_message(self, *_args) -> None:  # jangan penuhi terminal
        pass  # tidak melakukan apa-apa (log dimatikan)


def _map_server_port() -> int:  # buat server peta lokal dan kembalikan nomor port-nya
    """Server web kecil (hanya 127.0.0.1) yang menyajikan folder map/.

    Halaman dibuka lewat http://127.0.0.1:<port>/map.html, bukan file://, supaya
    Leaflet berjalan seperti di browser biasa (file:// punya banyak batasan di QtWebEngine).
    """
    global _SERVER  # pakai variabel global _SERVER
    if _SERVER is None:  # server belum dibuat?
        handler = functools.partial(_QuietHandler, directory=str(MAP_HTML.parent))  # handler yang menyajikan file dari folder map/
        _SERVER = ThreadingHTTPServer(("127.0.0.1", 0), handler)  # server hanya di 127.0.0.1 (komputer ini saja), port 0 = dipilih otomatis
        _SERVER.daemon_threads = True  # thread permintaan ikut mati saat program keluar
        threading.Thread(target=_SERVER.serve_forever, name="MapServer", daemon=True).start()  # jalankan server di thread latar belakang
    return int(_SERVER.server_address[1])  # kembalikan nomor port yang dipakai server


def _make_profile(parent):  # buat profil browser untuk peta
    """Profil browser peta: cache di disk + User-Agent aplikasi."""
    MAP_CACHE_DIR.mkdir(parents=True, exist_ok=True)  # buat folder cache jika belum ada
    profile = QWebEngineProfile("buoy_map", parent)  # profil bernama "buoy_map" (bisa menyimpan cache ke disk)
    profile.setCachePath(str(MAP_CACHE_DIR))  # lokasi cache
    profile.setPersistentStoragePath(str(MAP_CACHE_DIR / "storage"))  # lokasi data browser lain
    profile.setHttpCacheType(QWebEngineProfile.HttpCacheType.DiskHttpCache)  # cache disimpan di disk (gambar peta tidak diunduh ulang)
    profile.setHttpCacheMaximumSize(300 * 1024 * 1024)  # batas cache 300 MB
    # Aturan server OpenStreetMap: aplikasi wajib mengirim User-Agent yang jelas.
    profile.setHttpUserAgent(MAP_USER_AGENT)  # kirim User-Agent aplikasi (aturan server OpenStreetMap)
    return profile  # kembalikan profil


class MapWidget(QWidget):  # widget peta yang ditaruh di GUI
    def __init__(self, parent=None) -> None:  # konstruktor
        super().__init__(parent)  # jalankan konstruktor QWidget
        layout = QVBoxLayout(self)  # layout vertikal untuk isi widget
        layout.setContentsMargins(0, 0, 0, 0)  # tanpa margin
        self._ready = False  # halaman peta belum siap
        self._last_js = ""  # perintah JavaScript terakhir (untuk mencegah kirim ulang yang sama)
        self.view = None  # belum ada penampil web
        if QWebEngineView is None:  # QtWebEngine tidak tersedia?
            label = QLabel(f"Peta tidak tersedia (QtWebEngine): {WEBENGINE_ERROR}\n"  # label pesan error
                           "Install ulang: pip install --force-reinstall PySide6")  # saran perbaikan
            label.setWordWrap(True)  # teks boleh pindah baris
            label.setAlignment(Qt.AlignmentFlag.AlignCenter)  # rata tengah
            label.setStyleSheet("color: #8ea8bf;")  # warna teks redup
            layout.addWidget(label)  # tampilkan label
            return  # berhenti di sini
        if not MAP_HTML.is_file():  # file map.html tidak ada?
            label = QLabel(f"File peta tidak ditemukan: {MAP_HTML}")  # label pesan error
            label.setAlignment(Qt.AlignmentFlag.AlignCenter)  # rata tengah
            layout.addWidget(label)  # tampilkan label
            return  # berhenti di sini

        # Urutan penting: view dibuat DULU, lalu profil. Qt menghapus anak sesuai urutan dibuat,
        # jadi halaman (anak view) terhapus sebelum profil.
        self.view = QWebEngineView(self)  # buat penampil web
        self._profile = _make_profile(self)  # buat profil browser (setelah view, agar urutan hapus benar)
        page = QWebEnginePage(self._profile, self.view)  # buat halaman web dengan profil tersebut
        page.setBackgroundColor(Qt.GlobalColor.black)  # latar hitam saat halaman belum tampil
        self.view.setPage(page)  # pasang halaman ke penampil
        self.view.setContextMenuPolicy(Qt.ContextMenuPolicy.NoContextMenu)  # matikan menu klik kanan
        self.view.loadFinished.connect(self._on_loaded)  # panggil _on_loaded saat halaman selesai dimuat
        layout.addWidget(self.view)  # tampilkan penampil web di widget

        try:  # coba jalankan server peta
            port = _map_server_port()  # ambil port server
        except OSError as exc:  # gagal membuat server?
            label = QLabel(f"Server peta lokal gagal dibuat: {exc}")  # label pesan error
            label.setAlignment(Qt.AlignmentFlag.AlignCenter)  # rata tengah
            layout.addWidget(label)  # tampilkan label
            return  # berhenti di sini
        url = QUrl(f"http://127.0.0.1:{port}/{MAP_HTML.name}")  # alamat halaman peta di server lokal
        query = QUrlQuery()  # siapkan parameter alamat
        for key, value in (("lat", MAP_DEFAULT_CENTER[0]), ("lon", MAP_DEFAULT_CENTER[1]), ("z", MAP_DEFAULT_ZOOM),  # daftar parameter: titik tengah dan zoom awal
                           ("fz", MAP_FIX_ZOOM), ("step", MAP_TRACK_MIN_STEP_M), ("max", MAP_TRACK_MAX_POINTS),  # zoom fix, jarak jejak, maksimal titik
                           ("layer", MAP_DEFAULT_LAYER)):  # lapisan awal
            query.addQueryItem(key, str(value))  # tambahkan setiap parameter ke alamat
        url.setQuery(query)  # pasang parameter ke alamat
        self.view.load(url)  # muat halaman peta

    @property  # property: dibaca seperti atribut
    def ready(self) -> bool:  # apakah peta sudah siap
        return self._ready  # kembalikan status siap

    def _on_loaded(self, ok: bool) -> None:  # dipanggil saat halaman selesai dimuat
        self._ready = bool(ok)  # siap jika berhasil dimuat
        self._last_js = ""  # reset perintah terakhir

    def _run(self, js: str) -> None:  # jalankan perintah JavaScript di halaman peta
        if self.view is None or not self._ready or js == self._last_js:  # belum siap atau perintah sama dengan sebelumnya?
            return  # tidak perlu dikirim
        self._last_js = js  # simpan perintah ini
        self.view.page().runJavaScript(js)  # kirim perintah ke JavaScript peta

    def update_boat(self, position: tuple[float, float] | None, heading: float | None, info_html: str) -> None:  # perbarui posisi kapal di peta (dipanggil GUI 4x/detik)
        """Panggil berkala (mis. 4x/detik) dari GUI."""
        if position is None:  # belum ada posisi GPS?
            self._run(f"window.noFix && window.noFix({json.dumps(info_html)})")  # panggil noFix di peta (ikon kapal jadi transparan + info)
            return  # selesai
        lat, lon = position  # ambil lintang dan bujur
        hdg = "null" if heading is None or math.isnan(heading) else f"{heading:.1f}"  # heading sebagai teks JS ("null" jika tidak ada)
        self._run(f"window.updateBoat && window.updateBoat({lat:.7f},{lon:.7f},{hdg},{json.dumps(info_html)})")  # panggil updateBoat di peta dengan posisi, heading, dan info

    def clear_track(self) -> None:  # hapus garis jejak kapal
        self._last_js = ""  # reset perintah terakhir
        self._run("window.clearTrack && window.clearTrack()")  # panggil clearTrack di peta

    def shutdown(self) -> None:  # dipanggil saat program ditutup
        """Hentikan pemuatan peta saat program ditutup (halaman ikut terhapus bersama view)."""
        if self.view is not None:  # ada penampil web?
            self.view.stop()  # hentikan pemuatan halaman
