"""Giao diện PySide6 cho LoadCode.py."""

import codecs
import sys
from pathlib import Path

if sys.platform == "win32":
    import winsound

from PySide6.QtCore import QProcess, QRegularExpression, Qt, QTimer
from PySide6.QtGui import QRegularExpressionValidator
from PySide6.QtSerialPort import QSerialPort, QSerialPortInfo
from PySide6.QtWidgets import (
    QComboBox, QGroupBox,
    QApplication, QCheckBox, QFileDialog, QGridLayout, QLabel, QLineEdit,
    QMessageBox, QPlainTextEdit, QProgressBar, QPushButton, QVBoxLayout, QWidget,
)

import LoadCode


def run_worker(cli, firmware, erase, rdp):
    try:
        LoadCode.program_once(Path(cli), Path(firmware), erase == "1", rdp == "1")
    except (LoadCode.ProgrammerError, OSError) as exc:
        print(f"Lỗi: {exc}")
        return 1
    return 0


def build_id_frame(device_id: int) -> bytes:
    payload = b"\xAC\xCA" + device_id.to_bytes(2, "big")
    # Cùng checksum với Send_Set_ID() trong SetID_Device/Core/Src/main.c.
    return payload + bytes([sum(payload) & 0xFF])


class SerialPanel(QGroupBox):
    def __init__(self):
        super().__init__("Cài ID Master / Slave qua UART • 8N1")
        self.serial = QSerialPort(self)
        self.port = QComboBox()
        self.port.setPlaceholderText("Chọn cổng COM")
        self.port_list = None
        self.manual_port = None
        self.port.activated.connect(self.remember_port)
        self.refresh = QPushButton("Quét lại")
        self.baud = QComboBox()
        self.baud.addItems(["1200", "2400", "4800", "9600", "19200", "38400",
                            "57600", "115200", "230400", "460800", "921600"])
        self.baud.setCurrentText("9600")
        self.toggle = QPushButton()
        self.status = QLabel()
        self.input = QLineEdit()
        self.input.setPlaceholderText("Nhập ID thập phân từ 0 đến 65535")
        self.input.setValidator(QRegularExpressionValidator(QRegularExpression("[0-9]{1,5}"), self))
        self.send = QPushButton("SetID")
        self.send.setMinimumSize(120, 36)
        self.send.setStyleSheet("""
            QPushButton { background: #7226B8; color: white; font-weight: bold;
                          border: none; border-radius: 6px; }
            QPushButton:hover { background: #8438CC; }
            QPushButton:pressed { background: #511886; }
            QPushButton:disabled { background: #D9C5EF; color: #533574; }
        """)
        grid = QGridLayout(self)
        for i, widget in enumerate((self.port, self.refresh, QLabel("Baud"),
                                    self.baud, self.toggle)):
            grid.addWidget(widget, 0, i)
        grid.setColumnStretch(0, 1)
        grid.addWidget(self.input, 1, 0, 1, 4)
        grid.addWidget(self.send, 1, 4)
        grid.addWidget(self.status, 2, 0, 1, 5)
        self.refresh.clicked.connect(self.scan)
        self.toggle.clicked.connect(self.toggle_port)
        self.send_delay = QTimer(self)
        self.send_delay.setSingleShot(True)
        self.send_delay.setTimerType(Qt.PreciseTimer)
        self.send_delay.timeout.connect(self.update_send_button)
        self.send.clicked.connect(self.transmit)
        self.input.returnPressed.connect(self.transmit)
        self.serial.errorOccurred.connect(self.handle_error)
        self.scan()
        self.scan_timer = QTimer(self)
        self.scan_timer.timeout.connect(self.scan)
        self.scan_timer.start(2000)

    def remember_port(self, index):
        self.manual_port = self.port.itemData(index)
        self.toggle.setEnabled(index >= 0)

    def scan(self):
        if self.serial.isOpen() or self.port.view().isVisible():
            return
        ports = []
        for info in QSerialPortInfo.availablePorts():
            description = info.description().strip()
            name = description.upper()
            if "CP2102" in name:
                priority = 0
            elif "CP210X" in name or (info.vendorIdentifier(), info.productIdentifier()) == (0x10C4, 0xEA60):
                priority = 1
                description = "Silicon Labs CP210x (USB–UART)"
            else:
                priority = 2
            ports.append((priority, info.portName(), description))
        ports.sort()
        if ports == self.port_list:
            return
        self.port_list = ports
        self.port.clear()
        for _, port, description in ports:
            self.port.addItem(f"{port} — {description}" if description else port, port)
        found = bool(ports and ports[0][0] < 2)
        index = self.port.findData(self.manual_port) if self.manual_port else -1
        if index < 0:
            self.manual_port = None
            index = 0 if found else -1
        self.port.setCurrentIndex(index)
        self.update_state("Chưa kết nối" if found else "Chưa tìm thấy CP2102/CP210x. Kiểm tra USB hoặc chọn cổng khác.")

    def update_state(self, message):
        opened = self.serial.isOpen()
        for control in (self.port, self.refresh, self.baud):
            control.setEnabled(not opened)
        self.toggle.setEnabled(opened or self.port.currentIndex() >= 0)
        self.toggle.setText("Đóng cổng" if opened else "Mở cổng")
        self.update_send_button()
        self.status.setText(message)

    def update_send_button(self):
        self.send.setEnabled(self.serial.isOpen() and not self.send_delay.isActive())

    def toggle_port(self):
        if self.serial.isOpen():
            self.serial.close()
            self.update_state("Đã đóng cổng")
            return
        self.serial.setPortName(self.port.currentData())
        if not self.serial.setBaudRate(int(self.baud.currentText())) or not self.serial.open(QSerialPort.WriteOnly):
            self.update_state(f"Không mở được cổng — {self.serial.errorString()}")
            return
        self.update_state(f"Đã kết nối {self.port.currentText()} • {self.baud.currentText()} baud")

    def handle_error(self, error):
        if error == QSerialPort.NoError:
            return
        reason = self.serial.errorString()
        if error == QSerialPort.ResourceError and self.serial.isOpen():
            self.serial.close()
        self.update_state(f"Lỗi Serial — {reason}")

    def transmit(self):
        if self.send_delay.isActive():
            return
        if not self.serial.isOpen():
            self.status.setText("Mở cổng COM trước khi gửi ID.")
            return
        if not self.input.hasAcceptableInput() or int(self.input.text()) > 65535:
            self.status.setText("ID phải là số nguyên từ 0 đến 65535.")
            self.input.setFocus()
            return
        device_id = int(self.input.text())
        frame = build_id_frame(device_id)
        if self.serial.write(frame) == len(frame):
            self.send_delay.start(1000)
            self.update_send_button()
            self.status.setText(
                f"{self.serial.portName()} • Đã đưa ID {device_id} vào bộ đệm gửi • "
                f"{frame.hex(' ').upper()}"
            )
            self.input.selectAll()
        else:
            self.status.setText(f"Lỗi gửi ID — {self.serial.errorString()}")


class ProgrammerWindow(QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("HT-LPI01 • Nạp firmware STM32")
        self.resize(860, 680)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(20, 20, 20, 20)
        layout.setSpacing(10)
        layout.addWidget(QLabel("<h2>Nạp firmware STM32 qua SWD</h2>"))
        self.boards = QWidget()
        grid = QGridLayout(self.boards)
        grid.setContentsMargins(0, 0, 0, 0)
        grid.setColumnStretch(1, 1)
        self.paths = {}
        self.active_board = None
        for row, board in enumerate(("Master", "Slave")):
            path = QLineEdit()
            path.setPlaceholderText(f"Đường dẫn tệp .hex của {board}")
            self.paths[board] = path
            browse = QPushButton("Chọn tệp…")
            browse.clicked.connect(lambda checked=False, b=board: self.choose_file(b))
            start = QPushButton(f"Nạp {board}")
            start.setMinimumSize(120, 36)
            if board == "Master":
                background, foreground, pressed = "#C62828", "#FFFFFF", "#961B1B"
            else:
                background, foreground, pressed = "#E5AE00", "#201800", "#CA9800"
            start.setStyleSheet(f"""
                QPushButton {{
                    background-color: {background};
                    color: {foreground};
                    font-weight: bold;
                    border: 2px solid transparent;
                    border-radius: 6px;
                }}
                QPushButton:focus {{ border-color: {foreground}; }}
                QPushButton:pressed {{ background-color: {pressed}; }}
                QPushButton:disabled {{ background-color: #D1D5DB; color: #475569; }}
            """)
            start.clicked.connect(lambda checked=False, b=board: self.program(b))
            grid.addWidget(QLabel(f"<b>{board}</b>"), row, 0)
            grid.addWidget(path, row, 1)
            grid.addWidget(browse, row, 2)
            grid.addWidget(start, row, 3)
        layout.addWidget(self.boards)
        layout.addWidget(QLabel("<b>Tùy chọn chung cho cả hai mạch</b>"))
        self.erase = QCheckBox("Xóa toàn bộ flash trước khi nạp")
        self.rdp = QCheckBox("Bật RDP level 1 sau khi nạp và kiểm tra firmware")
        self.rdp.setChecked(True)
        layout.addWidget(self.erase)
        layout.addWidget(self.rdp)
        warning = QLabel(
            "Nếu chip đang bật RDP level 1, chương trình sẽ tự hạ về level 0. "
            "Thao tác này xóa toàn bộ flash ngay cả khi bỏ chọn xóa flash."
        )
        warning.setWordWrap(True)
        warning.setStyleSheet("background: #fff2cc; color: #704500; padding: 9px")
        layout.addWidget(warning)
        self.status = QLabel("Kết nối đúng mạch với ST-LINK trước khi nhấn nút nạp tương ứng.")
        self.status.setWordWrap(True)
        self.status.setTextFormat(Qt.PlainText)
        layout.addWidget(self.status)
        self.progress = QProgressBar()
        self.progress.setRange(0, 0)
        self.progress.hide()
        layout.addWidget(self.progress)
        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(5000)
        self.log.setStyleSheet("background: #142235; color: #e1edf7; padding: 6px")
        self.terminal = SerialPanel()
        layout.addWidget(self.log, 1)
        layout.addWidget(self.terminal)
        self.process = QProcess(self)
        self.process.setProcessChannelMode(QProcess.MergedChannels)
        self.process.readyReadStandardOutput.connect(self.read_output)
        self.process.finished.connect(self.finished)
        self.process.errorOccurred.connect(self.process_error)
        self.check_cli()

    def check_cli(self):
        try:
            cli = LoadCode.read_cli_path()
        except (LoadCode.ProgrammerError, OSError, ValueError, RuntimeError) as exc:
            self.status.setText(f"Kiểm tra PathProgrammerCLI.txt — {exc}")
            return None
        self.log.appendPlainText(f"STM32 CLI: {cli}")
        return cli

    def choose_file(self, board):
        name, _ = QFileDialog.getOpenFileName(
            self, f"Chọn firmware {board}", str(LoadCode.BASE_DIR), "Firmware (*.hex *.HEX)"
        )
        if name:
            self.paths[board].setText(name)

    def set_busy(self, busy):
        for widget in (self.boards, self.erase, self.rdp):
            widget.setEnabled(not busy)
        self.progress.setVisible(busy)

    def program(self, board):
        if self.process.state() != QProcess.NotRunning:
            return
        try:
            entered = self.paths[board].text().strip().strip('"')
            firmware = Path(entered).expanduser().absolute()
            if firmware.suffix.lower() != ".hex" or not firmware.is_file():
                raise ValueError("Vui lòng chọn một tệp .hex có trên máy.")
        except (OSError, RuntimeError, ValueError) as exc:
            self.notify_result(board, False, str(exc))
            return
        cli = self.check_cli()
        if cli is None:
            self.notify_result(board, False, self.status.text())
            return
        self.active_board = board
        self.set_busy(True)
        self.status.setText(f"Đang nạp {board} — {firmware.name}. Giữ kết nối với thiết bị.")
        self.log.appendPlainText(f"\n──── {board} | {firmware.name} ────")
        self.decoder = codecs.getincrementaldecoder("utf-8")("replace")
        # Chạy riêng để giữ nguyên nhật ký và thời gian chờ của LoadCode.
        self.process.start(sys.executable, [
            "-X", "utf8", "-u", str(Path(__file__).resolve()), "--worker",
            str(cli), str(firmware), str(int(self.erase.isChecked())),
            str(int(self.rdp.isChecked())),
        ])

    def read_output(self, final=False):
        data = bytes(self.process.readAllStandardOutput())
        output = self.decoder.decode(data, final=final)
        if output:
            cursor = self.log.textCursor()
            cursor.movePosition(cursor.MoveOperation.End)
            cursor.insertText(output)
            self.log.setTextCursor(cursor)

    def process_error(self, error):
        if error == QProcess.FailedToStart:
            self.set_busy(False)
            self.notify_result(self.active_board, False, self.process.errorString())

    def finished(self, code, exit_status):
        self.read_output(final=True)
        self.set_busy(False)
        success = code == 0 and exit_status == QProcess.NormalExit
        detail = "" if success else "Xem nhật ký và kiểm tra kết nối trước khi thử lại."
        self.notify_result(self.active_board, success, detail)

    def notify_result(self, board, success, detail):
        result = "thành công" if success else "thất bại"
        title = f"Nạp {board} {result}"
        message = f"{title}. {detail}".strip()
        self.status.setText(message)
        self.log.appendPlainText(message)
        dialog = QMessageBox(self)
        dialog.setWindowTitle(title)
        dialog.setTextFormat(Qt.PlainText)
        dialog.setText(title)
        dialog.setInformativeText(detail)
        dialog.setIcon(QMessageBox.Information if success else QMessageBox.Critical)
        dialog.setStandardButtons(QMessageBox.Ok)
        if sys.platform == "win32":
            try:
                winsound.MessageBeep(winsound.MB_ICONASTERISK if success else winsound.MB_ICONHAND)
            except RuntimeError:
                QApplication.beep()
        else:
            QApplication.beep()
        dialog.exec()

    def closeEvent(self, event):
        if self.process.state() != QProcess.NotRunning:
            self.status.setText("Vui lòng chờ quá trình nạp kết thúc trước khi đóng.")
            event.ignore()
        else:
            if self.terminal.serial.isOpen():
                self.terminal.serial.close()
            event.accept()


if __name__ == "__main__":
    if sys.argv[1:2] == ["--worker"]:
        raise SystemExit(run_worker(*sys.argv[2:]))
    app = QApplication(sys.argv)
    window = ProgrammerWindow()
    window.show()
    raise SystemExit(app.exec())
