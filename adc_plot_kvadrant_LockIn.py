import serial
import serial.tools.list_ports
import pyqtgraph as pg
from pyqtgraph.Qt import QtWidgets, QtCore
import sys, csv, time
import numpy as np
from scipy.stats import norm

class SerialPlotter(QtWidgets.QWidget):
    def __init__(self):
        super().__init__()

        self.setWindowTitle("STM32 Multi-Channel Serial Monitor")
        self.resize(1000, 800)
        main_layout = QtWidgets.QVBoxLayout(self)

        # --- Top Control Panel ---
        control_layout = QtWidgets.QHBoxLayout()

        # Port selection
        control_layout.addWidget(QtWidgets.QLabel("Port:"))
        self.port_combo = QtWidgets.QComboBox()
        self.refresh_ports()
        control_layout.addWidget(self.port_combo)

        self.refresh_btn = QtWidgets.QPushButton("Osveži")
        self.refresh_btn.clicked.connect(self.refresh_ports)
        control_layout.addWidget(self.refresh_btn)

        # Baud rate
        control_layout.addWidget(QtWidgets.QLabel("Baud:"))
        self.baud_combo = QtWidgets.QComboBox()
        self.baud_combo.addItems(["9600", "115200", "230400", "460800", "921600"])
        self.baud_combo.setCurrentText("115200")
        control_layout.addWidget(self.baud_combo)

        self.baud_edit = QtWidgets.QLineEdit()
        self.baud_edit.setPlaceholderText("Prilagođeni baud")
        self.baud_edit.setFixedWidth(80)
        control_layout.addWidget(self.baud_edit)

        # CSV filename
        control_layout.addWidget(QtWidgets.QLabel("CSV:"))
        self.file_edit = QtWidgets.QLineEdit("mcu_log.csv")
        self.file_edit.setFixedWidth(100)
        control_layout.addWidget(self.file_edit)

        main_layout.addLayout(control_layout)

        # --- Secondary Control Panel ---
        control_layout2 = QtWidgets.QHBoxLayout()

        control_layout2.addWidget(QtWidgets.QLabel("Širina prikaza (odabirci):"))
        self.plot_width_edit = QtWidgets.QLineEdit("500")
        self.plot_width_edit.setFixedWidth(60)
        control_layout2.addWidget(self.plot_width_edit)

        control_layout2.addWidget(QtWidgets.QLabel("Prozor prosjeka:"))
        self.avg_window_edit = QtWidgets.QLineEdit("100")
        self.avg_window_edit.setFixedWidth(60)
        control_layout2.addWidget(self.avg_window_edit)

        self.autoscale_check = QtWidgets.QCheckBox("Auto-skaliranje Y-ose")
        self.autoscale_check.setChecked(True)
        control_layout2.addWidget(self.autoscale_check)

        main_layout.addLayout(control_layout2)

        # --- Action Buttons ---
        btn_layout = QtWidgets.QHBoxLayout()
        self.connect_btn = QtWidgets.QPushButton("Konektuj se")
        self.connect_btn.clicked.connect(self.start_serial)
        btn_layout.addWidget(self.connect_btn)

        self.stop_btn = QtWidgets.QPushButton("Zaustavi")
        self.stop_btn.clicked.connect(self.stop_serial)
        self.stop_btn.setEnabled(False)
        btn_layout.addWidget(self.stop_btn)

        self.pause_btn = QtWidgets.QPushButton("Pauza")
        self.pause_btn.clicked.connect(self.toggle_pause)
        self.pause_btn.setEnabled(False)
        btn_layout.addWidget(self.pause_btn)

        self.hist_btn = QtWidgets.QPushButton("Prikaži Histogram (Gaus fit)")
        self.hist_btn.clicked.connect(self.show_histogram)
        self.hist_btn.setEnabled(False)
        btn_layout.addWidget(self.hist_btn)

        self.fft_btn = QtWidgets.QPushButton("Prikaži FFT")
        self.fft_btn.clicked.connect(self.show_fft)
        self.fft_btn.setEnabled(False)
        btn_layout.addWidget(self.fft_btn)

        main_layout.addLayout(btn_layout)

        # --- Histogram & FFT window size controls ---
        hist_fft_layout = QtWidgets.QHBoxLayout()
        
        hist_fft_layout.addWidget(QtWidgets.QLabel("Histogram odabirci:"))
        self.hist_window_edit = QtWidgets.QLineEdit("1000")
        self.hist_window_edit.setFixedWidth(70)
        hist_fft_layout.addWidget(self.hist_window_edit)

        hist_fft_layout.addWidget(QtWidgets.QLabel("Signal za Histogram/FFT:"))
        self.signal_combo = QtWidgets.QComboBox()
        self.signal_combo.addItems(["lpf_res", "theta_deg", "lpf_ch0_val", "lpf_ch1_val"])
        hist_fft_layout.addWidget(self.signal_combo)

        hist_fft_layout.addWidget(QtWidgets.QLabel("FFT odabirci:"))
        self.fft_window_edit = QtWidgets.QLineEdit("2048")
        self.fft_window_edit.setFixedWidth(70)
        hist_fft_layout.addWidget(self.fft_window_edit)

        main_layout.addLayout(hist_fft_layout)

        # --- LED Commands ---
        led_layout = QtWidgets.QHBoxLayout()
        self.led1_radio = QtWidgets.QRadioButton("LED 1 ON")
        self.led2_radio = QtWidgets.QRadioButton("LED 2 ON")
        self.led1_radio.toggled.connect(lambda checked: self.send_command("LED_ON1") if checked else None)
        self.led2_radio.toggled.connect(lambda checked: self.send_command("LED_ON2") if checked else None)
        led_layout.addWidget(self.led1_radio)
        led_layout.addWidget(self.led2_radio)
        main_layout.addLayout(led_layout)

        # --- 2x2 Grid Plotting Layout ---
        grid_layout = QtWidgets.QGridLayout()

        # Top-Left: lpf_res
        self.plot_res = pg.PlotWidget(title="LPF Res (Magnitude)")
        self.curve_res = self.plot_res.plot(pen='y')
        self.plot_res.showGrid(x=True, y=True)
        grid_layout.addWidget(self.plot_res, 0, 0)

        # Top-Right: theta_deg
        self.plot_theta = pg.PlotWidget(title="Theta (Degrees)")
        self.curve_theta = self.plot_theta.plot(pen='m')
        self.plot_theta.showGrid(x=True, y=True)
        grid_layout.addWidget(self.plot_theta, 0, 1)

        # Bottom-Left: lpf_ch0_val
        self.plot_ch0 = pg.PlotWidget(title="LPF CH0 Value")
        self.curve_ch0 = self.plot_ch0.plot(pen='c')
        self.plot_ch0.showGrid(x=True, y=True)
        grid_layout.addWidget(self.plot_ch0, 1, 0)

        # Bottom-Right: lpf_ch1_val
        self.plot_ch1 = pg.PlotWidget(title="LPF CH1 Value")
        self.curve_ch1 = self.plot_ch1.plot(pen='g')
        self.plot_ch1.showGrid(x=True, y=True)
        grid_layout.addWidget(self.plot_ch1, 1, 1)

        main_layout.addLayout(grid_layout)

        # --- Status and Display Labels ---
        self.status = QtWidgets.QLabel("Status: Odspojen")
        main_layout.addWidget(self.status)

        val_layout = QtWidgets.QHBoxLayout()
        self.lbl_res = QtWidgets.QLabel("lpf_res: N/A")
        self.lbl_theta = QtWidgets.QLabel("theta_deg: N/A")
        self.lbl_ch0 = QtWidgets.QLabel("ch0: N/A")
        self.lbl_ch1 = QtWidgets.QLabel("ch1: N/A")
        val_layout.addWidget(self.lbl_res)
        val_layout.addWidget(self.lbl_theta)
        val_layout.addWidget(self.lbl_ch0)
        val_layout.addWidget(self.lbl_ch1)
        main_layout.addLayout(val_layout)

        # --- Buffers ---
        self.buf_res = []
        self.buf_theta = []
        self.buf_ch0 = []
        self.buf_ch1 = []

        self.ser = None
        self.timer = QtCore.QTimer()
        self.timer.timeout.connect(self.update_plot)

        self.csv_file = None
        self.csv_writer = None
        self.paused = False

    def send_command(self, cmd):
        if self.ser and self.ser.is_open:
            try:
                self.ser.write((cmd + "\n").encode("utf-8"))
                self.status.setText(f"Poslata komanda: {cmd}")
            except Exception as e:
                QtWidgets.QMessageBox.critical(self, "Greška pri slanju", f"Nije moguće poslati komandu:\n{e}")
        else:
            QtWidgets.QMessageBox.warning(self, "Upozorenje", "Serijski port nije povezan.")

    def refresh_ports(self):
        self.port_combo.clear()
        ports = serial.tools.list_ports.comports()
        if not ports:
            self.port_combo.addItem("Nema dostupnih portova")
        else:
            for p in ports:
                self.port_combo.addItem(p.device)

    def start_serial(self):
        port = self.port_combo.currentText()
        if port == "Nema dostupnih portova":
            QtWidgets.QMessageBox.warning(self, "Upozorenje", "Nema dostupnih serijskih portova.")
            return

        baud_text = self.baud_edit.text().strip()
        if baud_text:
            try:
                baud = int(baud_text)
            except ValueError:
                QtWidgets.QMessageBox.warning(self, "Upozorenje", "Neispravan baud rate.")
                return
        else:
            baud = int(self.baud_combo.currentText())

        filename = self.file_edit.text().strip() or "mcu_log.csv"

        try:
            self.ser = serial.Serial(port, baud, timeout=1)
            self.csv_file = open(filename, mode="w", newline="")
            self.csv_writer = csv.writer(self.csv_file)
            self.csv_writer.writerow(["Timestamp", "lpf_res", "theta_deg", "lpf_ch0_val", "lpf_ch1_val"])

            self.timer.start(20)
            self.connect_btn.setEnabled(False)
            self.stop_btn.setEnabled(True)
            self.pause_btn.setEnabled(True)
            self.hist_btn.setEnabled(True)
            self.fft_btn.setEnabled(True)
            self.status.setText(f"Povezan na {port} @ {baud}")

        except Exception as e:
            QtWidgets.QMessageBox.critical(self, "Greška pri konekciji", f"Nije moguće otvoriti port {port}:\n{e}")
            self.status.setText("Konekcija neuspešna")

    def update_plot(self):
        if self.paused:
            return

        if self.ser and self.ser.is_open and self.ser.in_waiting > 0:
            while self.ser.in_waiting > 0:
                try:
                    line = self.ser.readline().decode("utf-8", errors="ignore").strip()
                    if not line:
                        continue
                    parts = line.split(',')
                    if len(parts) == 4:
                        res_val = float(parts[0])
                        theta_val = float(parts[1])
                        ch0_val = float(parts[2])
                        ch1_val = float(parts[3])

                        self.buf_res.append(res_val)
                        self.buf_theta.append(theta_val)
                        self.buf_ch0.append(ch0_val)
                        self.buf_ch1.append(ch1_val)

                        timestamp = time.time()
                        if self.csv_writer:
                            self.csv_writer.writerow([timestamp, res_val, theta_val, ch0_val, ch1_val])
                            self.csv_file.flush()

                        self.lbl_res.setText(f"lpf_res: {res_val:.4f}")
                        self.lbl_theta.setText(f"theta_deg: {theta_val:.2f}°")
                        self.lbl_ch0.setText(f"ch0: {ch0_val:.4f}")
                        self.lbl_ch1.setText(f"ch1: {ch1_val:.4f}")
                except Exception:
                    continue

        # Ažuriranje prikaza na graficima
        try:
            width = int(self.plot_width_edit.text())
        except ValueError:
            width = 500

        plots = [
            (self.plot_res, self.curve_res, self.buf_res),
            (self.plot_theta, self.curve_theta, self.buf_theta),
            (self.plot_ch0, self.curve_ch0, self.buf_ch0),
            (self.plot_ch1, self.curve_ch1, self.buf_ch1)
        ]

        for plot_widget, curve, buf in plots:
            if buf:
                curve.setData(buf[-width:])
                if self.autoscale_check.isChecked():
                    plot_widget.enableAutoRange(axis='y')
                else:
                    plot_widget.disableAutoRange(axis='y')

    def get_selected_signal_data(self, N):
        sig_name = self.signal_combo.currentText()
        buf_map = {
            "lpf_res": self.buf_res,
            "theta_deg": self.buf_theta,
            "lpf_ch0_val": self.buf_ch0,
            "lpf_ch1_val": self.buf_ch1
        }
        buf = buf_map.get(sig_name, self.buf_res)
        if len(buf) < 10:
            return None, sig_name
        
        N_actual = min(len(buf), N)
        return np.array(buf[-N_actual:]), sig_name

    def show_histogram(self):
        try:
            N = int(self.hist_window_edit.text())
        except ValueError:
            N = 1000

        data, sig_name = self.get_selected_signal_data(N)
        if data is None:
            QtWidgets.QMessageBox.warning(self, "Upozorenje", "Nedovoljno podataka za histogram.")
            return

        hist, bins = np.histogram(data, bins=30, density=True)
        bin_centers = 0.5 * (bins[1:] + bins[:-1])

        mu, std = norm.fit(data)
        pdf = norm.pdf(bin_centers, mu, std)

        hist_dialog = QtWidgets.QDialog(self)
        hist_dialog.setWindowTitle(f"Histogram i Gausov Fit - {sig_name} (zadnjih {len(data)} odabiraka)")
        vbox = QtWidgets.QVBoxLayout(hist_dialog)

        plot_widget = pg.PlotWidget()
        vbox.addWidget(plot_widget)

        bar = pg.BarGraphItem(x=bin_centers, height=hist, width=(bins[1]-bins[0]), brush=(150, 150, 255, 150))
        plot_widget.addItem(bar)

        plot_widget.plot(bin_centers, pdf, pen=pg.mkPen('r', width=2), name="Gaussian Fit")
        plot_widget.showGrid(x=True, y=True)

        stats_text = (
            f"Signal: {sig_name}\n"
            f"Broj odabiraka (N) = {len(data)}\n"
            f"Srednja vrednost (Mean / µ) = {mu:.6f}\n"
            f"Standardna devijacija (Std / σ) = {std:.6f}\n"
            f"Min = {data.min():.6f}, Max = {data.max():.6f}"
        )
        stats_label = QtWidgets.QLabel(stats_text)
        stats_label.setStyleSheet("font-size: 12px; font-weight: bold;")
        vbox.addWidget(stats_label)

        hist_dialog.resize(650, 450)
        hist_dialog.exec_()

    def show_fft(self):
        try:
            N = int(self.fft_window_edit.text())
        except ValueError:
            N = 2048

        data, sig_name = self.get_selected_signal_data(N)
        if data is None:
            QtWidgets.QMessageBox.warning(self, "Upozorenje", "Nedovoljno podataka za FFT.")
            return

        data_no_dc = data - np.mean(data)

        fft_vals = np.fft.rfft(data_no_dc)
        sample_interval = 0.02
        fft_freqs = np.fft.rfftfreq(len(data), d=sample_interval)
        magnitude = np.abs(fft_vals)

        fft_dialog = QtWidgets.QDialog(self)
        fft_dialog.setWindowTitle(f"FFT Spektar - {sig_name} (zadnjih {len(data)} odabiraka)")
        vbox = QtWidgets.QVBoxLayout(fft_dialog)

        plot_widget = pg.PlotWidget()
        vbox.addWidget(plot_widget)

        plot_widget.plot(fft_freqs, magnitude, pen='g')
        plot_widget.setLabel('bottom', 'Frekvencija (Hz)')
        plot_widget.setLabel('left', 'Magnituda')
        plot_widget.showGrid(x=True, y=True)

        peak_indices = np.argsort(magnitude)[-5:][::-1]
        peaks = [(fft_freqs[i], magnitude[i]) for i in peak_indices]
        stats_text = "Top FFT Pikovi:\n" + "\n".join([f"{f:.2f} Hz : {m:.4f}" for f, m in peaks])
        stats_label = QtWidgets.QLabel(stats_text)
        vbox.addWidget(stats_label)

        fft_dialog.resize(600, 400)
        fft_dialog.show()

    def toggle_pause(self):
        self.paused = not self.paused
        if self.paused:
            self.pause_btn.setText("Nastavi")
            self.status.setText("Pauzirano")
        else:
            self.pause_btn.setText("Pauza")
            self.status.setText("Povezan")

    def stop_serial(self):
        if self.timer.isActive():
            self.timer.stop()
        if self.ser:
            self.ser.close()
            self.ser = None
        if self.csv_file:
            self.csv_file.close()
            self.csv_file = None
        self.connect_btn.setEnabled(True)
        self.stop_btn.setEnabled(False)
        self.pause_btn.setEnabled(False)
        self.pause_btn.setText("Pauza")
        self.hist_btn.setEnabled(False)
        self.fft_btn.setEnabled(False)
        self.status.setText("Status: Odspojen")
        self.lbl_res.setText("lpf_res: N/A")
        self.lbl_theta.setText("theta_deg: N/A")
        self.lbl_ch0.setText("ch0: N/A")
        self.lbl_ch1.setText("ch1: N/A")
        self.paused = False

    def closeEvent(self, event):
        self.stop_serial()
        event.accept()

if __name__ == "__main__":
    app = QtWidgets.QApplication(sys.argv)
    win = SerialPlotter()
    win.show()
    sys.exit(app.exec_())