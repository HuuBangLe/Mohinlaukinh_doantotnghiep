import os
import time
import csv
from collections import deque
from datetime import datetime
import numpy as np
import serial
import serial.tools.list_ports
from PIL import Image, ImageTk

import tkinter as tk
from tkinter import ttk, filedialog, messagebox

import matplotlib
matplotlib.use("TkAgg")
from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg


class WindowRobotDashboard:
    def __init__(self, root):
        self.root = root
        self.root.title("GIÁM SÁT & ĐIỀU KHIỂN ROBOT LAU KÍNH - ĐỒ ÁN TỐT NGHIỆP")
        self.root.geometry("1360x780")
        self.root.configure(bg="#0f172a")

        # Biến Serial & Ghi log
        self.ser = None
        self.is_connected = False
        self.is_recording = False
        self.recorded_rows = []
        self.record_t0 = 0.0

        # Bộ đệm đồ thị áp suất (150 mẫu ~ 7.5 giây)
        self.max_samples = 150
        self.t_hist = deque(np.linspace(-7.5, 0, self.max_samples), maxlen=self.max_samples)
        self.p_hist = deque([0.0] * self.max_samples, maxlen=self.max_samples)
        self.start_time = time.time()

        # Dữ liệu telemetry nhận từ tay cầm
        self.data = {
            "online": 0,
            "pressure": 0.0,
            "pitch": 0.0,
            "roll": 0.0,
            "clean_rpm": 0.0,
            "left_rpm": 0.0,
            "right_rpm": 0.0,
            "pump_pwm": 0,
            "vac_safe": 0,
            "edge_hit": 0,
            "pivot": 0,
            "joy_x": 0,
            "joy_y": 0,
        }

        # Nạp ảnh robot CAD từ thư mục hiện tại (đã căn chuẩn tâm khung vuông)
        self.robot_base_img = self._load_and_clean_robot_image("robot_top.png")
        self.tk_robot_img = None
        self.use_pitch_for_2d = tk.BooleanVar(value=False)  # False = xoay theo Roll (nhìn trực diện kính), True = Pitch

        self._build_ui()
        self._refresh_ports()
        self._update_loop()

    # =========================================================================
    # CHUẨN BỊ ẢNH ROBOT 2D & CĂN CHUẨN TÂM KHUNG VUÔNG
    # =========================================================================
    def _load_and_clean_robot_image(self, filename):
        script_dir = os.path.dirname(os.path.abspath(__file__))
        img_path = os.path.join(script_dir, filename)

        if not os.path.exists(img_path):
            return None

        cleaned = Image.open(img_path).convert("RGBA")

        # Loại bỏ các pixel bóng mờ/nhiễu rìa (alpha < 20) để getbbox cắt đúng thân robot
        alpha = cleaned.getchannel("A")
        mask = alpha.point(lambda p: 255 if p >= 20 else 0)
        bbox = mask.getbbox()
        if bbox:
            cleaned = cleaned.crop(bbox)

        # Thu nhỏ về kích thước chuẩn ~ 270px để nằm gọn bên trong vòng tròn thước độ
        max_dim = 270
        w, h = cleaned.size
        scale = max_dim / float(max(w, h))
        new_w, new_h = int(w * scale), int(h * scale)
        resized = cleaned.resize((new_w, new_h), Image.Resampling.LANCZOS)

        # Đặt ảnh robot vào chính giữa một khung vuông trong suốt (đủ lớn để xoay không chạm biên)
        canvas_size = int(np.hypot(new_w, new_h)) + 10
        square_img = Image.new("RGBA", (canvas_size, canvas_size), (0, 0, 0, 0))
        paste_x = (canvas_size - new_w) // 2
        paste_y = (canvas_size - new_h) // 2
        square_img.paste(resized, (paste_x, paste_y), resized)

        return square_img

    # =========================================================================
    # XÂY DỰNG GIAO DIỆN 3 CỘT
    # =========================================================================
    def _build_ui(self):
        # --- THANH ĐIỀU KHIỂN TRÊN CÙNG ---
        top_bar = tk.Frame(self.root, bg="#1e293b", height=54, padx=15)
        top_bar.pack(fill=tk.X, side=tk.TOP)

        tk.Label(
            top_bar, text="WINDOW-CLEANING ROBOT TELEMETRY",
            font=("Segoe UI", 13, "bold"), fg="#38bdf8", bg="#1e293b"
        ).pack(side=tk.LEFT, pady=12)

        conn_frame = tk.Frame(top_bar, bg="#1e293b")
        conn_frame.pack(side=tk.RIGHT, pady=10)

        tk.Label(conn_frame, text="Cổng Tay Cầm:", font=("Segoe UI", 10), fg="#cbd5e1", bg="#1e293b").pack(side=tk.LEFT, padx=(0, 6))
        self.port_combo = ttk.Combobox(conn_frame, width=12, state="readonly")
        self.port_combo.pack(side=tk.LEFT, padx=4)

        tk.Button(
            conn_frame, text="↻", command=self._refresh_ports,
            bg="#334155", fg="white", relief=tk.FLAT, width=3, font=("Segoe UI", 10, "bold")
        ).pack(side=tk.LEFT, padx=2)

        self.btn_connect = tk.Button(
            conn_frame, text="KẾT NỐI", command=self._toggle_connect,
            bg="#0284c7", fg="white", relief=tk.FLAT, width=11, font=("Segoe UI", 10, "bold")
        )
        self.btn_connect.pack(side=tk.LEFT, padx=6)

        self.btn_record = tk.Button(
            conn_frame, text="● GHI CSV", command=self._toggle_record,
            bg="#334155", fg="#f8fafc", relief=tk.FLAT, width=11, font=("Segoe UI", 10, "bold")
        )
        self.btn_record.pack(side=tk.LEFT, padx=4)

        # --- KHUNG NỘI DUNG 3 CỘT ---
        main_frame = tk.Frame(self.root, bg="#0f172a", padx=12, pady=12)
        main_frame.pack(fill=tk.BOTH, expand=True)

        main_frame.columnconfigure(0, weight=4)  # Cột trái: Đồ thị áp suất
        main_frame.columnconfigure(1, weight=4)  # Cột giữa: Robot 2D xoay góc
        main_frame.columnconfigure(2, weight=3)  # Cột phải: Tốc độ chổi & Trạng thái
        main_frame.rowconfigure(0, weight=1)

        # 1. CỘT TRÁI: ĐỒ THỊ ÁP SUẤT CHÂN KHÔNG
        left_panel = tk.Frame(main_frame, bg="#1e293b", bd=1, relief=tk.SOLID)
        left_panel.grid(row=0, column=0, sticky="nsew", padx=(0, 8))

        tk.Label(
            left_panel, text="ĐỒ THỊ ÁP SUẤT BUỒNG HÚT (ΔP - kPa)",
            font=("Segoe UI", 11, "bold"), fg="#f8fafc", bg="#1e293b", pady=8
        ).pack(fill=tk.X)

        self.fig_press = Figure(figsize=(4.5, 5.2), dpi=100, facecolor="#1e293b")
        self.ax_press = self.fig_press.add_subplot(111)
        self._style_pressure_axis()

        self.line_press, = self.ax_press.plot(self.t_hist, self.p_hist, color="#38bdf8", linewidth=2.2, label="Áp suất thực (kPa)")
        self.ax_press.axhline(-12.0, color="#22c55e", linestyle="--", linewidth=1.2, label="Mục tiêu (-12 kPa)")
        self.ax_press.axhline(-9.0, color="#ef4444", linestyle=":", linewidth=1.2, label="Cảnh báo (-9 kPa)")
        self.ax_press.legend(loc="lower left", facecolor="#0f172a", edgecolor="#334155", labelcolor="white", fontsize=8.5)

        self.canvas_press = FigureCanvasTkAgg(self.fig_press, master=left_panel)
        self.canvas_press.get_tk_widget().pack(fill=tk.BOTH, expand=True, padx=6, pady=6)

        # 2. CỘT GIỮA: HÌNH ROBOT 2D XOAY THEO GÓC NGHIÊNG TỪ TAY CẦM
        center_panel = tk.Frame(main_frame, bg="#1e293b", bd=1, relief=tk.SOLID)
        center_panel.grid(row=0, column=1, sticky="nsew", padx=4)

        tk.Label(
            center_panel, text="GÓC NGHIÊNG ROBOT TRÊN MẶT KÍNH (2D)",
            font=("Segoe UI", 11, "bold"), fg="#f8fafc", bg="#1e293b", pady=8
        ).pack(fill=tk.X)

        # Canvas 2D vẽ thước đo góc + ảnh robot xoay mượt
        self.robot_canvas = tk.Canvas(center_panel, bg="#0f172a", highlightthickness=0)
        self.robot_canvas.pack(fill=tk.BOTH, expand=True, padx=10, pady=4)

        # Tùy chọn trục xoay 2D (Roll hoặc Pitch) + Hiển thị số đo góc
        ctrl_2d = tk.Frame(center_panel, bg="#1e293b")
        ctrl_2d.pack(fill=tk.X, padx=10, pady=(2, 4))
        tk.Checkbutton(
            ctrl_2d, text="Xoay ảnh 2D theo góc Pitch (mặc định: góc Roll)",
            variable=self.use_pitch_for_2d, bg="#1e293b", fg="#cbd5e1",
            selectcolor="#0f172a", activebackground="#1e293b", activeforeground="white",
            font=("Segoe UI", 9)
        ).pack(side=tk.LEFT)

        angle_bar = tk.Frame(center_panel, bg="#0f172a", pady=8)
        angle_bar.pack(fill=tk.X, padx=10, pady=(0, 10))
        self.lbl_pitch = tk.Label(angle_bar, text="PITCH: +0.0°", font=("Consolas", 13, "bold"), fg="#fbbf24", bg="#0f172a")
        self.lbl_pitch.pack(side=tk.LEFT, expand=True)
        self.lbl_roll = tk.Label(angle_bar, text="ROLL:  +0.0°", font=("Consolas", 13, "bold"), fg="#34d399", bg="#0f172a")
        self.lbl_roll.pack(side=tk.RIGHT, expand=True)

        # 3. CỘT PHẢI: TỐC ĐỘ ĐỘNG CƠ CHỔI, BÁNH XÍCH & TRẠNG THÁI
        right_panel = tk.Frame(main_frame, bg="#1e293b", bd=1, relief=tk.SOLID, padx=12, pady=8)
        right_panel.grid(row=0, column=2, sticky="nsew", padx=(8, 0))

        tk.Label(
            right_panel, text="TRẠNG THÁI & THÔNG SỐ VẬN HÀNH",
            font=("Segoe UI", 11, "bold"), fg="#f8fafc", bg="#1e293b", pady=4
        ).pack(fill=tk.X)

        self.lbl_status_rf = self._create_status_badge(right_panel, "KẾT NỐI ROBOT: OFFLINE", "#475569")
        self.lbl_status_vac = self._create_status_badge(right_panel, "ÁP SUẤT BÁM: CHƯA BÁM", "#475569")
        self.lbl_status_edge = self._create_status_badge(right_panel, "CẢM BIẾN BIÊN: AN TOÀN", "#166534")
        self.lbl_status_mode = self._create_status_badge(right_panel, "CHẾ ĐỘ LÁI: TIẾN / RẼ THƯỜNG", "#1e3a8a")

        ttk.Separator(right_panel, orient="horizontal").pack(fill=tk.X, pady=10)

        # Tốc độ động cơ chổi lau
        brush_box = tk.Frame(right_panel, bg="#0f172a", padx=10, pady=8)
        brush_box.pack(fill=tk.X, pady=4)
        tk.Label(brush_box, text="TỐC ĐỘ ĐỘNG CƠ CHỔI LAU", font=("Segoe UI", 9, "bold"), fg="#94a3b8", bg="#0f172a").pack(anchor="w")
        self.lbl_clean_rpm = tk.Label(brush_box, text="0.0 RPM", font=("Consolas", 20, "bold"), fg="#38bdf8", bg="#0f172a")
        self.lbl_clean_rpm.pack(anchor="w")
        self.prog_clean = ttk.Progressbar(brush_box, maximum=85, mode="determinate")
        self.prog_clean.pack(fill=tk.X, pady=(4, 0))

        # Chân không & PWM quạt hút
        vac_box = tk.Frame(right_panel, bg="#0f172a", padx=10, pady=8)
        vac_box.pack(fill=tk.X, pady=4)
        tk.Label(vac_box, text="CHÂN KHÔNG & QUẠT HÚT", font=("Segoe UI", 9, "bold"), fg="#94a3b8", bg="#0f172a").pack(anchor="w")
        self.lbl_press_val = tk.Label(vac_box, text="0.00 kPa  |  PWM: 0%", font=("Consolas", 13, "bold"), fg="#f8fafc", bg="#0f172a")
        self.lbl_press_val.pack(anchor="w", pady=(2, 0))

        # Tốc độ 2 bánh xích
        track_box = tk.Frame(right_panel, bg="#0f172a", padx=10, pady=8)
        track_box.pack(fill=tk.X, pady=4)
        tk.Label(track_box, text="TỐC ĐỘ BÁNH XÍCH (ENCODER)", font=("Segoe UI", 9, "bold"), fg="#94a3b8", bg="#0f172a").pack(anchor="w")
        self.lbl_track_rpm = tk.Label(track_box, text="Trái: 0.0 RPM | Phải: 0.0 RPM", font=("Consolas", 11, "bold"), fg="#e2e8f0", bg="#0f172a")
        self.lbl_track_rpm.pack(anchor="w", pady=(2, 0))

        # Tín hiệu Joystick
        joy_box = tk.Frame(right_panel, bg="#0f172a", padx=10, pady=8)
        joy_box.pack(fill=tk.X, pady=4)
        tk.Label(joy_box, text="TÍN HIỆU JOYSTICK TAY CẦM", font=("Segoe UI", 9, "bold"), fg="#94a3b8", bg="#0f172a").pack(anchor="w")
        self.lbl_joy = tk.Label(joy_box, text="Joy X:   0%  |  Joy Y:   0%", font=("Consolas", 11, "bold"), fg="#cbd5e1", bg="#0f172a")
        self.lbl_joy.pack(anchor="w", pady=(2, 0))

    def _create_status_badge(self, parent, text, bg_color):
        lbl = tk.Label(
            parent, text=text, font=("Segoe UI", 9, "bold"),
            fg="white", bg=bg_color, pady=6
        )
        lbl.pack(fill=tk.X, pady=3)
        return lbl

    def _style_pressure_axis(self):
        self.ax_press.clear()
        self.ax_press.set_facecolor("#0f172a")
        self.ax_press.set_ylim(-25, 2)
        self.ax_press.set_ylabel("Chênh áp ΔP (kPa)", color="#cbd5e1", fontsize=9)
        self.ax_press.set_xlabel("Thời gian (giây)", color="#cbd5e1", fontsize=9)
        self.ax_press.tick_params(colors="#94a3b8", labelsize=8)
        self.ax_press.grid(True, color="#334155", linestyle="--", alpha=0.5)

    # =========================================================================
    # VẼ KHUNG THƯỚC ĐỘ & XOAY ẢNH ROBOT 2D Ở GIỮA MÀN HÌNH
    # =========================================================================
    def _draw_2d_robot(self):
        c = self.robot_canvas
        c.delete("all")

        w = c.winfo_width()
        h = c.winfo_height()
        if w < 50 or h < 50:
            return

        cx, cy = w // 2, h // 2
        radius = min(w, h) // 2 - 26

        # Vẽ vòng tròn thước độ và lưới chữ thập tham chiếu mặt kính
        c.create_oval(cx - radius, cy - radius, cx + radius, cy + radius, outline="#334155", width=2)
        c.create_line(cx - radius - 10, cy, cx + radius + 10, cy, fill="#1e293b", dash=(4, 4))
        c.create_line(cx, cy - radius - 10, cx, cy + radius + 10, fill="#1e293b", dash=(4, 4))

        # Vạch chia độ mỗi 30 độ quanh vòng tròn
        for deg in range(0, 360, 30):
            rad = np.radians(deg)
            x1 = cx + (radius - 6) * np.cos(rad)
            y1 = cy + (radius - 6) * np.sin(rad)
            x2 = cx + (radius + 4) * np.cos(rad)
            y2 = cy + (radius + 4) * np.sin(rad)
            c.create_line(x1, y1, x2, y2, fill="#64748b", width=1.5)

        # Lấy góc xoay từ tay cầm
        angle_deg = self.data["pitch"] if self.use_pitch_for_2d.get() else self.data["roll"]

        if self.robot_base_img is not None:
            # Xoay trên khung vuông cố định (expand=False) để giữ tâm không bao giờ bị dịch chuyển
            rotated = self.robot_base_img.rotate(-angle_deg, resample=Image.Resampling.BICUBIC, expand=False)
            self.tk_robot_img = ImageTk.PhotoImage(rotated)
            c.create_image(cx, cy, anchor="center", image=self.tk_robot_img)
        else:
            c.create_text(
                cx, cy,
                text="Chưa tìm thấy file 'robot_top.png'\nHãy lưu ảnh robot cùng thư mục với giaodien.py",
                fill="#f87171", font=("Segoe UI", 10, "bold"), justify="center"
            )

        # Hiển thị góc xoay hiện tại ở góc trên trái của khung 2D
        axis_name = "PITCH" if self.use_pitch_for_2d.get() else "ROLL"
        c.create_text(
            14, 14, anchor="nw",
            text=f"Góc xoay 2D ({axis_name}): {angle_deg:+.1f}°",
            fill="#38bdf8", font=("Consolas", 10, "bold")
        )

    # =========================================================================
    # KẾT NỐI SERIAL & ĐỌC DỮ LIỆU TỪ TAY CẦM
    # =========================================================================
    def _refresh_ports(self):
        ports = [p.device for p in serial.tools.list_ports.comports()]
        self.port_combo["values"] = ports
        if ports:
            self.port_combo.current(0)

    def _toggle_connect(self):
        if not self.is_connected:
            port = self.port_combo.get()
            if not port:
                messagebox.showwarning("Chưa chọn cổng", "Vui lòng chọn cổng COM của tay cầm!")
                return
            try:
                self.ser = serial.Serial(port, 115200, timeout=0.02)
                self.is_connected = True
                self.btn_connect.config(text="NGẮT KẾT NỐI", bg="#dc2626")
            except Exception as e:
                messagebox.showerror("Lỗi kết nối", f"Không thể mở cổng {port}:\n{e}")
        else:
            self.is_connected = False
            if self.ser:
                self.ser.close()
                self.ser = None
            self.btn_connect.config(text="KẾT NỐI", bg="#0284c7")

    def _toggle_record(self):
        if not self.is_recording:
            self.recorded_rows.clear()
            self.recorded_rows.append([
                "Time_s", "Pressure_kPa", "Pitch_deg", "Roll_deg",
                "Clean_RPM", "Left_Track_RPM", "Right_Track_RPM", "Pump_PWM_pct"
            ])
            self.record_t0 = time.time()
            self.is_recording = True
            self.btn_record.config(text="■ LƯU CSV", bg="#dc2626")
        else:
            self.is_recording = False
            self.btn_record.config(text="● GHI CSV", bg="#334155")
            if len(self.recorded_rows) > 1:
                default_name = f"robot_log_{datetime.now().strftime('%H%M%S')}.csv"
                path = filedialog.asksaveasfilename(
                    defaultextension=".csv", initialfile=default_name,
                    filetypes=[("CSV files", "*.csv")]
                )
                if path:
                    with open(path, "w", newline="", encoding="utf-8") as f:
                        csv.writer(f).writerows(self.recorded_rows)
                    messagebox.showinfo("Hoàn tất", f"Đã lưu {len(self.recorded_rows)-1} mẫu dữ liệu!")

    def _read_serial_packets(self):
        if not self.is_connected or not self.ser:
            return
        try:
            while self.ser.in_waiting > 0:
                raw_line = self.ser.readline().decode("utf-8", errors="ignore").strip()
                if raw_line.startswith("$TEL,"):
                    parts = raw_line.split(",")
                    if len(parts) >= 14:
                        self.data["online"]    = int(parts[1])
                        self.data["pressure"]  = float(parts[2])
                        self.data["pitch"]     = float(parts[3])
                        self.data["roll"]      = float(parts[4])
                        self.data["clean_rpm"] = float(parts[5])
                        self.data["left_rpm"]  = float(parts[6])
                        self.data["right_rpm"] = float(parts[7])
                        self.data["pump_pwm"]  = int(parts[8])
                        self.data["vac_safe"]  = int(parts[9])
                        self.data["edge_hit"]  = int(parts[10])
                        self.data["pivot"]     = int(parts[11])
                        self.data["joy_x"]     = int(parts[12])
                        self.data["joy_y"]     = int(parts[13])

                        now_t = time.time() - self.start_time
                        self.t_hist.append(now_t)
                        self.p_hist.append(self.data["pressure"])

                        if self.is_recording:
                            self.recorded_rows.append([
                                round(time.time() - self.record_t0, 3),
                                self.data["pressure"], self.data["pitch"], self.data["roll"],
                                self.data["clean_rpm"], self.data["left_rpm"], self.data["right_rpm"],
                                self.data["pump_pwm"]
                            ])
        except Exception:
            pass

    # =========================================================================
    # VÒNG LẶP CẬP NHẬT GIAO DIỆN (20 FPS)
    # =========================================================================
    def _update_loop(self):
        self._read_serial_packets()

        # 1. Cập nhật đồ thị áp suất
        self.line_press.set_data(self.t_hist, self.p_hist)
        t_list = list(self.t_hist)
        self.ax_press.set_xlim(t_list[0], max(t_list[-1], t_list[0] + 1.0))
        self.canvas_press.draw_idle()

        # 2. Xoay ảnh 2D robot ở giữa theo góc nghiêng
        self._draw_2d_robot()
        self.lbl_pitch.config(text=f"PITCH: {self.data['pitch']:+6.1f}°")
        self.lbl_roll.config(text=f"ROLL:  {self.data['roll']:+6.1f}°")

        # 3. Cập nhật trạng thái & thông số bên phải
        if self.data["online"]:
            self.lbl_status_rf.config(text="KẾT NỐI ROBOT: ONLINE (RF OK)", bg="#15803d")
        else:
            self.lbl_status_rf.config(text="KẾT NỐI ROBOT: MẤT SÓNG / OFFLINE", bg="#b91c1c")

        if self.data["vac_safe"]:
            self.lbl_status_vac.config(text="ÁP SUẤT BÁM: AN TOÀN", bg="#15803d")
        else:
            self.lbl_status_vac.config(text="ÁP SUẤT BÁM: CẢNH BÁO HỞ KHÍ!", bg="#dc2626")

        if self.data["edge_hit"]:
            self.lbl_status_edge.config(text="CẢM BIẾN BIÊN: ĐÃ CHẠM MÉP KÍNH!", bg="#d97706")
        else:
            self.lbl_status_edge.config(text="CẢM BIẾN BIÊN: AN TOÀN", bg="#166534")

        if self.data["pivot"]:
            self.lbl_status_mode.config(text="CHẾ ĐỘ LÁI: XOAY TẠI CHỖ (GIỮ B2)", bg="#7e22ce")
        else:
            self.lbl_status_mode.config(text="CHẾ ĐỘ LÁI: TIẾN / RẼ CUA THƯỜNG", bg="#1e3a8a")

        self.lbl_clean_rpm.config(text=f"{self.data['clean_rpm']:5.1f} RPM")
        self.prog_clean["value"] = min(self.data["clean_rpm"], 85.0)
        self.lbl_press_val.config(text=f"{self.data['pressure']:6.2f} kPa  |  PWM: {self.data['pump_pwm']:3d}%")
        self.lbl_track_rpm.config(text=f"Trái: {self.data['left_rpm']:5.1f} RPM | Phải: {self.data['right_rpm']:5.1f} RPM")
        self.lbl_joy.config(text=f"Joy X: {self.data['joy_x']:+4d}%  |  Joy Y: {self.data['joy_y']:+4d}%")

        self.root.after(50, self._update_loop)


if __name__ == "__main__":
    root = tk.Tk()
    app = WindowRobotDashboard(root)
    root.mainloop()