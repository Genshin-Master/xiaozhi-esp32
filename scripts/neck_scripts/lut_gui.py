#!/usr/bin/env python3
import tkinter as tk
from tkinter import filedialog, messagebox
from pathlib import Path
import threading
import sys

import matplotlib
matplotlib.use('TkAgg')
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure

import numpy as np

# Ensure this script's directory is on sys.path for local imports
SCRIPT_DIR = Path(__file__).resolve().parent
NECK_SCRIPTS_DIR = SCRIPT_DIR / "neck_scripts"
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))
if NECK_SCRIPTS_DIR.exists() and str(NECK_SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(NECK_SCRIPTS_DIR))

from lut_analyzer import read_lut, analyze, build_grid, interpolate_missing, write_lut


class LutGUI(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title('Neck Pose LUT Analyzer')
        self.geometry('1000x700')

        self.lut_path: Path | None = None
        self.lut = None

        # Top controls
        top = tk.Frame(self)
        top.pack(fill=tk.X, padx=8, pady=4)

        self.path_var = tk.StringVar()
        tk.Entry(top, textvariable=self.path_var, width=80).pack(side=tk.LEFT, padx=4)
        tk.Button(top, text='Open .bin', command=self.open_file).pack(side=tk.LEFT, padx=4)
        tk.Button(top, text='Save As...', command=self.save_file).pack(side=tk.LEFT, padx=4)
        tk.Button(top, text='Interpolate Missing', command=self.do_interpolate).pack(side=tk.LEFT, padx=4)

        # Stats
        self.stats_var = tk.StringVar(value='No file loaded')
        tk.Label(self, textvariable=self.stats_var, anchor='w', justify='left').pack(fill=tk.X, padx=8)

        # Matplotlib figure
        self.fig = Figure(figsize=(10, 5), dpi=100)
        self.ax_valid = self.fig.add_subplot(1, 3, 1)
        self.ax_s2 = self.fig.add_subplot(1, 3, 2)
        self.ax_s3 = self.fig.add_subplot(1, 3, 3)
        self.canvas = FigureCanvasTkAgg(self.fig, master=self)
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)

    def open_file(self):
        path = filedialog.askopenfilename(title='Open LUT .bin', filetypes=[('Binary', '*.bin'), ('All files', '*.*')])
        if not path:
            return
        try:
            self.lut = read_lut(Path(path))
            self.lut_path = Path(path)
            self.path_var.set(path)
            self.update_stats_and_plot()
        except Exception as e:
            messagebox.showerror('Error', f'Failed to read LUT: {e}')

    def save_file(self):
        if self.lut is None:
            messagebox.showinfo('Info', 'No LUT loaded')
            return
        dst = filedialog.asksaveasfilename(title='Save LUT', defaultextension='.bin', filetypes=[('Binary', '*.bin')])
        if not dst:
            return
        try:
            write_lut(Path(dst), self.lut)
            messagebox.showinfo('Saved', f'Wrote LUT to\n{dst}')
        except Exception as e:
            messagebox.showerror('Error', f'Failed to save LUT: {e}')

    def do_interpolate(self):
        if self.lut is None:
            messagebox.showinfo('Info', 'No LUT loaded')
            return
        def work():
            filled = interpolate_missing(self.lut)
            self.after(0, lambda: (self.update_stats_and_plot(),
                                   messagebox.showinfo('Interpolate', f'Filled {filled} missing entries')))
        threading.Thread(target=work, daemon=True).start()

    def update_stats_and_plot(self):
        stats = analyze(self.lut)
        self.stats_var.set(f"Grid pitch: min={stats['pitch'].min_deg} step={stats['pitch'].step_deg} count={stats['pitch'].count}\n"
                           f"Grid roll:  min={stats['roll'].min_deg} step={stats['roll'].step_deg} count={stats['roll'].count}\n"
                           f"Total={stats['total']} Valid={stats['valid']} Invalid={stats['invalid']}\n"
                           f"Servo2 range: {stats['s2_min']}..{stats['s2_max']} Servo3 range: {stats['s3_min']}..{stats['s3_max']}")

        valid, s2, s3 = build_grid(self.lut)

        self.ax_valid.clear(); self.ax_s2.clear(); self.ax_s3.clear()
        im0 = self.ax_valid.imshow(valid.T, origin='lower', aspect='auto', cmap='Greens')
        self.ax_valid.set_title('Validity (1=ok)')
        self.fig.colorbar(im0, ax=self.ax_valid, fraction=0.046, pad=0.04)

        im1 = self.ax_s2.imshow(np.nan_to_num(s2, nan=0).T, origin='lower', aspect='auto', cmap='viridis')
        self.ax_s2.set_title('Servo2 ticks')
        self.fig.colorbar(im1, ax=self.ax_s2, fraction=0.046, pad=0.04)

        im2 = self.ax_s3.imshow(np.nan_to_num(s3, nan=0).T, origin='lower', aspect='auto', cmap='magma')
        self.ax_s3.set_title('Servo3 ticks')
        self.fig.colorbar(im2, ax=self.ax_s3, fraction=0.046, pad=0.04)

        self.fig.tight_layout()
        self.canvas.draw()


def main():
    app = LutGUI()
    app.mainloop()


if __name__ == '__main__':
    main()
