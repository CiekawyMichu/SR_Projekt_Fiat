"""Simple Tk dashboard bridge. Run with Python 3.10 or newer."""
import socket
import time
import tkinter as tk
from tkinter import ttk, filedialog, messagebox

from protocol import (GAUGES, LAMPS, DERIVED, LIVE_LAMPS, OUTGAUGE_BITS,
                      decode_outgauge, make_state, default_frames, DbcEncoder)

PERIOD = 50  # ms, nominal output refresh rate
STALE = 1.0  # seconds


class App(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title('Fiat 125p | BeamNG dashboard bridge')
        self.geometry('1000x820')
        self.minsize(900, 790)
        self.mode = tk.StringVar(value='live')
        self.udp_port = tk.StringVar(value='4444')
        self.serial_port = tk.StringVar(value='COM3')
        self.baud = tk.StringVar(value='115200')
        self.can_iface = tk.StringVar(value='slcan')
        self.can_channel = tk.StringVar(value='COM4')
        self.bitrate = tk.StringVar(value='500000')
        self.udp = self.serial = self.bus = None
        self.live = None
        self.last_rx = None
        self.available = 0
        self.rx_count = self.bad_count = 0
        self.encoder = default_frames
        self.dbc_name = tk.StringVar(value='Built-in layout (fiat125p.dbc)')
        self.udp_status = tk.StringVar(value='UDP disconnected')
        self.serial_status = tk.StringVar(value='Serial disconnected')
        self.can_status = tk.StringVar(value='CAN disconnected')
        self.tx_status = tk.StringVar(value='No transmission')
        self.gauge_vars = {k: tk.DoubleVar(value={'Fuel': 50, 'CoolantTemp': 90, 'OilTemp': 90}.get(k, 0)) for k in GAUGES}
        self.lamp_vars = {k: tk.BooleanVar() for k in LAMPS if k not in DERIVED}
        self.gauge_controls = {}
        self.lamp_controls = {}
        self.gauge_labels = {}
        self.lamp_leds = {}
        self.make_ui()
        self.update_mode()
        self.connect_udp()
        self.protocol('WM_DELETE_WINDOW', self.close)
        self.after(0, self.tick)

    def make_ui(self):
        root = ttk.Frame(self, padding=12)
        root.pack(fill='both', expand=True)
        connections = ttk.LabelFrame(root, text='Connections', padding=8)
        connections.pack(fill='x')
        def entry(row, col, name, var, width=12):
            ttk.Label(connections, text=name).grid(row=row, column=col, sticky='w', padx=(0, 4), pady=2)
            ttk.Entry(connections, textvariable=var, width=width).grid(row=row, column=col+1, sticky='w', padx=(0, 9))
        entry(0, 0, 'UDP port', self.udp_port)
        self.udp_button = ttk.Button(connections, text='Listen', command=self.toggle_udp)
        self.udp_button.grid(row=0, column=2, sticky='w')
        ttk.Label(connections, textvariable=self.udp_status).grid(row=0, column=3, columnspan=5, sticky='w', padx=8)
        entry(1, 0, 'Serial port', self.serial_port)
        entry(1, 2, 'Baud', self.baud)
        self.serial_button = ttk.Button(connections, text='Connect', command=self.toggle_serial)
        self.serial_button.grid(row=1, column=4, sticky='w')
        ttk.Label(connections, textvariable=self.serial_status, wraplength=350).grid(row=1, column=5, columnspan=3, sticky='w', padx=8)
        ttk.Label(connections, text='CAN driver').grid(row=2, column=0, sticky='w')
        ttk.Combobox(connections, textvariable=self.can_iface, values=('slcan','socketcan','pcan','gs_usb','virtual'), width=10).grid(row=2, column=1, sticky='w')
        entry(2, 2, 'Channel', self.can_channel)
        entry(2, 4, 'Bitrate', self.bitrate, 9)
        self.can_button = ttk.Button(connections, text='Connect', command=self.toggle_can)
        self.can_button.grid(row=2, column=6, sticky='w')
        ttk.Label(connections, textvariable=self.can_status, wraplength=160).grid(row=2, column=7, sticky='w', padx=8)

        options = ttk.Frame(root)
        options.pack(fill='x', pady=8)
        ttk.Radiobutton(options, text='BeamNG live', variable=self.mode, value='live', command=self.update_mode).pack(side='left')
        ttk.Radiobutton(options, text='Manual test', variable=self.mode, value='manual', command=self.update_mode).pack(side='left', padx=12)
        ttk.Button(options, text='Load DBC…', command=self.load_dbc).pack(side='left', padx=4)
        ttk.Button(options, text='Default DBC', command=self.reset_dbc).pack(side='left')
        ttk.Label(options, textvariable=self.dbc_name).pack(side='left', padx=8)

        body = ttk.Frame(root)
        body.pack(fill='both', expand=True)
        gauges = ttk.LabelFrame(body, text='Gauges — actual transmitted state', padding=10)
        gauges.pack(side='left', fill='both', expand=True, padx=(0,8))
        for row, (key, (label, unit, low, high, step)) in enumerate(GAUGES.items()):
            ttk.Label(gauges, text=label).grid(row=row*2, column=0, sticky='w', pady=(7,0))
            actual = ttk.Label(gauges, text='—', font=('TkDefaultFont', 12, 'bold'))
            actual.grid(row=row*2, column=1, sticky='e', pady=(7,0))
            self.gauge_labels[key] = actual
            scale = tk.Scale(gauges, from_=low, to=high, resolution=step, orient='horizontal',
                             variable=self.gauge_vars[key], showvalue=False, highlightthickness=0)
            scale.grid(row=row*2+1, column=0, sticky='ew', padx=(0,6))
            spin = ttk.Spinbox(gauges, from_=low, to=high, increment=step, textvariable=self.gauge_vars[key], width=9)
            spin.grid(row=row*2+1, column=1, sticky='e')
            self.gauge_controls[key] = (scale, spin)
        gauges.columnconfigure(0, weight=1)
        ttk.Button(gauges, text='All lamps OFF / reset manual', command=self.reset_manual).grid(row=12, column=0, columnspan=2, sticky='ew', pady=(12,0))
        ttk.Label(gauges, text='Manual indicators blink automatically.\nLive indicators follow the game.\nGrey controls are supplied by BeamNG.', justify='left').grid(row=13, column=0, columnspan=2, sticky='w', pady=(8,0))

        lamps = ttk.LabelFrame(body, text='Dashboard lamps — switch / transmitted state', padding=8)
        lamps.pack(side='left', fill='both', expand=True)
        for i, (key, label) in enumerate(LAMPS.items()):
            row, col = i % 13, (i // 13)*2
            if key in DERIVED:
                widget = ttk.Label(lamps, text=label + ' *')
            else:
                widget = ttk.Checkbutton(lamps, text=label, variable=self.lamp_vars[key])
                self.lamp_controls[key] = widget
            widget.grid(row=row, column=col, sticky='w', padx=(0,5), pady=3)
            led = tk.Label(lamps, text='—', width=5, bg='#dddddd', fg='#222222')
            led.grid(row=row, column=col+1, sticky='e', padx=(0,10))
            self.lamp_leds[key] = led
        ttk.Label(lamps, text='* calculated output').grid(row=13, column=0, columnspan=4, sticky='w', pady=(5,0))

        preview = ttk.LabelFrame(root, text='Outgoing frames (hexadecimal)', padding=8)
        preview.pack(fill='x', pady=(8,0))
        self.preview = ttk.Label(preview, text='—', font='TkFixedFont', justify='left')
        self.preview.pack(anchor='w')
        ttk.Label(preview, textvariable=self.tx_status, wraplength=950).pack(anchor='w', pady=(4,0))

    def update_mode(self):
        live = self.mode.get() == 'live'
        for widgets in self.gauge_controls.values():
            for w in widgets:
                w.configure(state='disabled' if live else 'normal')
        for key, w in self.lamp_controls.items():
            w.configure(state='disabled' if live and key in LIVE_LAMPS else 'normal')

    def reset_manual(self):
        for v in self.lamp_vars.values():
            v.set(False)
        for key, v in self.gauge_vars.items():
            v.set({'Fuel': 50, 'CoolantTemp': 90, 'OilTemp': 90}.get(key, 0))

    def connect_udp(self):
        s = None
        try:
            port = int(self.udp_port.get())
            if not 1 <= port <= 65535:
                raise ValueError('Port must be 1–65535')
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.bind(('127.0.0.1', port))
            s.setblocking(False)
            self.udp = s
            self.live = self.last_rx = None
            self.rx_count = self.bad_count = 0
            self.udp_button.configure(text='Stop')
            self.udp_status.set(f'Listening on 127.0.0.1:{port}')
        except (OSError, ValueError) as exc:
            if s is not None:
                s.close()
            self.udp_status.set(f'UDP error: {exc}')

    def toggle_udp(self):
        if self.udp is None:
            self.connect_udp()
        else:
            self.udp.close()
            self.udp = self.live = self.last_rx = None
            self.udp_button.configure(text='Listen')
            self.udp_status.set('UDP disconnected')

    def toggle_serial(self):
        if self.serial is not None:
            self.disconnect_serial()
            return
        try:
            import serial
            self.serial = serial.Serial(self.serial_port.get().strip(), int(self.baud.get()), write_timeout=0.03)
            self.serial_button.configure(text='Disconnect')
            self.serial_status.set('Serial connected')
        except Exception as exc:
            self.serial_status.set(f'Serial error: {exc}')

    def disconnect_serial(self, status='Serial disconnected'):
        obj, self.serial = self.serial, None
        if obj is not None:
            try: obj.close()
            except Exception: pass
        self.serial_button.configure(text='Connect')
        self.serial_status.set(status)

    def toggle_can(self):
        if self.bus is not None:
            self.disconnect_can()
            return
        try:
            import can
            interface = self.can_iface.get().strip()
            channel = self.can_channel.get().strip()
            kwargs = dict(interface=interface, channel=channel, ignore_config=True)
            if interface not in ('socketcan', 'virtual'):
                kwargs['bitrate'] = int(self.bitrate.get())
            if interface == 'gs_usb':
                kwargs['channel'] = int(channel)
            self.bus = can.Bus(**kwargs)
            self.can_button.configure(text='Disconnect')
            self.can_status.set('CAN connected')
        except Exception as exc:
            self.can_status.set(f'CAN error: {exc}')

    def disconnect_can(self, status='CAN disconnected'):
        obj, self.bus = self.bus, None
        if obj is not None:
            try: obj.shutdown()
            except Exception: pass
        self.can_button.configure(text='Connect')
        self.can_status.set(status)

    def load_dbc(self):
        path = filedialog.askopenfilename(filetypes=[('CAN database', '*.dbc'), ('All files', '*')])
        if not path:
            return
        try:
            encoder = DbcEncoder(path)
            self.encoder = encoder
            self.dbc_name.set(path.replace('\\','/').split('/')[-1])
        except Exception as exc:
            messagebox.showerror('Cannot load DBC', str(exc))

    def reset_dbc(self):
        self.encoder = default_frames
        self.dbc_name.set('Built-in layout (fiat125p.dbc)')

    def receive_udp(self):
        if self.udp is None:
            return
        for _ in range(256):
            try:
                packet, _ = self.udp.recvfrom(4096)
            except BlockingIOError:
                break
            except OSError as exc:
                self.toggle_udp()
                self.udp_status.set(f'UDP error: {exc}')
                return
            try:
                self.live, self.available = decode_outgauge(packet)
                self.last_rx = time.monotonic()
                self.rx_count += 1
            except ValueError:
                self.bad_count += 1
        if self.last_rx is None:
            status = 'Waiting for BeamNG'
        elif time.monotonic() - self.last_rx > STALE:
            status = 'BeamNG stale'
        else:
            status = 'BeamNG live'
        self.udp_status.set(f'{status} | RX {self.rx_count} | Invalid {self.bad_count}')

    def manual_state(self):
        state = {k: bool(v.get()) for k,v in self.lamp_vars.items()}
        for key, var in self.gauge_vars.items():
            if self.mode.get() == 'live':
                continue  # live telemetry supplies every gauge
            # Ignore invalid transient numeric text while the user is editing.
            try:
                n = var.get()
                _, _, low, high, _ = GAUGES[key]
                if not low <= n <= high:
                    return None
                state[key] = n
            except (tk.TclError, ValueError):
                return None
        return state

    def show_state(self, state):
        for key, label in self.gauge_labels.items():
            unit = GAUGES[key][1]
            label.configure(text='—' if state is None else f'{state[key]:.0f} {unit}' if key == 'RPM' else f'{state[key]:.1f} {unit}')
        for key, led in self.lamp_leds.items():
            active = state is not None and state[key]
            led.configure(text='—' if state is None else 'ON' if active else 'OFF',
                          bg='#159447' if active else '#dddddd', fg='white' if active else '#222222')

    def send_frames(self, frames):
        if self.serial is not None:
            try:
                data = b''.join(f.serial_line() for f in frames)
                if self.serial.write(data) != len(data):
                    raise IOError('Incomplete serial write')
            except Exception as exc:
                self.disconnect_serial(f'Serial TX error: {exc}')
        if self.bus is not None:
            try:
                import can
                for f in frames:
                    self.bus.send(can.Message(arbitration_id=f.identifier, data=f.data, is_extended_id=False, check=True), timeout=0.01)
            except Exception as exc:
                self.disconnect_can(f'CAN TX error: {exc}')

    def tick(self):
        started = time.monotonic()
        try:
            self.receive_udp()
            manual = self.manual_state()
            fresh = self.last_rx is not None and time.monotonic() - self.last_rx <= STALE
            live_mode = self.mode.get() == 'live'
            if manual is None or (live_mode and not fresh):
                self.show_state(None)
                self.preview.configure(text='—')
                self.tx_status.set('TX paused: invalid manual value' if manual is None else 'TX paused: waiting for fresh BeamNG data (1 s timeout)')
                return
            phase = time.monotonic() % (2/3) < 1/3  # 1.5 Hz, 50% duty
            state = make_state(manual, self.live if live_mode else None, phase)
            self.show_state(state)
            try:
                frames = self.encoder(state)
            except Exception as exc:
                self.preview.configure(text='—')
                self.tx_status.set(f'TX paused: DBC encoding error: {exc}')
                return
            self.preview.configure(text='  |  '.join(f'{f.identifier:03X}  {f.data.hex(" ").upper()}' for f in frames), wraplength=950)
            self.send_frames(frames)
            outputs = ', '.join(name for name, enabled in [('Serial', self.serial is not None), ('CAN', self.bus is not None)] if enabled)
            note = ''
            if live_mode:
                missing = [k for k,b in OUTGAUGE_BITS.items() if not self.available & (1 << b)]
                if missing:
                    note = ' | Not advertised by car: ' + ', '.join(missing)
            self.tx_status.set((f'TX active: {outputs}, nominal 20 Hz' if outputs else 'Preview only — connect Serial or CAN to transmit') + note)
        finally:
            self.after(max(1, PERIOD - int((time.monotonic()-started)*1000)), self.tick)

    def close(self):
        if self.udp is not None:
            self.udp.close()
        self.disconnect_serial()
        self.disconnect_can()
        self.destroy()


if __name__ == '__main__':
    App().mainloop()
