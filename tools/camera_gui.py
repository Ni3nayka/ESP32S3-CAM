#!/usr/bin/env python3
"""Standalone Tk configuration UI; serial work never runs in the UI thread."""

import json
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import subprocess
import sys
import tkinter as tk
from tkinter import messagebox, ttk

from camera_control import Controller, ports


class CameraGui:
    def __init__(self, root):
        self.root = root
        self.client = None
        self.busy = False
        self.worker = ThreadPoolExecutor(max_workers=1)
        self.active = {}
        self.ip = ''
        root.title('Waveshare ESP32-S3 — USB / Wi-Fi')
        root.protocol('WM_DELETE_WINDOW', self.close)
        frame = ttk.Frame(root, padding=12)
        frame.grid(sticky='nsew')
        self.fields = {}
        definitions = [
            ('port', 'USB-порт', [p[0] for p in ports()], ''),
            ('transport', 'Передача видео', ['usb', 'wifi'], 'usb'),
            ('ssid', 'Wi-Fi SSID', None, ''),
            ('password', 'Новый пароль (пусто — сохранить прежний)', None, ''),
            ('resolution', 'Разрешение', ['QVGA', 'VGA', 'HD', 'FHD', 'QXGA'], 'QXGA'),
            ('jpeg_quality', 'Качество JPEG: 4…63', None, '8'),
            ('codec', 'Кодек (LOSSLESS только Wi-Fi ≤ FHD)', ['jpeg', 'lossless'], 'jpeg'),
            ('fps_limit', 'Ограничение FPS (0 — без ограничения)', None, '0'),
        ]
        for row, (key, label, options, default) in enumerate(definitions):
            ttk.Label(frame, text=label).grid(row=row, column=0, sticky='w', pady=3)
            var = tk.StringVar(value=default)
            self.fields[key] = var
            if options is not None:
                widget = ttk.Combobox(frame, textvariable=var, values=options,
                                      state='normal' if key == 'port' else 'readonly', width=38)
                if key == 'port' and options:
                    var.set(options[0])
                if key == 'port':
                    self.port_box = widget
            else:
                widget = ttk.Entry(frame, textvariable=var, width=41,
                                   show='*' if key == 'password' else '')
            widget.grid(row=row, column=1, sticky='ew')
        self.gray = tk.BooleanVar(value=True)
        self.open_network = tk.BooleanVar(value=False)
        ttk.Checkbutton(frame, text='Чёрно-белое изображение', variable=self.gray).grid(row=8, column=0)
        ttk.Checkbutton(frame, text='Открытая сеть — удалить пароль', variable=self.open_network).grid(row=8, column=1)
        bar = ttk.Frame(frame)
        bar.grid(row=9, columnspan=2, pady=8)
        actions = [('Обновить порты', self.refresh_ports), ('Подключить', self.connect),
                   ('Отключить', self.disconnect), ('Статус', lambda: self.command('get_status')),
                   ('Применить', self.apply), ('Сохранить', lambda: self.command('save')),
                   ('Отменить изменения', lambda: self.command('discard')), ('Сброс', self.reset),
                   ('Просмотр USB', lambda: self.preview('usb')), ('Просмотр Wi-Fi', lambda: self.preview('wifi'))]
        for index, (title, action) in enumerate(actions):
            ttk.Button(bar, text=title, command=action).grid(row=index // 5, column=index % 5, padx=2, pady=2)
        self.message = tk.StringVar(value='Остановите ROS USB-драйвер и Serial Monitor перед подключением.')
        ttk.Label(frame, textvariable=self.message, wraplength=760).grid(row=10, columnspan=2, sticky='w')
        self.status = tk.Text(frame, width=95, height=20, state='disabled')
        self.status.grid(row=11, columnspan=2, sticky='nsew', pady=8)
        root.columnconfigure(0, weight=1)
        root.rowconfigure(0, weight=1)
        frame.columnconfigure(1, weight=1)
        frame.rowconfigure(11, weight=1)

    def refresh_ports(self):
        self.port_box['values'] = [p[0] for p in ports()]

    def run(self, operation, done=None):
        if self.busy:
            self.message.set('Дождитесь завершения текущей операции.')
            return
        self.busy = True
        self.message.set('Выполняется…')
        future = self.worker.submit(operation)

        def poll():
            if not future.done():
                self.root.after(50, poll)
                return
            self.busy = False
            try:
                result = future.result()
                self.message.set('Готово. «Применить» не сохраняет настройки во Flash; для этого нажмите «Сохранить».')
                if isinstance(result, dict):
                    self.show(result)
                if done:
                    done(result)
            except Exception as exc:
                self.message.set(f'Ошибка: {exc}')
        self.root.after(50, poll)

    def show(self, reply):
        self.status.configure(state='normal')
        self.status.delete('1.0', 'end')
        self.status.insert('end', json.dumps(reply, ensure_ascii=False, indent=2))
        self.status.configure(state='disabled')
        self.active = reply.get('active', {})
        self.ip = reply.get('ip', '')
        values = reply.get('pending', self.active)
        for key, value in values.items():
            if key in self.fields and key != 'password':
                self.fields[key].set(str(value))
        self.gray.set(values.get('grayscale', True))
        self.fields['password'].set('')
        self.open_network.set(False)

    def connect(self):
        port = self.fields['port'].get().strip() or None

        def operation():
            if self.client:
                self.client.close()
            self.client = None
            client = Controller(port)
            try:
                reply = client.request('get_status')
            except Exception:
                client.close()
                raise
            self.client = client
            return reply
        self.run(operation)

    def disconnect(self):
        def operation():
            if self.client:
                self.client.close()
            self.client = None
        self.run(operation, lambda _: self.message.set('USB-порт освобождён.'))

    def request(self, action, **values):
        if not self.client:
            raise RuntimeError('Сначала подключитесь к камере.')
        return self.client.request(action, **values)

    def command(self, action):
        self.run(lambda: self.request(action))

    def apply(self):
        try:
            values = {k: v.get() for k, v in self.fields.items() if k not in ('port', 'password')}
            values['jpeg_quality'] = int(values['jpeg_quality'])
            values['fps_limit'] = int(values['fps_limit'])
            values['grayscale'] = self.gray.get()
            if self.open_network.get():
                values['password'] = ''
            elif self.fields['password'].get():
                values['password'] = self.fields['password'].get()
        except ValueError:
            self.message.set('Качество и FPS должны быть целыми числами.')
            return

        def operation():
            self.request('set_config', **values)
            return self.request('apply')
        self.run(operation)

    def reset(self):
        if messagebox.askyesno('Сброс', 'Удалить сохранённые Wi-Fi-настройки и перейти в USB?'):
            self.command('reset_config')

    def preview(self, transport):
        if self.active.get('transport') != transport:
            self.message.set('Сначала примените соответствующий режим и запросите статус.')
            return
        tools = Path(__file__).resolve().parent
        if transport == 'usb':
            args = [sys.executable, str(tools / 'esp32_cam_usb_receiver.py'), '--resolution',
                    self.active['resolution'], '--jpeg-quality', str(self.active['jpeg_quality'])]
            port = self.fields['port'].get().strip()
            if port:
                args += ['--port', port]
        else:
            if self.ip in ('', '0.0.0.0'):
                self.message.set('Wi-Fi ещё не подключён. Обновите статус.')
                return
            if self.active['resolution'] == 'QXGA':
                self.message.set('Для штатного TCP-просмотрщика выберите разрешение не выше FHD.')
                return
            args = [sys.executable, str(tools / 'esp32_cam_tcp_receiver.py'), '--host', self.ip,
                    '--resolution', self.active['resolution'], '--jpeg-quality',
                    str(self.active['jpeg_quality']), '--capture-mode', self.active['codec']]

        def operation():
            if self.client:
                self.client.close()
            self.client = None
            subprocess.Popen(args)
        self.run(operation, lambda _: self.message.set('Просмотрщик запущен отдельно; USB GUI отключён.'))

    def close(self):
        if self.busy:
            self.message.set('Дождитесь завершения операции перед закрытием (тайм-аут до 30 с).')
            return
        if self.client:
            self.client.close()
        self.worker.shutdown(wait=False)
        self.root.destroy()


if __name__ == '__main__':
    root = tk.Tk()
    CameraGui(root)
    root.mainloop()
