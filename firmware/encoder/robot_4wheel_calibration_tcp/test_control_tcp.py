"""Real socket + Tk event integration; no connection to physical robot."""
import socket
import time
import tkinter as tk
import unittest
from unittest.mock import patch
from mecanum_control_gui import ControlApp
from mecanum_calibration_gui import encode_frame, parse_frame


class ControlTCPTest(unittest.TestCase):
    def test_real_tcp_arm_speed_press_release(self):
        root = tk.Tk()
        app = ControlApp(root)
        probe = socket.socket()
        probe.bind(('127.0.0.1', 0))
        port = probe.getsockname()[1]
        probe.close()
        app.ip.set('127.0.0.1')
        app.port.set(str(port))
        app.start_tcp()
        client = None
        try:
            for _ in range(100):
                try:
                    client = socket.create_connection(('127.0.0.1', port), timeout=.05)
                    break
                except OSError:
                    time.sleep(.01)
            self.assertIsNotNone(client)
            client.settimeout(.1)
            def pump():
                deadline = time.monotonic() + .12
                while time.monotonic() < deadline:
                    root.update()
                    time.sleep(.005)
            pump()
            self.assertTrue(app.connected)
            with patch('mecanum_control_gui.messagebox.askyesno', return_value=True):
                app.arm()
            line = client.recv(4096).split(b'\n')[0]
            kind, fields, _ = parse_frame(line)
            self.assertEqual(kind, 'ARM')
            client.sendall(encode_frame('ACK,cmd=ARM,seq=' + fields['seq']))
            pump()
            self.assertTrue(app.hold.armed)
            app.speed.set('35')
            app.set_speed()
            button = app.direction_buttons[0]
            button.event_generate('<ButtonPress-1>')
            pump()
            button.event_generate('<ButtonRelease-1>')
            pump()
            data = b''
            while True:
                try: data += client.recv(4096)
                except socket.timeout: break
            messages = [parse_frame(row)[0:2] for row in data.splitlines() if row]
            self.assertTrue(any(k == 'SPEED' and f.get('pct') == '35' for k, f in messages))
            self.assertTrue(any(k == 'MAN' and f.get('vector') == 'FWD' for k, f in messages))
            self.assertEqual(messages[-1][0], 'STOP')
            self.assertFalse(app.hold.armed)
        finally:
            app.close()
            if client: client.close()


if __name__ == '__main__': unittest.main()
