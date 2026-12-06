import tkinter as tk
import unittest
from unittest.mock import patch

from mecanum_control_gui import ControlApp


class ControlInteractionTests(unittest.TestCase):
    def setUp(self):
        self.root = tk.Tk()
        self.root.update()
        self.app = ControlApp(self.root)
        self.app.connected = True
        self.sent = []
        self.app.transport.send = lambda body: self.sent.append(body) or True
        self.app.hold.arm()
        self.app.motion_enabled = True
        self.root.update()

    def tearDown(self):
        if self.app.tick_job is not None:
            self.root.after_cancel(self.app.tick_job)
            self.app.tick_job = None
        self.app.close()

    def test_press_survives_focus_change_until_release(self):
        self.app._press('FWD')
        event = tk.Event()
        event.widget = self.app.root.winfo_children()[0]
        self.app._focus_out(event)
        self.assertEqual(self.app.hold.direction, 'FWD')
        self.assertEqual([s.split(',seq=')[0] for s in self.sent], ['MAN,vector=FWD'])
        self.app._release()
        self.assertEqual([s.split(',seq=')[0] for s in self.sent], ['MAN,vector=FWD', 'STOP'])

    def test_speed_sends_supported_command(self):
        self.app.speed.set('30')
        self.app.set_speed()
        self.assertEqual(self.sent[-1].split(',seq=')[0], 'SPEED,pct=30')

    def test_button_events_send_motion_then_stop(self):
        button = next(w for w in self.app.direction_buttons if w.cget('text') == 'FWD')
        button.event_generate('<ButtonPress-1>')
        self.root.update()
        self.assertEqual(self.app.hold.direction, 'FWD')
        button.event_generate('<ButtonRelease-1>')
        self.root.update()
        self.assertIsNone(self.app.hold.direction)
        self.assertEqual([s.split(',seq=')[0] for s in self.sent if s.startswith(('MAN,', 'STOP,'))],
                         ['MAN,vector=FWD', 'STOP'])

    def test_arm_requires_ack_before_motion(self):
        self.app.hold.disconnect()
        with patch('mecanum_control_gui.messagebox.askyesno', return_value=True):
            self.app.arm()
        self.assertIsNone(self.app.hold.press('FWD', 0))
        seq = self.sent[-1].split('seq=')[1]
        self.app.events.put(('frame', ('ACK', {'cmd': 'ARM', 'seq': seq}, '')))
        self.root.after_cancel(self.app.tick_job)
        self.app._tick()
        self.assertEqual(self.app.hold.press('FWD', 100), 'MAN,vector=FWD')

    def test_watchdog_event_cancels_motion(self):
        self.app._press('FWD')
        self.app.events.put(('frame', ('EVENT', {'event': 'WATCHDOG'}, '')))
        self.root.after_cancel(self.app.tick_job)
        self.app._tick()
        self.assertFalse(self.app.hold.armed)
        self.assertIsNone(self.app.hold.direction)

    def pump(self):
        self.root.after_cancel(self.app.tick_job)
        self.app._tick()

    def test_second_press_rearms_after_stop(self):
        self.app._press('FWD')
        self.app._release()
        self.assertFalse(self.app.hold.armed)
        self.app._press('BACK')
        self.assertTrue(self.sent[-1].startswith('ARM,'))
        seq = self.sent[-1].split('seq=')[1]
        self.app.events.put(('frame', ('ACK', {'cmd': 'ARM', 'seq': seq}, '')))
        self.pump()
        self.assertTrue(any(s.startswith('MAN,vector=BACK,') for s in self.sent))

    def test_stop_cancels_pending_arm_and_delayed_ack(self):
        self.app._release()
        self.app.hold.disconnect()
        self.app._press('FWD')
        seq = self.sent[-1].split('seq=')[1]
        self.app.emergency_stop()
        self.app.events.put(('frame', ('ACK', {'cmd': 'ARM', 'seq': seq}, '')))
        self.pump()
        self.assertFalse(self.app.hold.armed)
        self.assertFalse(any(s.startswith('MAN,') for s in self.sent))


if __name__ == '__main__':
    unittest.main()
