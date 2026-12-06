import socket
import time
import unittest

from mecanum_calibration_gui import Transport


class ListenerTests(unittest.TestCase):
    def test_listens_on_selected_address_and_accepts_client(self):
        events = []
        transport = Transport(lambda frame: None, events.append)
        probe = socket.socket()
        probe.bind(("127.0.0.1", 0))
        port = probe.getsockname()[1]
        probe.close()
        try:
            transport.start_server("127.0.0.1", port)
            for _ in range(100):
                if transport.sock and transport.sock.fileno() >= 0:
                    try:
                        client = socket.create_connection(("127.0.0.1", port), timeout=0.1)
                        break
                    except OSError:
                        pass
                time.sleep(0.01)
            else:
                self.fail("listener did not accept a client on the selected address")
            for _ in range(100):
                if any("TCP connected" in event for event in events):
                    break
                time.sleep(0.01)
            self.assertTrue(any("TCP connected" in event for event in events))
        finally:
            transport.close()
            if "client" in locals():
                client.close()


if __name__ == "__main__":
    unittest.main()
