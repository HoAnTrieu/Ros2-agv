"""TDD protocol checks for the UART GUI transport."""
import unittest
from pathlib import Path

from uart_transport_gui import crc8_maxim, encode_frame, decode_frame, command_body, wheel_command_body


class ProtocolTests(unittest.TestCase):
    def test_crc_known_vector(self):
        self.assertEqual(crc8_maxim(b"123456789"), 0xA1)

    def test_encode_frame(self):
        expected_crc = crc8_maxim(b"@PING,seq=7")
        self.assertEqual(encode_frame("PING,seq=7"), b"@PING,seq=7*%02X\n" % expected_crc)

    def test_decode_valid_and_numeric_values(self):
        frame = encode_frame("TEL,seq=3,fl=1.25,fr=-2,rr=0,rl=4")
        self.assertEqual(decode_frame(frame), {"type": "TEL", "seq": "3", "fl": "1.25", "fr": "-2", "rr": "0", "rl": "4"})

    def test_bad_crc_and_malformed_rejected(self):
        self.assertIsNone(decode_frame(b"@PING*00\n"))
        self.assertIsNone(decode_frame(b"garbage\n"))
        self.assertIsNone(decode_frame(b"@PING,nope\n"))

    def test_latest_telemetry_replacement(self):
        from uart_transport_gui import LatestTelemetry
        latest = LatestTelemetry()
        latest.update(decode_frame(encode_frame("TEL,fl=1,fr=2,rr=3,rl=4")))
        latest.update(decode_frame(encode_frame("TEL,fl=5,fr=6,rr=7,rl=8")))
        self.assertEqual(latest.values["FL"], "5")
        self.assertEqual(set(latest.values), {"FL", "FR", "RR", "RL"})

    def test_telemetry_has_all_direct_gpio_keys(self):
        frame = decode_frame(encode_frame("TEL,seq=1,fl=1,fr=2,rr=3,rl=4,fla=0,flb=1,fra=1,frb=0,rra=0,rrb=1,rla=1,rlb=0"))
        from uart_transport_gui import LatestTelemetry
        latest = LatestTelemetry(); latest.update(frame)
        self.assertEqual(set(latest.gpio), {"fla", "flb", "fra", "frb", "rra", "rrb", "rla", "rlb"})
        source = Path(__file__).with_name("robot_4wheel_uart_transport.ino").read_text()
        for key in ("fla", "flb", "fra", "frb", "rra", "rrb", "rla", "rlb"):
            self.assertIn(key, source)

    def test_commands_inject_sequence(self):
        self.assertEqual(command_body("PING", 12), "PING,seq=12")
        self.assertEqual(command_body("STOP", 13), "STOP,seq=13")
        self.assertEqual(command_body("VEL,vx=1,vy=0,wz=-.5", 14), "VEL,seq=14,vx=1,vy=0,wz=-.5")

    def test_wheel_uses_firmware_contract(self):
        self.assertEqual(wheel_command_body("FL", 20, 21), "WHEEL,seq=21,name=FL,dir=FWD")
        self.assertEqual(wheel_command_body("RR", -10, 22), "WHEEL,seq=22,name=RR,dir=BACK")
        self.assertEqual(wheel_command_body("RL", 0, 23), "WHEEL,seq=23,name=RL,dir=STOP")


if __name__ == "__main__":
    unittest.main()
