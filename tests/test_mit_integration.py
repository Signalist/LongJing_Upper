"""Wire compatibility against the user's actual DM_CAN.py; no serial hardware opened."""
import importlib.util
import pathlib
import subprocess
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
REFERENCE = ROOT.parents[1] / "cool_robot_arm/cool_robot_arm/devices/DM_CAN.py"


class FakeSerial:
    is_open = False
    def __init__(self): self.sent = b""; self.pending = b""
    def open(self): self.is_open = True
    def close(self): self.is_open = False
    def write(self, data): self.sent = data
    def read_all(self):
        data, self.pending = self.pending, b""
        return data


@unittest.skipUnless(REFERENCE.is_file(), "External DM_CAN.py reference is absent")
class MitIntegrationTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        spec = importlib.util.spec_from_file_location("damiao_reference", REFERENCE)
        cls.dm = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(cls.dm)
        directory = tempfile.TemporaryDirectory()
        cls.addClassCleanup(directory.cleanup)
        cls.codec = pathlib.Path(directory.name) / "mit_protocol_test.exe"
        subprocess.run(["g++", "-std=c++11", "-Wall", "-Wextra", "-Werror",
                        str(ROOT / "tests/mit_protocol_test.cpp"), "-o", str(cls.codec)],
                       check=True, capture_output=True)

    def test_actual_host_commands_and_feedback(self):
        for slave, master in ((4, 0x14), (5, 0x15)):
            port = FakeSerial()
            mc = self.dm.MotorControl(port)
            motor = self.dm.Motor(self.dm.DM_Motor_Type.DM4310, slave, master)
            mc.addMotor(motor)
            for kp, kd, q, v, tau in ((8, 2, 1.234, -.75, .01), (0, 0, 0, 0, 0), (500, 5, 12.5, 30, 10), (0, 0, -12.5, -30, -10)):
                mc.controlMIT(motor, kp, kd, q, v, tau)
                self.assertEqual(int.from_bytes(port.sent[13:17], "little"), slave)
                decoded, feedback = subprocess.check_output([str(self.codec), port.sent[21:29].hex()], text=True).strip().splitlines()
                p1, v1, kp1, kd1, tau1 = map(float, decoded.split())
                for expected, actual, delta in ((q,p1,.001), (v,v1,.016), (kp,kp1,.123), (kd,kd1,.0013), (tau,tau1,.005)):
                    self.assertAlmostEqual(expected, actual, delta=delta)
                data = bytearray.fromhex(feedback)
                data[0] = 0x10 | slave
                port.pending = bytes([0xaa, 0x11, 8]) + master.to_bytes(4, "little") + data + bytes([0x55])
                mc.recv()
                self.assertTrue(motor.hasFeedback())
                self.assertAlmostEqual(motor.getPosition(), q, delta=.002)
                self.assertAlmostEqual(motor.getVelocity(), v, delta=.032)
                self.assertAlmostEqual(motor.getTorque(), tau, delta=.01)


if __name__ == "__main__": unittest.main()
