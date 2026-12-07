"""B4 Issue #97 contract regression tests.

수신 만료 기준을 완화하지 않고, 계약에서 요구한 CLOCK_BOOTTIME을 쓰는지
소스 수준에서 확인한다. 실제 저 RTF Gazebo 재현은 별도 성능·합의 시험이다.
"""

from pathlib import Path
import unittest


SOURCE = (Path(__file__).resolve().parents[2] / "src" / "ax_safety" /
          "ax_safety" / "b4" / "b4_risk_node.py")


class B4Issue97RegressionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.source = SOURCE.read_text(encoding="utf-8")

    def test_receive_freshness_uses_contract_boottime(self):
        self.assertIn("time.clock_gettime(time.CLOCK_BOOTTIME)", self.source)
        self.assertIn("boottime_seconds() - received", self.source)
        self.assertNotIn("time.monotonic() - received", self.source)

    def test_sensor_ttl_and_fail_closed_path_are_unchanged(self):
        self.assertIn("p('sensor_stale_s', 0.25)", self.source)
        self.assertIn("self.sensor_ttl", self.source)
        self.assertIn("assess_risk", self.source)


if __name__ == "__main__":
    unittest.main()
