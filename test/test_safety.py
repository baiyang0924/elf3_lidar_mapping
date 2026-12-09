import pytest
from elf3_map.safety import Interlock, imu_state

@pytest.mark.parametrize("enable,allow,armed", [(False,"0",False),(True,"0",False),
                                                 (False,"1",False),(True,"1",True)])
def test_interlocks(enable, allow, armed):
    t = [10.]
    s = Interlock(enable, allow, clock=lambda:t[0])
    assert s.armed == armed and s.check()
    s.command("resume")
    for key in ("官方运行","自动控制权","机身稳定","落脚支撑","有效路径","定位"):
        s.update(key, True)
    s.battery(.8, 30.)
    assert not s.check()
    s.command("estop")
    s.command("resume")
    assert s.check()
    s.command("reset")
    assert s.check()
    s.command("resume")
    s.battery(.24, 30.)
    s.battery(.8, 30.)
    assert s.check()
    s.command("reset")
    s.command("resume")
    assert not s.check()
    t[0] += .51
    assert s.check()

def test_nan_and_vibration():
    assert imu_state([0,0,9.81], [0,0,0]) == (True, True)
    assert not imu_state([0,0,16], [0,0,0])[0]
    s = Interlock(True,"1")
    s.battery(.8, float("nan"))
    assert s.battery_fault
