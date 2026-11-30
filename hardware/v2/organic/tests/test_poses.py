from organic.poses import edit_pose

SRC = ("inline void runAPose() {\r\n  setServoAngle(R4, 80); setServoAngle(R3, 170);\r\n}\r\n"
       "inline void runBPose() {\r\n  setServoAngle(R4, 80);\r\n}\r\n")


def test_edit_only_inside_function_and_keep_crlf():
    out = edit_pose(SRC, "runAPose", [("R4", 80, 20)])
    assert "runAPose() {\r\n  setServoAngle(R4, 20);" in out
    assert "runBPose() {\r\n  setServoAngle(R4, 80);" in out
    assert out.count("\r\n") == SRC.count("\r\n")


def test_edit_missing_angle_is_an_error():
    import pytest
    with pytest.raises(ValueError, match="R2"):
        edit_pose(SRC, "runAPose", [("R2", 45, 30)])
