"""Offscreen operator workflows. Never launch processes or send robot commands."""

import time
from unittest.mock import Mock

from PyQt5.QtCore import Qt
from PyQt5.QtTest import QTest
from PyQt5.QtWidgets import QApplication
import pytest
import rclpy

from amr_robot import run_gui


@pytest.fixture
def window(monkeypatch):
    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'OFF')
    monkeypatch.delenv('ROS_STATIC_PEERS', raising=False)
    monkeypatch.setattr(run_gui, '_load_saved_pi_host', lambda: 'test@localhost')
    monkeypatch.setattr(run_gui, '_save_pi_host', Mock())
    app = QApplication.instance() or QApplication([])
    rclpy.init()
    node = run_gui.RunMonitorNode()
    node.publish_estop = Mock()
    node.set_teleop_armed = Mock()
    monkeypatch.setattr(run_gui.subprocess, 'Popen', Mock())
    monkeypatch.setattr(run_gui.threading, 'Thread', Mock())
    win = run_gui.RunMonitorWindow(node)
    win.ui_timer.stop()
    win.resize(1280, 700)
    win.show()
    app.processEvents()
    try:
        yield win
    finally:
        win.active_proc = None
        win.close()
        win.deleteLater()
        node.destroy_node()
        rclpy.shutdown()


def test_presets_restore_custom_speeds_and_track(window):
    assert window.height() == 700
    assert not window.btn_go.visibleRegion().isEmpty()
    for (task, mode, length, lane, detect, clear), button in window.preset_buttons.items():
        button.click()
        window.spn_v_cruise.setValue(0.62)
        assert not any(b.isChecked() for b in window.preset_buttons.values())
        button.click()
        window._refresh_ui()
        assert button.isChecked()
        assert window.spn_v_cruise.value() == (0.80 if mode == 'fast' else 0.55)
        assert window.track_canvas.two_lanes == bool(task)
        assert window.track_canvas.track_length_m == length
        assert window.cmb_lane.currentData() == lane
        assert (window.spn_det.value(), window.spn_clr.value()) == (detect, clear)


def test_switching_to_race_disarms_manual_drive(window):
    window.controls.setCurrentIndex(1)
    assert window.map_stack.currentWidget() is window.manual_map_canvas
    assert not window.race_summary.isVisible()
    window.chk_arm_teleop.click()
    assert all(b.isEnabled() for b in window.teleop_btns)
    window.controls.setCurrentIndex(0)
    window.ros_node.set_teleop_armed.assert_called_with(False)
    assert not any(b.isEnabled() for b in window.teleop_btns)
    assert window.map_stack.currentWidget() is window.track_canvas


def test_space_stops_from_editors_and_buttons(window):
    window.cmb_exec.setCurrentIndex(1)
    for widget in (window.spn_dist, window.chk_record_csv, window.btn_go, window.txt_log):
        widget.setFocus()
        window.ros_node.publish_estop.reset_mock()
        QTest.keyClick(widget, Qt.Key_Space)
        window.ros_node.publish_estop.assert_called_once_with(True)
    run_gui.subprocess.Popen.assert_not_called()


@pytest.mark.parametrize('stop', ['trigger_estop', 'stop_active_process'])
def test_stop_cancels_delayed_launch(window, stop):
    window.cmb_exec.setCurrentIndex(1)
    window.toggle_camera_preview()
    window.active_proc.poll.return_value = None
    window.launch_run()
    window._on_proc_done(0)
    assert window._launch_timer.isActive()
    assert not window.btn_go.isEnabled()
    assert window.btn_stop.isEnabled()
    getattr(window, stop)()
    assert not window._launch_timer.isActive()
    window._launch_pending_run()
    assert window._proc_kind == 'none'
    assert window.btn_go.isEnabled()


def test_local_run_and_scorecard(window):
    assert window._zero_dds()
    window.chk_live_video.click()
    assert not window._zero_dds()
    window.chk_zero_dds.click()
    assert not window.chk_live_video.isChecked()
    window.cmb_exec.setCurrentIndex(1)
    assert not window._zero_dds()
    assert not window.cmb_pi_host.isVisible()
    window.chk_record_csv.setChecked(False)
    window.launch_run()
    assert not window.cmb_task.isEnabled()
    assert not window.controls.isTabEnabled(1)
    assert window.chk_live_video.isEnabled()
    node = window.ros_node
    node.move_start_wall = time.monotonic() - 10
    node.finish_wall = time.monotonic()
    node.state = 'FINISHED'
    node.reported_s_m = 10.02
    window._refresh_ui()
    window._refresh_ui()
    assert window.tbl_runs.rowCount() == 1
    assert window.tbl_runs.item(0, 9).text() == 'PASS'
    assert window.history.tabText(1) == 'Scorecard (1)'
    window._on_proc_done(0)
    assert window.cmb_task.isEnabled()
    window._clear_scorecard()
    assert window.tbl_runs.rowCount() == 0


@pytest.fixture
def drive(window):
    window.controls.setCurrentIndex(1)
    window.chk_arm_teleop.click()
    node = window.ros_node
    node._teleop_pub = Mock()
    node._teleop_pub.get_subscription_count.return_value = 1
    yield node
    node._teleop_pub = None


def published_turn(node):
    node._periodic_20hz_tick()
    twist = node._teleop_pub.publish.call_args.args[0]
    assert twist.linear.x == 0.0
    return twist.angular.z


@pytest.mark.parametrize('index, label, sign', [(1, 'CCW', 1), (3, 'CW', -1)])
def test_live_rotation_and_stop(window, drive, index, label, sign):
    button = window.teleop_btns[index]
    assert button.text().endswith(label)
    QTest.mousePress(button, Qt.LeftButton)
    assert published_turn(drive) == sign * 2.00
    window.spn_man_w.setValue(0.15)
    assert published_turn(drive) == sign * 0.15
    QTest.mouseRelease(button, Qt.LeftButton)
    assert published_turn(drive) == 0.0

    window.chk_latch_teleop.click()
    button.click()
    window.spn_man_w.setValue(3.50)
    assert published_turn(drive) == sign * 3.50
    window.spn_man_w.setFocus()
    QTest.keyClick(window.spn_man_w, Qt.Key_X)
    window.spn_man_w.setValue(1.00)
    assert published_turn(drive) == 0.0


def test_keyboard_turn_and_feedback(window, drive):
    for key, sign in ((Qt.Key_A, 1), (Qt.Key_D, -1), (Qt.Key_Left, 1), (Qt.Key_Right, -1)):
        window.chk_arm_teleop.setFocus()
        QTest.keyPress(window.chk_arm_teleop, key)
        assert window.controls.currentIndex() == 1
        assert window.chk_arm_teleop.isChecked()
        assert published_turn(drive) == sign * window.spn_man_w.value()
        window.spn_man_w.stepUp()
        assert published_turn(drive) == sign * window.spn_man_w.value()
        QTest.keyRelease(window.chk_arm_teleop, key)
        assert published_turn(drive) == 0.0
    drive.ekf_w = -0.73
    drive._last_odom_wall = drive._last_ekf_wall = time.monotonic()
    window._refresh_ui()
    assert 'EKF -0.73' in window.lbl_turn_rate.text()
    drive._last_odom_wall -= 1
    window._refresh_ui()
    assert 'No odometry' in window.lbl_turn_rate.text()


def test_turn_spinbox_does_not_block_wasd_and_key_rollover(window, drive):
    # Clicking +/- on Turn focuses spn_man_w; A/D must still rotate immediately.
    window.spn_man_w.setFocus()
    QTest.keyPress(window.spn_man_w, Qt.Key_A)
    assert published_turn(drive) == pytest.approx(window.spn_man_w.value())
    # Rolling from A to D and releasing A must continue turning CW instead of stopping.
    QTest.keyPress(window.spn_man_w, Qt.Key_D)
    QTest.keyRelease(window.spn_man_w, Qt.Key_A)
    assert published_turn(drive) == pytest.approx(-window.spn_man_w.value())
    QTest.keyRelease(window.spn_man_w, Qt.Key_D)
    assert published_turn(drive) == 0.0
    # Pressing Enter in Turn clears focus so Left/Right arrow keys immediately rotate too.
    QTest.keyClick(window.spn_man_w, Qt.Key_Return)
    QTest.keyPress(window, Qt.Key_Left)
    assert published_turn(drive) == pytest.approx(window.spn_man_w.value())
    assert window.controls.currentIndex() == 1
    QTest.keyRelease(window, Qt.Key_Left)
    assert published_turn(drive) == 0.0
    # Plain text editors (e.g. Pi workspace) must still accept letters without driving.
    window.txt_pi_ws.setFocus()
    QTest.keyPress(window.txt_pi_ws, Qt.Key_A)
    assert published_turn(drive) == 0.0
    QTest.keyRelease(window.txt_pi_ws, Qt.Key_A)


def test_local_goal_rate_changes_without_resuming_latched_turn(window, drive):
    drive._has_remote_goto_node_locked = Mock(return_value=False)
    drive.set_teleop_cmd(0.0, -0.80)
    ok, _ = drive.start_goto_pose(0, 0, 90, True, True, 0.30, 0.50)
    assert ok
    assert published_turn(drive) == 0.50
    # Rates below Go-To breakaway floor (0.35 rad/s) clamp safely to 0.35.
    window.spn_man_w.setValue(0.15)
    assert published_turn(drive) == 0.35
    drive.ekf_yaw = 1.57
    assert published_turn(drive) == 0.0
    assert published_turn(drive) == 0.0


def test_remote_turn_edits_only_apply_to_current_goal(window, drive):
    import json
    from amr_robot.goto_pose_node import GoToPoseController, GoToPoseNode
    from std_msgs.msg import String

    remote = Mock()
    remote.ctrl = GoToPoseController()
    remote.ctrl.update_odom(0, 0, 0, 0, 0, time.monotonic(), is_ekf=True)
    drive._has_remote_goto_node_locked = Mock(return_value=True)
    drive._send_goto_cmd = Mock()

    def deliver(payload):
        GoToPoseNode._cmd_cb(remote, String(data=json.dumps(payload)))
        return remote.ctrl.step(time.monotonic())[1]

    drive.start_goto_pose(0, 0, -90, True, True, 0.30, 0.50)
    assert deliver(drive._send_goto_cmd.call_args.args[0]) == -0.50
    window.spn_man_w.setValue(0.15)
    edit = drive._send_goto_cmd.call_args.args[0]
    assert deliver(edit) == -0.35
    drive.start_goto_pose(0, 0, 90, True, True, 0.30, 1.25)
    assert deliver(drive._send_goto_cmd.call_args.args[0]) == 1.25
    assert deliver(edit) == 1.25
