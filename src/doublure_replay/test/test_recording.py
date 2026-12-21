"""Finding the command of an instant."""

from doublure_replay.recording import car_name, last_before, Recording, TEXTS, wheel_angle
import pytest

MESSAGES = [(1.0, 'a'), (2.0, 'b'), (4.0, 'c')]


def test_between_two_messages():
    assert last_before(MESSAGES, 3.9) == 'b'


def test_exactly_at_a_message():
    assert last_before(MESSAGES, 2.0) == 'b'


def test_before_the_first_message():
    assert last_before(MESSAGES, 0.5) is None


def test_after_the_last_message():
    assert last_before(MESSAGES, 100.0) == 'c'


def test_without_messages():
    assert last_before([], 1.0) is None


def test_car_name():
    assert car_name('<?xml version="1.0"?>\n<robot name="generic">') == 'generic'
    assert car_name('<robot>') is None


def test_wheel_angle():
    from math import cos, sin

    from geometry_msgs.msg import TransformStamped
    from tf2_msgs.msg import TFMessage

    def turned(frame, angle):
        transform = TransformStamped()
        transform.child_frame_id = frame
        transform.transform.rotation.z, transform.transform.rotation.w = (
            sin(angle / 2), cos(angle / 2))
        return transform

    both = TFMessage(transforms=[turned('front_left_steering', 0.22),
                                 turned('front_right_steering', 0.18),
                                 turned('rear_left_wheel', 1.0)])
    assert wheel_angle(both) == pytest.approx(0.2)
    assert wheel_angle(TFMessage(transforms=[turned('rear_left_wheel', 1.0)])) is None


def test_errors():
    from rcl_interfaces.msg import Log

    def said(written, text):
        message = Log(msg=text)
        message.stamp.sec = written
        return 0.0, message

    recording = Recording.__new__(Recording)
    old = [said(100, 'Realistic LiDAR, seed 2697'), said(100, 'Realistic camera, seed 5910')]
    new = [said(300, 'Realistic LiDAR, seed 7'), said(301, 'Realistic camera, seed 7')]
    recording.messages = {TEXTS: old + new + old}  # texts of an earlier run, before and after
    assert recording.errors() == 'ideal:=false, seed 7'
    recording.messages = {TEXTS: [said(300, 'Realistic LiDAR, seed 1'),
                                  said(300, 'Realistic camera, seed 2')]}
    assert recording.errors() == 'ideal:=false, a seed per sensor'
    recording.messages = {TEXTS: old + [said(300, 'Ideal LiDAR')]}
    assert recording.errors() == 'ideal'
    recording.messages = {TEXTS: []}
    assert recording.errors() == ''
