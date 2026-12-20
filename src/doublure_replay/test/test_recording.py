"""Finding the command of an instant."""

from doublure_replay.recording import last_before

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
