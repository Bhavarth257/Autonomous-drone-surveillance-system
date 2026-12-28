import pytest

from follow_dashboard.voice_commands import VOCABULARY, Command, parse, parse_number


@pytest.mark.parametrize('words, value', [
    ('ten', 10), ('twenty five', 25), ('one hundred twenty', 120), ('one hundred and five', 105),
    ('fifteen point five', 15.5), ('ninety', 90), ('12', 12), ('7.5', 7.5),
])
def test_numbers(words, value):
    assert parse_number(words.split())[0] == value


def test_two_numbers_in_a_row_stop_at_the_first():
    assert parse_number('five ten'.split()) == (5, 1)


@pytest.mark.parametrize('text, action, value, direction', [
    ('take off', 'takeoff', 0, 0),
    ('take off to ten metres', 'takeoff', 10, 0),
    ('takeoff two fifteen', 'takeoff', 15, 0),          # "to" heard as "two"
    ('land', 'land', 0, 0),
    ('land here now', 'land', 0, 0),
    ('go to twenty metres', 'altitude', 20, 0),
    ('go two twenty', 'altitude', 20, 0),
    ('fly at thirty', 'altitude', 30, 0),
    ('climb to forty', 'altitude', 40, 0),
    ('climb five', 'climb', 5, 0),
    ('go up three meters', 'climb', 3, 0),
    ('go down two', 'climb', -2, 0),
    ('descend to eight', 'altitude', 8, 0),
    ('turn right ninety degrees', 'turn', 90, 0),
    ('turn left forty five', 'turn', -45, 0),
    ('turn right for ninety', 'turn', 90, 0),
    ('turn around', 'turn', 180, 0),
    ('rotate left thirty', 'turn', -30, 0),
    ('move forward ten', 'move', 10, 0),
    ('go left five metres', 'move', 5, -90),
    ('fly back twenty', 'move', 20, 180),
    ('right three', 'move', 3, 90),
    ('hold', 'hold', 0, 0),
    ('stop', 'hold', 0, 0),
    ('hover please', 'hold', 0, 0),
    ('resume', 'resume', 0, 0),
    ('follow the person', 'follow', 0, 0),
    ('start following', 'follow', 0, 0),
    ('return home', 'return', 0, 0),
    ('come back', 'return', 0, 0),
    ('go back home', 'return', 0, 0),
    ('start mission', 'start', 0, 0),
    ('confirm', 'confirm', 0, 0),
    ('yes', 'confirm', 0, 0),
    ('cancel', 'cancel', 0, 0),
    ('no', 'cancel', 0, 0),
])
def test_phrases(text, action, value, direction):
    c = parse(text)
    assert c is not None, text
    assert (c.action, c.value, c.direction) == (action, value, direction)


@pytest.mark.parametrize('text', ['', 'hello there', 'turn right', 'turn ninety', 'move forward', 'climb',
                                  'the the the'])
def test_not_commands(text):
    assert parse(text) is None


def test_only_ground_commands_wait_for_confirm():
    assert parse('take off').confirm and parse('land').confirm and parse('start mission').confirm
    for text in ('hold', 'return home', 'turn left ninety', 'go to ten', 'move forward five', 'resume'):
        assert not parse(text).confirm, text


def test_descriptions_read_well():
    assert Command('turn', -45).describe() == 'turn 45° left'
    assert Command('move', 5, direction=-90).describe() == 'move 5 m left'
    assert Command('climb', -2).describe() == 'descend 2 m'


def test_every_word_a_test_phrase_needs_is_in_the_vocabulary():
    for text in ('take off to ten', 'turn right ninety', 'go down two', 'come back', 'start following',
                 'one hundred and five', 'fifteen point five'):
        for word in text.split():
            assert word in VOCABULARY, word
