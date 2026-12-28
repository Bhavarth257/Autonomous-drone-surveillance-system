"""
voice_commands.py — turn a spoken (or typed) phrase into a drone command.

  parse('take off to ten metres')  -> Command('takeoff', 10.0, confirm=True)
  parse('turn right ninety')       -> Command('turn', 90.0)
  parse('move left five')          -> Command('move', 5.0, direction=-90.0)

Plain Python, no ROS, so it is unit-tested on its own. VOCABULARY is every
word the parser knows, which the speech recogniser is limited to: a small
vocabulary is what makes offline recognition reliable.

Take off, land and start fly the drone from or to the ground: they wait for
"confirm". Everything else runs at once.
"""
import re
from dataclasses import dataclass

UNITS = {
    'zero': 0, 'oh': 0, 'one': 1, 'two': 2, 'three': 3, 'four': 4, 'five': 5, 'six': 6, 'seven': 7,
    'eight': 8, 'nine': 9, 'ten': 10, 'eleven': 11, 'twelve': 12, 'thirteen': 13, 'fourteen': 14,
    'fifteen': 15, 'sixteen': 16, 'seventeen': 17, 'eighteen': 18, 'nineteen': 19,
}
TENS = {'twenty': 20, 'thirty': 30, 'forty': 40, 'fifty': 50, 'sixty': 60, 'seventy': 70, 'eighty': 80,
        'ninety': 90}
NUMBER_WORDS = set(UNITS) | set(TENS) | {'hundred', 'point', 'a', 'and'}  # 'a hundred'

DIRECTIONS = {'forward': 0.0, 'forwards': 0.0, 'ahead': 0.0, 'right': 90.0, 'back': 180.0,
              'backward': 180.0, 'backwards': 180.0, 'left': -90.0}
FILLER = {'the', 'please', 'drone', 'now', 'by', 'meter', 'meters', 'metre', 'metres', 'degree', 'degrees',
          'of', 'altitude', 'height', 'feet'}

KEYWORDS = {
    'take', 'off', 'takeoff', 'land', 'here', 'return', 'home', 'come', 'go', 'hold', 'stop', 'wait', 'hover',
    'pause', 'resume', 'continue', 'follow', 'following', 'person', 'target', 'him', 'her', 'them', 'start', 'mission', 'turn',
    'rotate', 'yaw', 'around', 'move', 'fly', 'climb', 'ascend', 'rise', 'up', 'descend', 'down', 'lower', 'to',
    'at', 'confirm', 'yes', 'cancel', 'no',
}
VOCABULARY = sorted(KEYWORDS | set(DIRECTIONS) | FILLER | NUMBER_WORDS | {'too', 'for'})

CONFIRM_ACTIONS = ('takeoff', 'land', 'start')


@dataclass
class Command:
    action: str            # takeoff land start altitude climb turn move hold resume follow return confirm cancel
    value: float = 0.0     # metres or degrees (turn: positive right; climb: positive up)
    direction: float = 0.0  # move: degrees from the heading, 0 ahead, 90 right
    confirm: bool = False  # waits for "confirm"

    def describe(self):
        v = f'{self.value:g}'
        return {
            'takeoff': f'take off to {v} m' if self.value else 'take off',
            'land': 'land where it is',
            'start': 'start the mission (take off and go to the person)',
            'altitude': f'go to {v} m altitude',
            'climb': f'climb {v} m' if self.value >= 0 else f'descend {-self.value:g} m',
            'turn': f'turn {abs(self.value):g}° {"right" if self.value >= 0 else "left"}',
            'move': f'move {v} m {direction_name(self.direction)}',
            'hold': 'hold position',
            'resume': 'resume',
            'follow': 'follow the person',
            'return': 'return home and land',
            'confirm': 'confirm',
            'cancel': 'cancel',
        }[self.action]


def direction_name(deg):
    return {0.0: 'forward', 90.0: 'right', 180.0: 'back', -90.0: 'left'}.get(deg, f'{deg:g}°')


def parse_number(words):
    """Leading number in `words` (digits or English words). Returns (value, words used) or (None, 0)."""
    if words and re.fullmatch(r'\d+(\.\d+)?', words[0]):
        return float(words[0]), 1
    total, current, used, seen = 0.0, 0.0, 0, False
    i = 0
    while i < len(words):
        w = words[i]
        if w in UNITS:
            if seen and current % 10 == 0 and current >= 20 and UNITS[w] < 10:
                current += UNITS[w]          # twenty five
            elif seen and current:
                break                        # two numbers in a row: stop at the first
            else:
                current += UNITS[w]
        elif w in TENS:
            if seen and current and current % 100 != 0:
                break
            current += TENS[w]
        elif w == 'hundred' and seen:
            current = (current or 1) * 100
        elif w == 'and' and seen and i + 1 < len(words) and (words[i + 1] in UNITS or words[i + 1] in TENS):
            pass
        elif w == 'point' and seen and i + 1 < len(words) and words[i + 1] in UNITS:
            total = current + UNITS[words[i + 1]] / 10.0
            return total, i + 2
        else:
            break
        seen = seen or w != 'and'
        i += 1
        used = i
    if not seen:
        return None, 0
    return total + current, used


def normalise(text):
    """Lower-case words; 'two'/'too' before a number is 'to' ('go two ten' = 'go to ten')."""
    text = text.lower().replace('take-off', 'takeoff').replace('a hundred', 'one hundred')
    words = re.findall(r"[a-z]+|\d+(?:\.\d+)?", text)
    out = []
    for i, w in enumerate(words):
        nxt = words[i + 1] if i + 1 < len(words) else ''
        if w in ('two', 'too') and (nxt in UNITS or nxt in TENS or re.fullmatch(r'\d+', nxt or '-')):
            w = 'to'
        if w in ('four', 'for') and i > 0 and words[i - 1] in ('turn', 'right', 'left', 'climb', 'descend') \
                and (nxt in UNITS or nxt in TENS):
            continue  # "turn right for ninety"
        out.append(w)
    return [w for w in out if w not in FILLER]


def number_after(words, start):
    """First number at or after words[start], skipping 'to' / 'at'."""
    i = start
    while i < len(words) and words[i] in ('to', 'at', 'by'):
        i += 1
    value, used = parse_number(words[i:])
    return value


def parse(text):
    """A Command, or None if the phrase is not one."""
    w = normalise(text)
    if not w:
        return None
    s = ' '.join(w)
    has = lambda *ks: any(k in w for k in ks)

    if w[0] in ('confirm', 'yes'):
        return Command('confirm')
    if w[0] in ('cancel', 'no'):
        return Command('cancel')
    if 'land' in w:
        return Command('land', confirm=True)
    if 'takeoff' in w or 'take off' in s:
        i = w.index('takeoff') if 'takeoff' in w else w.index('off')
        alt = number_after(w, i + 1)
        return Command('takeoff', alt or 0.0, confirm=True)
    if has('return', 'home') or 'come back' in s:
        return Command('return')
    if has('hold', 'stop', 'wait', 'hover', 'pause'):
        return Command('hold')
    if has('resume', 'continue'):
        return Command('resume')
    if has('follow', 'following'):
        return Command('follow')
    if has('turn', 'rotate', 'yaw'):
        if 'around' in w:
            return Command('turn', 180.0)
        side = -1.0 if 'left' in w else 1.0 if 'right' in w else None
        i = next(i for i, x in enumerate(w) if x in ('turn', 'rotate', 'yaw'))
        deg = number_after(w, i + 1)
        if deg is None:
            j = next((j for j, x in enumerate(w) if x in ('left', 'right')), None)
            deg = number_after(w, j + 1) if j is not None else None
        if side is None or deg is None:
            return None  # "turn" needs a side and an angle
        return Command('turn', side * deg)
    direction = next((DIRECTIONS[x] for x in w if x in DIRECTIONS), None)
    if direction is not None and not has('up', 'down'):
        j = next(j for j, x in enumerate(w) if x in DIRECTIONS)
        dist = number_after(w, j + 1)
        if dist is None:
            return None
        return Command('move', dist, direction=direction)
    up = has('climb', 'ascend', 'rise', 'up')
    down = has('descend', 'down', 'lower')
    if up or down or has('go', 'fly'):
        absolute = 'to' in w or 'at' in w or not (up or down)
        # the last verb: "go up three" counts from "up"
        i = max(i for i, x in enumerate(w) if x in ('climb', 'ascend', 'rise', 'up', 'descend', 'down',
                                                      'lower', 'go', 'fly'))
        value = number_after(w, i + 1)
        if value is None:
            return None
        if absolute:
            return Command('altitude', value)
        return Command('climb', value if up else -value)
    if 'start' in w or 'mission' in w:
        return Command('start', confirm=True)
    return None
