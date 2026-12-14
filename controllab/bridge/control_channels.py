"""Configurable control channels (ADR-0118 step A): load, check, negotiate. No control law and no transport.

Nothing here names a vehicle, a channel or a count of channels: they come from the quantity dictionary and the
channel table. A check reports every problem at once as (path, message); callers never get a half-valid table.
"""
import hashlib
import json
import math
import re

TABLE_SCHEMA = 'oceansim.control-channels/1'
DICTIONARY_SCHEMA = 'oceansim.control-quantities/1'
CAPABILITY = 'control-channels.v1'
AXES = ('Fx', 'Fy', 'Fz', 'Mx', 'My', 'Mz')
OUTPUT_KINDS = ('wrench',)
MODES = ('off', 'open', 'closed')
# Signals the platform already sends to the control program, with the unit of each number. modelTruth is deliberately absent;
# so are altitudeM and rangeM: the platform has no truth to judge them by, and altitude falls while the Fz output grows.
BODY = ('m/s',) * 3 + ('rad/s',) * 3
FEEDBACK = {'measured': {'values': ('m', 'rad', 'rad', 'rad')}, 'navigationInput': {'velocityBody': BODY}}
TRUTH = {'positionNedM': ('m',) * 3, 'eulerRpyRad': ('rad',) * 3, 'velocityBody': BODY}
# The tolerance a quantity of this unit is judged by; turn rates use the angle tolerance, read as degrees per second.
TOLERANCE = {'m': 'depth', 'rad': 'angle', 'm/s': 'speed', 'rad/s': 'angle'}
UNITS = tuple(TOLERANCE)
BOUNDS = ('min', 'max', 'exclusiveMin', 'exclusiveMax')
MAX_CHANNELS, MAX_BYTES = 32, 65536
MAX_HOLD_S = 10     # longest time a closed loop may run on its last real reading
IDENT = re.compile(r'\A[A-Za-z][A-Za-z0-9-]{0,63}\Z')


class ChannelError(ValueError):
    def __init__(self, problems):
        self.problems = problems
        super().__init__('; '.join((path + ': ' if path else '') + message for path, message in problems))


class _Problems(list):
    def add(self, path, message):
        self.append((path, message))

    def shape(self, value, path, required, optional=()):
        if not isinstance(value, dict):
            self.add(path, 'must be an object')
            return False
        for key in required:
            if key not in value:
                self.add(path, 'missing ' + key)
        for key in value:
            if key not in required and key not in optional:
                self.add(path, 'unknown field ' + key)
        return all(key in value for key in required)

    def finish(self):
        if self:
            raise ChannelError(list(self))


def number(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return False
    try:
        return math.isfinite(value)
    except OverflowError:
        return False


def among(value, allowed):
    return isinstance(value, str) and value in allowed


def label(value, limit=64):
    return isinstance(value, str) and 0 < len(value.strip()) <= limit


def ident(value):
    return isinstance(value, str) and bool(IDENT.match(value))


def whole(value, low, high):
    return type(value) is int and low <= value <= high


def unit_of(axis):
    return 'N' if axis.startswith('F') else 'N·m'


def parse(text):
    """Strict JSON: no duplicate keys, no NaN/Infinity, bounded size."""
    def pairs(items):
        out = {}
        for key, value in items:
            if key in out:
                raise ValueError('duplicate key ' + key)
            out[key] = value
        return out

    def constant(name):
        raise ValueError('non-finite number ' + name)
    if not isinstance(text, str) or len(text.encode('utf-8')) > MAX_BYTES:
        raise ChannelError([('', 'document is missing or larger than 64 KiB')])
    try:
        return json.loads(text, object_pairs_hook=pairs, parse_constant=constant)
    except (ValueError, RecursionError) as error:
        raise ChannelError([('', 'invalid JSON: ' + str(error))]) from None


def digest(text):
    """Identity of the text in use. Line endings do not count, so Windows and Linux checkouts agree."""
    return hashlib.sha256(text.replace('\r\n', '\n').encode('utf-8')).hexdigest()


def _bounds(problems, bounds, path, allowed=BOUNDS):
    if not problems.shape(bounds, path, (), allowed):
        return False
    ok = True
    for key, value in bounds.items():
        if key in allowed and not number(value):
            problems.add(path + '.' + key, 'must be a finite number')
            ok = False
    for a, b in (('min', 'exclusiveMin'), ('max', 'exclusiveMax')):
        if a in bounds and b in bounds:
            problems.add(path, a + ' and ' + b + ' exclude each other')
            ok = False
    if ok:
        low, high = bounds.get('min', bounds.get('exclusiveMin')), bounds.get('max', bounds.get('exclusiveMax'))
        strict = 'exclusiveMin' in bounds or 'exclusiveMax' in bounds
        if low is not None and high is not None and (low > high or (strict and low == high)):
            problems.add(path, 'lower bound is above upper bound')
            ok = False
    return ok


def inside(value, bounds):
    return not (('min' in bounds and value < bounds['min']) or ('max' in bounds and value > bounds['max']) or
                ('exclusiveMin' in bounds and value <= bounds['exclusiveMin']) or
                ('exclusiveMax' in bounds and value >= bounds['exclusiveMax']))


def _field(problems, value, path, known, unit):
    if not among(value['field'], known):
        problems.add(path + '.field', 'unknown field')
        return
    units = known[value['field']]
    if not whole(value.get('index'), 0, len(units) - 1):
        problems.add(path + '.index', 'must be a whole number from 0 to ' + str(len(units) - 1))
    elif among(unit, UNITS) and units[value['index']] != unit:
        problems.add(path + '.index', 'this number is in ' + units[value['index']] + ', the quantity is in ' + unit)


def load_dictionary(text):
    doc, problems = parse(text), _Problems()
    if not problems.shape(doc, '', ('schema', 'id', 'title', 'quantities'), ('note',)):
        problems.finish()
    if doc['schema'] != DICTIONARY_SCHEMA:
        problems.add('schema', 'unsupported dictionary version')
    if not ident(doc['id']):
        problems.add('id', 'invalid identifier')
    if not isinstance(doc['quantities'], list) or not doc['quantities']:
        problems.add('quantities', 'must be a non-empty list')
        problems.finish()
    seen = set()
    for i, q in enumerate(doc['quantities']):
        path = f'quantities[{i}]'
        if not problems.shape(q, path, ('id', 'name', 'unit', 'angular', 'display', 'range', 'feedback', 'truth', 'tolerance')):
            continue
        if not ident(q['id']):
            problems.add(path + '.id', 'invalid identifier')
        elif q['id'] in seen:
            problems.add(path + '.id', 'duplicate quantity ' + q['id'])
        else:
            seen.add(q['id'])
        if not label(q['name']):
            problems.add(path + '.name', 'must be 1 to 64 characters')
        if not among(q['unit'], UNITS):
            problems.add(path + '.unit', 'must be one of ' + ', '.join(UNITS))
        if type(q['angular']) is not bool:
            problems.add(path + '.angular', 'must be true or false')
        elif q['angular'] and q['unit'] != 'rad':
            problems.add(path + '.angular', 'an angular quantity uses rad')
        if problems.shape(q['display'], path + '.display', ('unit', 'scale')):
            if not label(q['display']['unit'], 16):
                problems.add(path + '.display.unit', 'must be 1 to 16 characters')
            if not number(q['display']['scale']) or q['display']['scale'] <= 0:
                problems.add(path + '.display.scale', 'must be a positive number')
        _bounds(problems, q['range'], path + '.range')
        if problems.shape(q['feedback'], path + '.feedback', ('source', 'field'), ('index',)):
            if not among(q['feedback']['source'], FEEDBACK):
                problems.add(path + '.feedback.source', 'must be one of ' + ', '.join(FEEDBACK) + ' (physical truth is never feedback)')
            else:
                _field(problems, q['feedback'], path + '.feedback', FEEDBACK[q['feedback']['source']], q['unit'])
        if problems.shape(q['truth'], path + '.truth', ('field',), ('index', 'offset')):
            _field(problems, q['truth'], path + '.truth', TRUTH, q['unit'])
            if q['truth'].get('offset', 'originDepthM') != 'originDepthM':
                problems.add(path + '.truth.offset', 'unknown offset')
        if among(q['unit'], UNITS) and q['tolerance'] != TOLERANCE[q['unit']]:
            problems.add(path + '.tolerance', 'a quantity in ' + q['unit'] + ' uses the ' + TOLERANCE[q['unit']] + ' tolerance')
    problems.finish()
    return doc


def _allowed(value, quantity, closed):
    """A closed-loop target must satisfy the dictionary's range and the table's own limits."""
    return inside(value, quantity['range']) and inside(value, {k: closed[k] for k in ('min', 'max') if k in closed})


def load_table(text, dictionary):
    doc, problems = parse(text), _Problems()
    if not problems.shape(doc, '', ('schema', 'id', 'name', 'quantities', 'channels'), ('note',)):
        problems.finish()
    if doc['schema'] != TABLE_SCHEMA:
        problems.add('schema', 'unsupported table version')
    if not ident(doc['id']):
        problems.add('id', 'invalid identifier')
    if not label(doc['name']):
        problems.add('name', 'must be 1 to 64 characters')
    if doc['quantities'] != dictionary['id']:
        problems.add('quantities', 'table was written for another dictionary, this one is ' + dictionary['id'])
    if not isinstance(doc['channels'], list) or not 1 <= len(doc['channels']) <= MAX_CHANNELS:
        problems.add('channels', f'must list 1 to {MAX_CHANNELS} channels')
        problems.finish()
    quantities = {q['id']: q for q in dictionary['quantities']}
    seen, names, busy = set(), set(), {}
    for i, c in enumerate(doc['channels']):
        path = f'channels[{i}]'
        if not problems.shape(c, path, ('id', 'name', 'output', 'open', 'closed', 'default')):
            continue
        if not ident(c['id']):
            problems.add(path + '.id', 'invalid identifier')
        elif c['id'] in seen:
            problems.add(path + '.id', 'duplicate channel ' + c['id'])
        else:
            seen.add(c['id'])
        if not label(c['name']):
            problems.add(path + '.name', 'must be 1 to 64 characters')
        elif c['name'] in names:
            problems.add(path + '.name', 'duplicate name ' + c['name'])
        else:
            names.add(c['name'])
        axis = None
        if problems.shape(c['output'], path + '.output', ('kind', 'axis')):
            if not among(c['output']['kind'], OUTPUT_KINDS):
                problems.add(path + '.output.kind', 'unsupported output kind')
            elif not among(c['output']['axis'], AXES):
                problems.add(path + '.output.axis', 'must be one of ' + ', '.join(AXES))
            else:
                axis = c['output']['axis']
        if type(c['open']) is not bool:
            problems.add(path + '.open', 'must be true or false')
        closed, quantity = c['closed'], None
        if closed is not None and problems.shape(closed, path + '.closed', ('quantity',), ('min', 'max', 'maxHoldS')):
            if 'maxHoldS' in closed and not (number(closed['maxHoldS']) and 0 <= closed['maxHoldS'] <= MAX_HOLD_S):
                problems.add(path + '.closed.maxHoldS', f'must be 0 to {MAX_HOLD_S} seconds')
            if not among(closed['quantity'], quantities):
                problems.add(path + '.closed.quantity', 'not in the dictionary')
            if _bounds(problems, {k: closed[k] for k in ('min', 'max') if k in closed}, path + '.closed', ('min', 'max')):
                quantity = quantities.get(closed['quantity']) if isinstance(closed['quantity'], str) else None
        if c['open'] is False and closed is None:
            problems.add(path, 'channel supports neither open nor closed loop')
        if problems.shape(c['default'], path + '.default', ('mode', 'target')):
            mode, target = c['default']['mode'], c['default']['target']
            if not among(mode, MODES):
                problems.add(path + '.default.mode', 'must be one of ' + ', '.join(MODES))
            elif (mode == 'open' and c['open'] is not True) or (mode == 'closed' and closed is None):
                problems.add(path + '.default.mode', 'channel does not support ' + mode)
            if not number(target):
                problems.add(path + '.default.target', 'must be a finite number')
            elif mode == 'closed' and quantity and not _allowed(target, quantity, closed):
                problems.add(path + '.default.target', 'outside the allowed range')
            if among(mode, ('open', 'closed')) and axis:
                if axis in busy:
                    problems.add(path + '.default.mode', f'{axis} is already used by default channel {busy[axis]}')
                busy.setdefault(axis, c['id'])
    problems.finish()
    return doc


def _measured(feedback, sources, speeds):
    return feedback['source'] in sources and (feedback['field'] != 'velocityBody' or speeds[feedback['index']])


def negotiate(table, dictionary, platform, algorithm):
    """What each channel may do on this connection, with the reason when it may not.

    platform: activeAxes (6 booleans), commandLimits (6 positive numbers), feedback (signal sources), capabilities,
    velocity (6 booleans: speeds this run can ever measure; all when not given).
    algorithm: quantities it can close a loop on; optionally the channel ids it has parameters for, and the axis an
    original algorithm is bound to for each quantity.
    `blocked` lists defaults that cannot be honoured; the caller must not connect until the user decides.
    """
    problems = _Problems()
    axes, limits = platform.get('activeAxes'), platform.get('commandLimits')
    if not isinstance(axes, list) or len(axes) != 6 or any(type(a) is not bool for a in axes):
        problems.add('platform.activeAxes', 'must be six booleans')
    if not isinstance(limits, list) or len(limits) != 6 or any(not number(x) or x <= 0 for x in limits):
        problems.add('platform.commandLimits', 'must be six positive numbers')
    for name, value in (('platform.feedback', platform.get('feedback')), ('platform.capabilities', platform.get('capabilities')),
                        ('algorithm.quantities', algorithm.get('quantities'))):
        if not isinstance(value, (list, tuple, set)):
            problems.add(name, 'must be a list')
    speeds = platform.get('velocity', [True] * 6)
    if not isinstance(speeds, list) or len(speeds) != 6 or any(type(v) is not bool for v in speeds):
        problems.add('platform.velocity', 'must be six booleans')
    problems.finish()
    if CAPABILITY not in platform['capabilities']:
        raise ChannelError([('platform.capabilities', 'this platform does not support channel lists')])
    quantities = {q['id']: q for q in dictionary['quantities']}
    result, blocked = [], []
    for c in table['channels']:
        i = AXES.index(c['output']['axis'])
        row = dict(id=c['id'], open=c['open'], closed=c['closed'] is not None, limit=limits[i], unit=unit_of(AXES[i]),
                   openReason=None, closedReason=None)
        note = None
        if not axes[i]:
            row.update(open=False, closed=False, openReason='axis-inactive', closedReason='axis-inactive')
        else:
            if not c['open']:
                row['openReason'] = 'not-in-table'
            if c['closed'] is None:
                row['closedReason'] = 'not-in-table'
            elif not _measured(quantities[c['closed']['quantity']]['feedback'], platform['feedback'], speeds):
                row.update(closed=False, closedReason='no-feedback')
                # #1806/#1807: the platform says in plain words why a speed is not measured (and where to set it up)
                if quantities[c['closed']['quantity']]['feedback']['field'] == 'velocityBody' and isinstance(platform.get('velocityNote'), str):
                    note = platform['velocityNote']
                    row['closedNote'] = note
            elif (c['closed']['quantity'] not in algorithm['quantities'] or ('channels' in algorithm and c['id'] not in algorithm['channels'])
                  or algorithm.get('axes', {}).get(c['closed']['quantity'], c['output']['axis']) != c['output']['axis']):
                row.update(closed=False, closedReason='algorithm-unsupported')
        mode = c['default']['mode']
        if mode != 'off' and not row[mode]:
            blocked.append(dict(id=c['id'], mode=mode, reason=row[mode + 'Reason'], **({'note': note} if mode == 'closed' and note else {})))
        result.append(row)
    return dict(channels=result, blocked=blocked)


def check_reference(channels, table, dictionary, capability):
    """Targets to adopt: the list of active channels. A channel that is not listed is off."""
    problems = _Problems()
    if not isinstance(channels, list) or len(channels) > MAX_CHANNELS:
        raise ChannelError([('channels', f'must be a list of at most {MAX_CHANNELS}')])
    rows, able = {c['id']: c for c in table['channels']}, {c['id']: c for c in capability['channels']}
    quantities = {q['id']: q for q in dictionary['quantities']}
    seen, busy = set(), {}
    for i, value in enumerate(channels):
        path = f'channels[{i}]'
        if not problems.shape(value, path, ('id', 'mode', 'axis', 'target'), ('quantity',)):
            continue
        if not among(value['id'], rows):
            problems.add(path + '.id', 'not in the channel table')
            continue
        if value['id'] in seen:
            problems.add(path + '.id', 'listed twice')
            continue
        seen.add(value['id'])
        row, mode = rows[value['id']], value['mode']
        axis = row['output']['axis']
        if not among(mode, ('open', 'closed')):
            problems.add(path + '.mode', 'must be open or closed')
            continue
        if value['axis'] != axis:
            problems.add(path + '.axis', 'does not match the table')
        if axis in busy:
            problems.add(path + '.axis', f'{axis} is already controlled by {busy[axis]}')
        busy.setdefault(axis, value['id'])
        if not able[value['id']][mode]:
            problems.add(path + '.mode', f"{mode} unavailable: {able[value['id']][mode + 'Reason']}")
            continue
        if mode == 'open' and 'quantity' in value:
            problems.add(path + '.quantity', 'open loop has no quantity')
        if mode == 'closed' and value.get('quantity') != row['closed']['quantity']:
            problems.add(path + '.quantity', 'does not match the table')
        if not number(value['target']):
            problems.add(path + '.target', 'must be a finite number')
        elif mode == 'open' and abs(value['target']) > able[value['id']]['limit']:
            problems.add(path + '.target', f"exceeds the platform limit {able[value['id']]['limit']} {able[value['id']]['unit']}")
        elif mode == 'closed' and not _allowed(value['target'], quantities[row['closed']['quantity']], row['closed']):
            problems.add(path + '.target', 'outside the allowed range')
    problems.finish()
    return channels


def active(channel, mode, target):
    value = dict(id=channel['id'], mode=mode, axis=channel['output']['axis'], target=target)
    if mode == 'closed':
        value['quantity'] = channel['closed']['quantity']
    return value


def defaults(table):
    """Active defaults as reference channels, in table order."""
    return [active(c, c['default']['mode'], c['default']['target']) for c in table['channels'] if c['default']['mode'] != 'off']


CHANNEL_ALGORITHM = 'oceansim-channel-pid-v1'
GUIDANCE_KINDS = ('depth-pitch', 'los-path')      # W15 (D26): the two guidance kinds moved to channel lists


class FeedbackLost(Exception):
    """Closed channels whose reading is older than allowed. Nothing was computed; the user must decide."""

    def __init__(self, channels):
        super().__init__('feedback lost: ' + ', '.join(c['id'] for c in channels))
        self.channels = channels


class ChannelSession:
    """One connection's channel list: negotiation, adopted targets, and what the algorithm receives each step."""

    def __init__(self, table_text, dictionary_text, channels, guidance=None):
        self.dictionary = load_dictionary(dictionary_text)
        # W15: depth-pitch or los-path guidance; the runtime checks the fields and claims the channels it drives
        if guidance is not None and (not isinstance(guidance, dict) or guidance.get('kind') not in GUIDANCE_KINDS):
            raise ChannelError([('guidance.kind', 'only depth-pitch and los-path run on a channel list')])
        self.guidance = None if guidance is None else json.loads(json.dumps(guidance, allow_nan=False))
        self.guidance_reference = None      # W15-2: {revision, surgeSpeedMps?, targetDepthM?, waypointsNeM?} changed while running
        self.table = load_table(table_text, self.dictionary)
        self.texts = dict(table=table_text, dictionary=dictionary_text)
        self.digests = dict(tableId=self.table['id'], tableSha256=digest(table_text),
                            dictionaryId=self.dictionary['id'], dictionarySha256=digest(dictionary_text))
        self.quantities = {q['id']: q for q in self.dictionary['quantities']}
        self.rows = {c['id']: c for c in self.table['channels']}
        self.wanted = json.loads(json.dumps(channels, allow_nan=False))
        self.capability = self.platform = self.active = None
        self.last, self.held = {}, []      # channel -> (value, time) of its last real reading; channels running on it now
        self.revision, self.command_id = 0, None

    def prepare(self, setup, context, algorithm):
        """Platform facts from control.setup. Returns what the algorithm process needs to configure."""
        if CAPABILITY not in setup.get('capabilities', []):
            raise ChannelError([('platform.capabilities', 'this platform does not support channel lists')])
        pinned = context.get('controlQuantities') or {}
        if pinned.get('id') != self.digests['dictionaryId'] or pinned.get('sha256') != self.digests['dictionarySha256']:
            raise ChannelError([('dictionary', 'the platform run froze a different control quantity dictionary')])
        velocity = context.get('velocityFeedback')
        if not isinstance(velocity, dict) or velocity.get('source') not in ('truth', 'estimation'):
            raise ChannelError([('platform.velocityFeedback', 'this platform does not say which speeds it measures')])
        self.platform = dict(velocity=velocity.get('components'), activeAxes=context.get('activeAxes'), commandLimits=setup['commandLimits'], capabilities=list(setup['capabilities']),
                             feedback=['measured'] + (['navigationInput'] if 'navigation-input.v1' in setup['capabilities'] else []))
        # #1806/#1807: plain-language reasons from the platform (absent from older platforms)
        if isinstance(velocity.get('note'), str):
            self.platform['velocityNote'] = velocity['note']
        if isinstance(context.get('positionNote'), str):
            self.platform['positionNote'] = context['positionNote']
            # path following steers on the position; a formal run without a position estimate has none (zeros that are not a reading)
            if self.guidance is not None and self.guidance['kind'] == 'los-path':
                raise ChannelError([('guidance', context['positionNote'])])
        if algorithm.get('id') != CHANNEL_ALGORITHM:      # W16 (D28): the original four-channel algorithms are gone
            raise ChannelError([('algorithm', 'only the channel PID algorithm runs a channel list')])
        # Channels whose algorithm parameters are missing stay in the plan; the runtime reports which ones it can close.
        plan = dict(channels=[dict(id=c['id'], axis=AXES.index(c['output']['axis']), quantity=c['closed']['quantity'],
                                   angular=self.quantities[c['closed']['quantity']]['angular']) for c in self.table['channels'] if c['closed'] is not None])
        if self.guidance is not None:
            plan['guidance'] = self.guidance
        return plan

    def configured(self, result):
        if self.guidance is not None and ('channel-guidance.v1' not in result.get('capabilities', []) or result.get('navigation', {}).get('kind') != self.guidance['kind']):
            raise ChannelError([('guidance', 'the control runtime did not confirm the guidance; refusing to run without it')])
        algorithm = dict(quantities=list(self.quantities), channels=list(result.get('closableChannels', [])))
        self.capability = negotiate(self.table, self.dictionary, self.platform, algorithm)
        self.active = check_reference(self.wanted, self.table, self.dictionary, self.capability)
        self.check_guided(self.active)

    def set_guidance_reference(self, value, command_id):
        """A new speed, depth or route for the running guidance. Checked here; the runtime checks again and applies it once."""
        if self.guidance is None:
            raise ChannelError([('guidance', 'this run has no guidance on its channel list')])
        problems = _Problems()
        if not isinstance(value, dict) or not value or any(k not in ('surgeSpeedMps', 'targetDepthM', 'waypointsNeM') for k in value):
            problems.add('reference', 'give surgeSpeedMps, targetDepthM or waypointsNeM')
        else:
            if 'surgeSpeedMps' in value and not (number(value['surgeSpeedMps']) and value['surgeSpeedMps'] > 0):
                problems.add('reference.surgeSpeedMps', 'must be a positive number')
            keeps_depth = self.guidance['kind'] == 'depth-pitch' or self.guidance.get('depthKeeping') is True
            if 'targetDepthM' in value and not (keeps_depth and number(value['targetDepthM']) and value['targetDepthM'] >= 0):
                problems.add('reference.targetDepthM', 'needs a guidance that keeps a depth, and a depth that is not negative')
            if 'waypointsNeM' in value:
                points = value['waypointsNeM']
                radius = self.guidance.get('acceptanceM', 0)
                if self.guidance['kind'] != 'los-path' or not isinstance(points, list) or not 2 <= len(points) <= 256 or any(
                        not isinstance(p, list) or len(p) != 2 or not all(number(x) for x in p) for p in points):
                    problems.add('reference.waypointsNeM', 'needs los-path and 2 to 256 [north, east] points')
                elif any(math.hypot(b[0] - a[0], b[1] - a[1]) <= 2 * radius for a, b in zip(points, points[1:])):
                    problems.add('reference.waypointsNeM', 'every segment must be longer than twice the acceptance radius')
        problems.finish()
        revision = 1 if self.guidance_reference is None else self.guidance_reference['revision'] + 1
        # The channel record (applicationReference v2) is not touched: the guidance reference travels in the runtime's own diagnostics.
        self.guidance_reference = dict(revision=revision, **json.loads(json.dumps(value, allow_nan=False)))
        return self.guidance_reference

    def check_guided(self, active):
        """W15: channels the guidance drives must be closed loop; a closed depth channel would fight the pitch law."""
        if self.guidance is None:
            return
        closed = {v['quantity'] for v in active if v['mode'] == 'closed'}
        keeps_depth = self.guidance['kind'] == 'depth-pitch' or self.guidance.get('depthKeeping') is True
        wanted = ['surgeSpeed'] + (['pitch'] if keeps_depth else []) + (['heading'] if self.guidance['kind'] == 'los-path' else [])
        problems = [('channels', f'the guidance drives {q}; its channel must be closed loop') for q in wanted if q not in closed]
        if keeps_depth and 'depth' in closed:
            problems.append(('channels', 'the pitch keeps the depth; the depth channel must not be closed loop'))
        if problems:
            raise ChannelError(problems)

    def refused(self):
        able = {c['id']: c for c in self.capability['channels']}
        rows = [w for w in self.wanted if isinstance(w, dict) and w.get('id') in able and w.get('mode') in ('open', 'closed')]
        return [dict(id=w['id'], mode=w['mode'], reason=able[w['id']][w['mode'] + 'Reason']) for w in rows if not able[w['id']][w['mode']]] + [
            dict(id=w['id'], mode='open', reason='over-limit') for w in rows
            if w['mode'] == 'open' and able[w['id']]['open'] and number(w.get('target')) and abs(w['target']) > able[w['id']]['limit']]

    def adopt(self, channels, command_id):
        value = json.loads(json.dumps(channels, allow_nan=False))
        active = check_reference(value, self.table, self.dictionary, self.capability)
        self.check_guided(active)
        self.active = active
        self.revision, self.command_id = self.revision + 1, command_id

    def signal(self, row, packet):
        feedback = self.quantities[row['closed']['quantity']]['feedback']
        source = {'values': packet['measured']} if feedback['source'] == 'measured' else json.loads(packet.get('navigationInputJson') or '{}')
        value = source.get(feedback['field'])
        if feedback['source'] == 'measured':
            # ADR-0131: in a formal run measured comes from the installed devices; measuredValid says which are valid this step
            # (absent: an ideal-debug run or an older platform, all valid). An invalid value is a missing reading, never 0.
            valid = (packet.get('measuredValid') or {}).get('values') or []
            if valid and (len(valid) != 4 or not valid[feedback.get('index', 0)]):
                return None
        if feedback['field'] == 'velocityBody':
            valid = source.get('velocityValid')
            if not isinstance(valid, list) or len(valid) != 6 or any(type(v) is not bool for v in valid):
                raise ChannelError([('feedback', 'the platform does not say which speeds are measured')])
            if not valid[feedback['index']]:
                return None
        if 'index' in feedback and isinstance(value, list) and len(value) > feedback['index']:
            value = value[feedback['index']]
        return float(value) if number(value) else None

    def reading(self, row, packet, lost):
        """The real reading, or the last one while it is young enough. Never zero, never truth."""
        now, value = packet.get('timeS', 0), self.signal(row, packet)
        if value is not None:
            self.last[row['id']] = (value, now)
            return value
        before = self.last.get(row['id'])
        age = None if before is None else now - before[1]
        if age is None or age > row['closed'].get('maxHoldS', 0) + 1e-9:
            lost.append(dict(id=row['id'], seconds=age))
            return None
        self.held.append(dict(id=row['id'], seconds=age))
        return before[0]

    def apply(self, frame, packet):
        """Open channels add to the platform's base force; closed channels go to the algorithm."""
        command = frame['command']
        command['force'] = list(command['force'])
        command['controlMask'], command['targets'] = 0, [0.0] * 4
        closed, lost, self.held = [], [], []
        for row in self.rows.values():      # remember open channels too, so closing the loop starts from a real age
            if row['closed'] is not None:
                value = self.signal(row, packet)
                if value is not None:
                    self.last[row['id']] = (value, packet.get('timeS', 0))
        for value in self.active:
            row = self.rows[value['id']]
            if value['mode'] == 'open':
                command['force'][AXES.index(value['axis'])] += value['target']
            else:
                closed.append(dict(id=value['id'], target=value['target'], signal=self.reading(row, packet, lost)))
        if lost:
            raise FeedbackLost(lost)
        frame['channels'] = closed

    def lost(self, frame, packet):
        try:
            self.apply(frame, packet)
        except FeedbackLost as error:
            return error.channels
        return None

    def record(self, identity):
        """applicationReference version 2 for this step."""
        return dict(schemaVersion=2, policy=identity['policy'], runId=identity['runId'], entityId=identity['entityId'],
                    sourceStep=identity['sourceStep'], inputId=identity['inputId'], channels=self.active,
                    revision=self.revision, commandId=self.command_id, **self.digests)

    def view(self):
        return dict(active=self.active, capability=self.capability, revision=self.revision, commandId=self.command_id,
                    guidance=None if self.guidance is None else self.guidance['kind'], guidanceReference=self.guidance_reference, **self.digests)
