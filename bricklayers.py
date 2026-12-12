#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Original Bricklayers algorithms: Copyright (c) 2025 Roman Tenger.
# Unified implementation derived from https://github.com/TengerTechnologies/Bricklayers
# Distributed WITHOUT ANY WARRANTY; see https://www.gnu.org/licenses/gpl-3.0.html.
"""Experimental composed G-code postprocessor for Linux; Python 3.10+, optional pybgcode."""
from __future__ import annotations

import argparse
import json
from bisect import bisect_left, bisect_right
from dataclasses import dataclass, field, replace
import logging
from collections import defaultdict, deque
from itertools import groupby
from functools import cached_property
import math
import os
from pathlib import Path
import re
import stat
import shutil
import sys
import tempfile
from typing import Iterator, TextIO

LOG = logging.getLogger('bricklayers')
VERSION = '0.6.0'
MODE_ORDER = ('wall-zigzag', 'brick', 'interlocking-perimeters', 'interlocking-infill', 'zaa')
SAWTOOTH_RAMP_LENGTH = .1  # mm, maximum XY length of a discontinuity ramp
STAMP = '; Bricklayers-processed:'
LAYER_STAMP = '; Bricklayers-layer-z:'
PATH_STAMP = '; Bricklayers-path:'
TOP = {'top solid infill', 'top surface', 'ironing'}
SUPPORT = {'support material', 'support material interface', 'support', 'support interface', 'support transition'}
FILLER = {'gap fill', 'gap infill', 'thin wall'}
SETTING = re.compile(r'^;\s*([a-z_]+)\s*=\s*(.*?)\s*$', re.I)
WIDTH_HINT = re.compile(r'^;\s*(?:WIDTH|LINE_WIDTH)\s*:\s*([0-9.]+)', re.I)
EPS = 1e-7
# G-code does not use scientific notation (E is the extrusion axis).
WORD = re.compile(r'([A-Za-z])\s*([+-]?(?:\d+(?:\.\d*)?|\.\d+))')
LAYER = re.compile(r'^;\s*(LAYER_CHANGE|CHANGE_LAYER|LAYER\s*:\s*-?\d+)\s*$', re.I)
FEATURE = re.compile(r'^;\s*(?:TYPE|FEATURE)\s*:\s*(.*?)\s*$', re.I)
HEIGHT = re.compile(r'^;\s*layer_height\s*=\s*([0-9.]+)\s*$', re.I)
THICKNESS_HINT = re.compile(r'^;\s*(?:HEIGHT|LAYER_HEIGHT)\s*:\s*([0-9.]+)\s*$', re.I)
Z_HINT = re.compile(r'^;\s*(?:Z|Z_HEIGHT)\s*:\s*([+-]?[0-9.]+)\s*$', re.I)
END = re.compile(r'^;\s*(?:end gcode|filament end gcode|custom gcode|stop printing object|printing object|start printing object)(?:\b|:)', re.I)
INNER = {'perimeter', 'inner wall', 'internal perimeter'}
OUTER = {'external perimeter', 'outer wall'}
OVERHANG = {'overhang perimeter', 'overhang wall', 'overhang inner wall', 'overhang outer wall', 'internal overhang perimeter', 'external overhang perimeter'}
INFILL = {'internal infill', 'sparse infill'}
SOLID = {'solid infill', 'internal solid infill', 'top solid infill', 'top surface', 'bottom surface', 'bridge infill', 'internal bridge infill'}
MOTION_AXES = frozenset('XYZEF')
DIRECTIONS = {'x': (1, 0), 'y': (0, 1), 'xy': (1, 1), 'negx': (-1, 0), 'negy': (0, -1), 'negxy': (-1, -1)}
WAVES = ('sine', 'triangle', 'trapezoidal', 'sawtooth')


class GCodeError(Exception):
    pass


def close(a, b, tol=EPS):
    return a is not None and b is not None and abs(a - b) <= tol


def fmt(v, digits=6):
    if not math.isfinite(v):
        raise GCodeError('Non-finite generated coordinate')
    s = f'{v:.{digits}f}'.rstrip('0').rstrip('.')
    return '0' if s in ('', '-0') else s


@dataclass(slots=True)
class Command:
    raw: str
    code: str = ''
    args: dict[str, float] = field(default_factory=dict)
    comment: str = ''
    simple: bool = True

    @classmethod
    def parse(cls, raw):
        body, sep, comment = raw.partition(';')
        body = body.strip()
        if not body:
            return cls(raw, comment=comment if sep else '')
        # Parentheses, checksums and line numbers require a different serializer.
        matches = list(WORD.finditer(body))
        if not matches or matches[0].start() != 0:
            return cls(raw, code='?', simple=False)
        first = matches[0]
        letter = first[1].upper()
        number = float(first[2])
        if not math.isfinite(number):
            raise GCodeError('Invalid command number')
        code = letter + (str(int(number)) if number.is_integer() else fmt(number))
        args = {}
        end = first.end()
        simple = letter in 'GMT' and '*' not in body and '(' not in body
        for m in matches[1:]:
            key = m[1].upper()
            if body[end:m.start()].strip() or key in args:
                simple = False
            val = float(m[2])
            if not math.isfinite(val):
                raise GCodeError('Non-finite G-code parameter')
            args[key] = val
            end = m.end()
        if body[end:].strip():
            simple = False
        return cls(raw, code, args, comment if sep else '', simple)


@dataclass(slots=True)
class State:
    x: float | None = None
    y: float | None = None
    z: float | None = None
    e: float = 0.0
    f: float | None = None
    xyz_absolute: bool = True
    e_absolute: bool = True
    klipper_force_relative: bool = False
    tool: int = 0

    def copy_from(self, other):
        (self.x,self.y,self.z,self.e,self.f,self.xyz_absolute,self.e_absolute,
         self.klipper_force_relative,self.tool) = (
         other.x,other.y,other.z,other.e,other.f,other.xyz_absolute,other.e_absolute,
         other.klipper_force_relative,other.tool)

    def changes(self, cmd):
        return cmd.code in ('G90','G91','M82','M83','G92','G28','G0','G1','G2','G3') or cmd.code.startswith('T')

    def apply(self, cmd, flavor):
        c, a = cmd.code, cmd.args
        if c in ('G90', 'G91'):
            self.xyz_absolute = c == 'G90'
            # Marlin clears the override; Klipper M83 forces relative E,
            # while M82 merely releases that override (G91 still means relative).
            if flavor == 'klipper':
                self.e_absolute = self.xyz_absolute and not self.klipper_force_relative
            else:
                self.e_absolute = self.xyz_absolute
        elif c in ('M82', 'M83'):
            if flavor == 'klipper':
                self.klipper_force_relative = c == 'M83'
                self.e_absolute = self.xyz_absolute and not self.klipper_force_relative
            else:
                self.e_absolute = c == 'M82'
        elif c == 'G92':
            for k in 'XYZE':
                if k in a:
                    setattr(self, k.lower(), a[k])
        elif c == 'G28':
            # Homing coordinate depends on the machine. Recover it from later moves.
            body = cmd.raw.split(';', 1)[0].upper()
            axes = [k for k in 'XYZ' if k in body] or list('XYZ')
            for k in axes:
                setattr(self, k.lower(), None)
        elif c in ('G0', 'G1', 'G2', 'G3'):
            for k in 'XYZ':
                if k in a:
                    old = getattr(self, k.lower())
                    value = a[k] if self.xyz_absolute else (old + a[k] if old is not None else None)
                    setattr(self, k.lower(), value)
            if 'E' in a:
                self.e = a['E'] if self.e_absolute else self.e + a['E']
            if 'F' in a:
                self.f = a['F']
        elif c.startswith('T') and c[1:].isdigit():
            self.tool = int(c[1:])


@dataclass(frozen=True, slots=True)
class Arc:
    cx: float
    cy: float
    radius: float
    start: float
    sweep: float

    @property
    def length(self):
        return self.radius * abs(self.sweep)

    def sample(self, a, b, tolerance=.005, max_length=2., maximum=100000):
        # Sagitta bound, independent of the Z component of a helix.
        angle = 2 * math.acos(max(-1., min(1., 1-tolerance/self.radius)))
        step = min(angle, max_length/self.radius, math.pi/2)
        n = max(1, math.ceil(abs(self.sweep)/max(step, 1e-12)))
        if n > maximum:
            raise GCodeError('Excessive arc subdivision')
        for i in range(1, n+1):
            t = i/n
            ang = self.start + self.sweep*t
            yield t, ((b.x,b.y) if i==n else (self.cx+self.radius*math.cos(ang), self.cy+self.radius*math.sin(ang)))


def arc_for(cmd, a, b):
    if cmd.code not in ('G2','G3'):
        return None
    if None in (a.x,a.y,b.x,b.y):
        raise GCodeError('Arc with unknown XY position')
    words=cmd.args
    if not cmd.simple or words.keys()-set('XYZEFIJRP'):
        raise GCodeError('Unsupported arc syntax (only XY plane, I/J or R)')
    cw=cmd.code=='G2'
    def sweep(cx,cy):
        start=math.atan2(a.y-cy,a.x-cx)
        end=math.atan2(b.y-cy,b.x-cx)
        delta=(start-end if cw else end-start)%math.tau
        if delta<1e-10: delta=math.tau
        return start, -delta if cw else delta
    if 'R' in words:
        if 'I' in words or 'J' in words:
            raise GCodeError('Arc has both R and I/J')
        dx,dy=b.x-a.x,b.y-a.y
        d=math.hypot(dx,dy); r=abs(words['R'])
        if d<=EPS or r<d/2-1e-5:
            raise GCodeError('Invalid radius-format arc')
        h=math.sqrt(max(0.,r*r-d*d/4)); mx,my=(a.x+b.x)/2,(a.y+b.y)/2
        candidates=[]
        for sign in (-1,1):
            cx,cy=mx-sign*dy*h/d,my+sign*dx*h/d
            start,delta=sweep(cx,cy)
            candidates.append((cx,cy,start,delta))
        cx,cy,start,delta=(min if words['R']>0 else max)(candidates,key=lambda v:abs(v[3]))
    elif 'I' in words or 'J' in words:
        cx,cy=a.x+words.get('I',0.),a.y+words.get('J',0.)
        r=math.hypot(a.x-cx,a.y-cy)
        if r<=EPS or abs(math.hypot(b.x-cx,b.y-cy)-r)>max(.02,r*.001):
            raise GCodeError('Invalid I/J arc radius')
        start,delta=sweep(cx,cy)
    else:
        raise GCodeError('Arc without centre/radius')
    turns=words.get('P',1.)
    if turns<1 or turns!=int(turns) or turns>100:
        raise GCodeError('Invalid arc turn count')
    delta+=(-1 if cw else 1)*math.tau*(int(turns)-1)
    return Arc(cx,cy,r,start,delta)


@dataclass(slots=True)
class Event:
    cmd: Command
    before: State
    after: State
    feature: str | None
    line: int
    wipe: bool = False
    arc: Arc | None = None

    @property
    def linear(self):
        return self.cmd.code in ('G0', 'G1') and self.cmd.simple

    @property
    def de(self):
        return self.after.e - self.before.e

    @property
    def xylen(self):
        if self.arc is not None:
            return self.arc.length
        a, b = self.before, self.after
        if None in (a.x, a.y, b.x, b.y):
            return 0.0
        return math.hypot(b.x - a.x, b.y - a.y)

    @property
    def deposits(self):
        return (self.linear or self.arc is not None) and self.de > EPS and self.xylen > EPS and 'E' in self.cmd.args

    @property
    def plain(self):
        return self.linear and not (self.cmd.args.keys() - MOTION_AXES)


@dataclass(slots=True)
class LayerInfo:
    index: int
    z: float | None = None
    hint: float | None = None
    height_hint: float | None = None
    height: float | None = None
    deposited: bool = False
    nominal_known: bool = True
    nominal_stamp: float | None = None
    z_min: float = math.inf
    z_max: float = -math.inf


@dataclass(slots=True)
class Metadata:
    layers: list[LayerInfo] = field(default_factory=list)
    configured_height: float | None = None
    height_source: str | None = None
    marker_style: str | None = None
    tools: set[int] = field(default_factory=set)
    settings: dict[str, str] = field(default_factory=dict)
    history: list[dict] = field(default_factory=list)


def read_run(raw):
    try:
        _, payload=raw[len(STAMP):].strip().split(None,1)
        run=json.loads(payload)
        if not isinstance(run,dict) or not isinstance(run.get('modes'),list) or not all(isinstance(m,str) for m in run['modes']):
            return None
        if not set(run['modes']) <= set(MODE_ORDER): return None
        start=run.get('start_layer',1); end=run.get('end_layer')
        if type(start) is not int or (end is not None and type(end) is not int):return None
        run['_excluded']=layer_ranges(run.get('exclude_layers',''))
        return run
    except (ValueError,TypeError,AttributeError):
        return None


def marker_style(raw):
    m = LAYER.match(raw.strip())
    if not m:
        return None
    return 'numeric' if ':' in m[1] else m[1].lower()


def records(src: TextIO, selected_style: str | None = None):
    """Shared lexical/feature stream, without motion snapshots."""
    feature = None
    wiping = False
    style = selected_style
    for n, raw in enumerate(src, 1):
        stripped = raw.strip()
        marker = marker_style(stripped)
        if marker and style is None:
            style = marker
        new_layer = marker is not None and marker == style
        if new_layer:
            feature, wiping = None, False
        m = FEATURE.match(stripped)
        if m:
            feature = m[1].lower().rstrip(',').rstrip()
            if feature in OVERHANG:
                feature = 'overhang'
        elif END.match(stripped):
            feature = None
        if stripped.upper().startswith(';WIPE_START'):
            wiping = True
        elif stripped.upper().startswith(';WIPE_END'):
            wiping = False
        cmd = Command.parse(raw)
        if cmd.code in ('M624', 'M625'):
            feature, wiping = None, False
        yield new_layer, cmd, feature, n, wiping


def parse(src: TextIO, flavor: str | None, *, light=False, selected_style=None):
    """Interpret each command once. Light events and their states are borrowed
    until the next iteration; full events own copy-on-write snapshots."""
    state = State()
    alternate = State() if flavor is None else None
    flavor = flavor or 'marlin'
    previous = State() if light else None
    event = Event(Command(''),state,state,None,0) if light else None
    for new_layer, cmd, feature, n, wiping in records(src, selected_style):
        before = state
        if state.changes(cmd):
            if light:
                previous.copy_from(state)
                before = previous
            else:
                state = replace(state)
            state.apply(cmd, flavor)
        if alternate is not None:
            if cmd.code in ('G90','G91','M82','M83'):
                alternate.apply(cmd,'klipper')
            elif cmd.code in ('G0','G1','G2','G3') and 'E' in cmd.args and state.e_absolute != alternate.e_absolute:
                raise GCodeError(f'Line {n}: ambiguous extrusion semantics without firmware metadata in the input G-code')
        arc = arc_for(cmd,before,state)
        if light:
            event.cmd,event.before,event.after,event.feature,event.line,event.wipe,event.arc = cmd,before,state,feature,n,wiping,arc
        else:
            event = Event(cmd,before,state,feature,n,wiping,arc)
        yield new_layer,event


def scan(src, opts):
    meta = Metadata()
    layer = None
    active = False
    for new_layer, ev in parse(src,opts.gcode_flavor,light=True):
        cmd,feature,line,wiping = ev.cmd,ev.feature,ev.line,ev.wipe
        raw,c = cmd.raw,cmd.code
        state=ev.after; z=ev.before.z; tool=ev.before.tool
        if raw.lstrip().startswith(STAMP):
            run=read_run(raw.lstrip())
            if run is not None:meta.history.append(run)
        setting = SETTING.match(raw.strip())
        if setting:
            meta.settings[setting[1].lower()] = setting[2]
        if new_layer:
            if meta.marker_style is None:
                meta.marker_style = marker_style(raw)
            layer = LayerInfo(len(meta.layers))
            meta.layers.append(layer)
            active = True
        m = HEIGHT.match(raw.strip())
        if m:
            value = float(m[1])
            if math.isfinite(value) and value > 0:
                meta.configured_height = value
                meta.height_source = 'G-code configuration'
        if layer is not None:
            if raw.lstrip().startswith(LAYER_STAMP):
                try:
                    value=float(raw.lstrip()[len(LAYER_STAMP):])
                    if math.isfinite(value):layer.nominal_stamp=value
                except ValueError:pass
            m = Z_HINT.match(raw.strip())
            if m and not layer.deposited:
                layer.hint = float(m[1])
            m = THICKNESS_HINT.match(raw.strip())
            if m and not layer.deposited and layer.height_hint is None:
                layer.height_hint = float(m[1])
        # Reject unsupported constructs rather than partially rewriting their state.
        if c == 'G20':
            raise GCodeError(f'Line {line}: inch units are not supported')
        if c in ('G5','G18','G19','G90.1'):
            raise GCodeError(f'Line {line}: unsupported spline or non-XY/absolute-centre arc')
        if c.startswith('N') or (c in ('G0', 'G1', 'G92') and not cmd.simple):
            raise GCodeError(f'Line {line}: unsupported movement syntax or numbered/checksummed G-code')
        if c in ('G53', 'G54', 'G55', 'G56', 'G57', 'G58', 'G59', 'G68', 'G69', 'M200', 'M605'):
            # M200 D0 explicitly disables volumetric E.
            if not (c == 'M200' and cmd.args.get('D') == 0):
                raise GCodeError(f'Line {line}: unsupported coordinate / extrusion mode: {c}')
        if c in ('G0', 'G1') and cmd.args.keys() - MOTION_AXES:
            raise GCodeError(f'Line {line}: unsupported motion axis')
        if c == 'G92' and not cmd.args:
            raise GCodeError(f'Line {line}: G92 without axes is unsupported')
        if active and c in ('SAVE_GCODE_STATE', 'RESTORE_GCODE_STATE'):
            raise GCodeError(f'Line {line}: saved-state macros are not supported')
        if raw.lstrip().upper().startswith(('SAVE_GCODE_STATE', 'RESTORE_GCODE_STATE', 'SET_GCODE_OFFSET', 'SET_KINEMATIC_POSITION')):
            raise GCodeError(f'Line {line}: unsupported state-changing macro')
        if c.startswith('T') and c[1:].isdigit():
            meta.tools.add(state.tool)
        if layer is not None and feature and not wiping and ev.deposits:
            meta.tools.add(tool)
            if z is None or state.z is None:
                raise GCodeError(f'Line {line}: unknown Z at extrusion')
            # Nominal layer planes and actual 3D deposition are independent.
            if not layer.deposited:
                layer.z = z
                layer.deposited = True
            layer.z_min=min(layer.z_min,z,state.z)
            layer.z_max=max(layer.z_max,z,state.z)
    if not meta.layers or not any(l.deposited for l in meta.layers):
        raise GCodeError('No recognized slicer layer/feature markers with extrusion; input left unchanged')
    if len(meta.tools) > 1:
        raise GCodeError('Multiple tools are not supported in this version')
    printable = [l for l in meta.layers if l.deposited]
    prev = 0.0
    previous_known=True
    for layer in printable:
        mixed=layer.z_max-layer.z_min>.002
        if layer.nominal_stamp is not None:
            layer.z=layer.nominal_stamp
        elif (mixed or meta.history) and layer.hint is not None:
            layer.z=layer.hint
        elif mixed:
            if previous_known and layer.height_hint is not None and layer.height_hint>EPS:
                layer.z=prev+layer.height_hint
            else:
                # Actual coordinates are still usable for spatial indexing;
                # algorithms requiring a nominal plane must pass this layer by.
                layer.nominal_known=False
        elif layer.hint is not None and not close(layer.hint,layer.z,.02):
            LOG.debug('Layer %d: using planar deposition Z %s instead of hint %s',layer.index,layer.z,layer.hint)
        h=layer.z-prev
        if layer.nominal_known and previous_known and h<=EPS:
            raise GCodeError('Non-increasing nominal layer Z; sequential multi-object printing is unsupported')
        if not previous_known and layer.height_hint is None:
            layer.nominal_known=False
        layer.height=(layer.height_hint if layer.height_hint is not None and layer.height_hint>EPS and (not previous_known or prev==0 and layer.height_hint<=h+.005) else h)
        if layer.height<=EPS or not layer.nominal_known:
            layer.height=layer.height_hint or meta.configured_height or .2
        if layer.height<=EPS:layer.height=.2
        prev=layer.z
        previous_known=layer.nominal_known
    if opts.layer_height is not None:
        for l in printable[1:]:
            if l.nominal_known and not close(l.height, opts.layer_height, 0.005):
                raise GCodeError(f'Layer {l.index}: actual height {l.height:.4f} differs from --layer-height')
    # PR #6/#25: use nominal settings as metadata, never as a substitute for
    # actual deposition heights (adaptive layers and first layers can differ).
    env_height = os.environ.get('SLIC3R_LAYER_HEIGHT')
    if env_height is not None:
        try:
            value = positive(env_height)
        except (ValueError, argparse.ArgumentTypeError):
            LOG.warning('Ignoring invalid SLIC3R_LAYER_HEIGHT: %r', env_height)
        else:
            if meta.configured_height is not None and not close(value, meta.configured_height, .005):
                LOG.warning('SLIC3R_LAYER_HEIGHT differs from file configuration; using file and actual Z')
            elif meta.configured_height is None:
                meta.configured_height = value
                meta.height_source = 'SLIC3R_LAYER_HEIGHT'
    if opts.layer_height is not None:
        meta.configured_height = opts.layer_height
        meta.height_source = 'command line'
    if meta.configured_height is not None:
        LOG.debug('Nominal layer height %.6g mm (%s); actual deposition heights used',
                  meta.configured_height, meta.height_source)
        if any(not close(l.height, meta.configured_height, .005) for l in printable[1:]):
            LOG.info('Variable layer heights detected; using actual Z differences')
    if opts.gcode_flavor is None:
        opts.gcode_flavor = 'marlin'
        LOG.debug('No firmware metadata; Marlin and Klipper extrusion semantics agree on this input')
    return meta


def layer_batches(src, opts, meta):
    def indexed():
        index = -1
        for new_layer, ev in parse(src, opts.gcode_flavor, selected_style=meta.marker_style):
            if new_layer:
                index += 1
            yield index, ev
    for index, group in groupby(indexed(), key=lambda item: item[0]):
        yield index, (ev for _, ev in group)


class Writer:
    """Serialize output and maintain its own modal state (including absolute E)."""
    def __init__(self, dst, opts):
        self.dst = dst
        self.opts = opts
        self.state = State()
        self.modified = 0
        self.generated = 0
        self.reordered = 0
        self.pairs = 0
        self.skipped_pairs = 0
        self.at_line_start = True
        self.pending = None
        self.merged = 0
        self.e_residual = 0.0

    def _write(self, raw):
        if not self.at_line_start:
            self.dst.write('\n')
        self.dst.write(raw)
        self.at_line_start = raw.endswith(('\n', '\r'))

    def flush(self):
        if self.pending is not None:
            raw, _, _, _, _, _ = self.pending
            self._write(raw)
            self.pending = None

    def emit(self, raw, cmd=None):
        self.flush()
        self._write(raw)
        self.state.apply(cmd if cmd is not None else Command.parse(raw), self.opts.gcode_flavor)

    def generated_line(self, code, args, comment='', merge=False):
        state = self.state
        before = (state.x, state.y, state.z, state.e)
        old_feed = state.f
        words = {}
        values = {}
        for k, v in args.items():
            text = fmt(v)
            value = float(text)
            if code in ('G0','G1') and k in 'XYZ':
                old = getattr(state, k.lower())
                if (state.xyz_absolute and old == value) or (not state.xyz_absolute and value == 0):
                    continue
            if k == 'F' and value == state.f:
                continue
            words[k], values[k] = text, value
        if not words and not comment:
            return
        raw = code + ''.join(f' {k}{v}' for k,v in words.items())
        if comment:
            raw += ' ;' + comment.rstrip('\r\n')
        raw += '\n'
        # No parsing of generated strings: the exact serialized values drive state.
        state.apply(Command(raw, code, values), self.opts.gcode_flavor)
        after = (state.x, state.y, state.z, state.e)
        # Only absolute XY/E, positive extrusion, exact fixed-point collinearity,
        # no comments or feed changes; never merge across a raw/control command.
        eligible = (merge and not comment and code == 'G1' and state.xyz_absolute
                    and state.e_absolute and old_feed == state.f and 'E' in values
                    and None not in before and None not in after and after[3] > before[3])
        if eligible and self.opts.merge_collinear:
            # Exact decimal-grid deltas, including extrusion as fourth dimension.
            start = tuple(round(v*1000000) for v in before)
            end = tuple(round(v*1000000) for v in after)
            if all(abs(v*1000000-i)<1e-5 for v,i in zip(before+after,start+end)):
                if self.pending is not None:
                    _, pstart, pend, pf, pcode, _ = self.pending
                    u = tuple(b-a for a,b in zip(pstart,pend))
                    v = tuple(b-a for a,b in zip(start,end))
                    if (pend == start and pf == state.f and pcode == code and u[3]>0 and v[3]>0
                            and any(u[:3]) and any(v[:3]) and all(a*v[3]==b*u[3] for a,b in zip(u,v))
                            and math.hypot(end[0]-pstart[0],end[1]-pstart[1]) <= self.opts.max_segment_length*1000000+EPS):
                        merged_words = {k:fmt(end[i]/1000000) for i,k in enumerate('XYZE') if end[i]!=pstart[i]}
                        raw = code + ''.join(f' {k}{v}' for k,v in merged_words.items()) + '\n'
                        self.pending = (raw,pstart,end,state.f,code,None)
                        self.merged += 1
                        return
                self.flush()
                self.pending = (raw,start,end,state.f,code,None)
                self.generated += 1
                return
        self.flush()
        self._write(raw)
        self.generated += 1

    def restore_feed(self, target):
        if target is not None and not close(self.state.f, target):
            self.generated_line('G1', {'F': target})

    def z_to(self, z, feed=None):
        if z is None:
            raise GCodeError('Cannot restore unknown nominal Z')
        if z < -EPS:
            raise GCodeError('Generated negative Z')
        if close(self.state.z, z, 0.000001):
            return
        saved = self.state.f if feed is None else feed
        if saved is None:
            raise GCodeError('Unknown modal feed rate before generated Z move')
        if not self.state.xyz_absolute and self.state.z is None:
            raise GCodeError('Unknown relative Z')
        value = z if self.state.xyz_absolute else z - self.state.z
        self.generated_line('G1', {'Z': value, 'F': self.opts.z_feed})
        self.restore_feed(saved)

    def move(self, ev, *, x=None, y=None, z=None, de=None, feed=None, comment='', code=None):
        args = {}
        for k, target in (('X', x), ('Y', y), ('Z', z)):
            if target is None:
                continue
            old = getattr(self.state, k.lower())
            if not self.state.xyz_absolute and old is None:
                raise GCodeError(f'Unknown relative {k} at line {ev.line}')
            args[k] = target if self.state.xyz_absolute else target - old
        old_e = self.state.e
        if de is not None:
            corrected = de + self.e_residual
            emitted_de = max(0.,corrected) if de>0 else corrected
            args['E'] = old_e + emitted_de if self.state.e_absolute else emitted_de
        if feed is not None and not close(self.state.f, feed):
            args['F'] = feed
        self.generated_line(code or ev.cmd.code, args, comment, merge=de is not None and de>EPS)
        if de is not None:
            self.e_residual = corrected - (self.state.e-old_e)

    def raw(self, ev):
        # Reset the physical Z before returning to unmodified motion/control.
        if ev.before.z is not None and self.state.z is not None and not close(self.state.z, ev.before.z, 0.000001):
            self.z_to(ev.before.z, ev.before.f)
        c = ev.cmd
        if c.code in ('G0', 'G1','G2','G3') and 'E' in c.args and self.state.e_absolute:
            desired = self.state.e + ev.de
            if not close(desired, c.args['E'], 0.0000005):
                a = dict(c.args)
                a['E'] = desired
                self.generated_line(c.code, a, c.comment)
                return
        # Normally unchanged moves retain their original bytes, including comments.
        self.emit(c.raw, c)

def adaptive_wave(kind, start, delta, amplitude, length, opts):
    """Bound continuous-wave chord error; split piecewise-linear corners exactly.

    Sawtooth jumps are replaced by a short linear ramp, as an extrusion move
    cannot represent a mathematical discontinuity. No accuracy claim there.
    """
    max_len = opts.max_segment_length
    n = max(1,math.ceil(length/max_len))
    if n > opts.max_segments:
        raise GCodeError('Excessive wave segmentation')
    # Sine: linear interpolation error <= max|f''| * phase_span**2 / 8.
    if kind == 'sine':
        emitted = 0
        for j in range(n):
            stack = [(j/n,(j+1)/n)]
            while stack:
                left,right = stack.pop()
                u,v = sorted((start+delta*left,start+delta*right))
                bound = max(abs(math.sin(u)),abs(math.sin(v)))
                if math.ceil((u-math.pi/2)/math.pi) <= math.floor((v-math.pi/2)/math.pi):
                    bound = 1.
                if amplitude*bound*(v-u)**2/8 > opts.curve_tolerance:
                    mid = (left+right)/2
                    if mid==left or mid==right or emitted+len(stack)>=opts.max_segments:
                        raise GCodeError('Excessive adaptive wave segmentation')
                    stack.extend(((mid,right),(left,mid)))
                    continue
                emitted += 1
                if emitted > opts.max_segments:
                    raise GCodeError('Excessive adaptive wave segmentation')
                yield right,math.sin(start+delta*right)
        return
    cuts = {j/n:None for j in range(1,n+1)}
    if delta:
        step = {'triangle':math.pi,'trapezoidal':math.pi/2,'sawtooth':math.tau}[kind]
        lo,hi = sorted((start,start+delta))
        first,last = math.ceil(lo/step),math.floor(hi/step)
        if last-first+1 > opts.max_segments:
            raise GCodeError('Excessive wave breakpoints')
        for k in range(first,last+1):
            t = (k*step-start)/delta
            if kind=='sawtooth':
                # At an exact boundary the canonical value is +1. For a
                # descending phase ramp immediately after, ascending before.
                if 0<=t<=1:
                    width = min(SAWTOOTH_RAMP_LENGTH/length, math.tau/(8*abs(delta)))
                    other = t-width if delta>0 else t+width
                    if 0<other<1:
                        cuts[other] = wave(kind,start+delta*other)
                    if 0<t<=1:
                        cuts[t] = 1.
            elif 0<t<1:
                cuts[t] = wave(kind,k*step)
    if len(cuts)>opts.max_segments:
        raise GCodeError('Excessive wave segmentation')
    previous=0.
    ordered=sorted(cuts.items())
    for i,(t,val) in enumerate(ordered):
        if t!=1 and (t-previous<=1e-12 or (i+1<len(ordered) and ordered[i+1][0]-t<=1e-12 and val is None)):
            continue
        yield t,wave(kind,start+delta*t) if val is None else val
        previous=t


def wave(kind, angle):
    if kind == 'sine':
        return math.sin(angle)
    t = (angle / math.tau) % 1
    if kind == 'triangle':
        return -1 + 4*t if t < .5 else 3 - 4*t
    if kind == 'trapezoidal':
        return -1 + 8*t if t < .25 else (1 if t < .5 else (5 - 8*t if t < .75 else -1))
    return 1. if min(t,1-t)<1e-12 else 1 - 2*t


def harmless(ev):
    """Only pure comments and modal feed commands may be inside a wall."""
    return ((not ev.cmd.code and not FEATURE.match(ev.cmd.raw.strip()) and not END.match(ev.cmd.raw.strip())
             and not ev.wipe and not ev.cmd.raw.strip().upper().startswith(';WIPE'))
            or (ev.plain and ev.cmd.args.keys() == {'F'}))


def resample(points, n):
    lengths = [0.0]
    for a, b in zip(points, points[1:]):
        lengths.append(lengths[-1] + math.dist(a, b))
    total = lengths[-1]
    if total <= EPS:
        return []
    out = []
    j = 0
    for i in range(n):
        target = total * i/n
        while j+1 < len(lengths)-1 and lengths[j+1] <= target:
            j += 1
        d = lengths[j+1]-lengths[j]
        t = (target-lengths[j])/d if d > EPS else 0
        a, b = points[j], points[j+1]
        out.append((a[0]+(b[0]-a[0])*t, a[1]+(b[1]-a[1])*t))
    return out


def signed_area(points):
    return sum(a[0]*b[1]-a[1]*b[0] for a,b in zip(points, points[1:]))/2


def bounds(points):
    return (min(p[0] for p in points), min(p[1] for p in points),
            max(p[0] for p in points), max(p[1] for p in points))


def contains_bounds(outer, inner):
    return (outer[0] <= inner[0]+EPS and outer[1] <= inner[1]+EPS and
            outer[2] >= inner[2]-EPS and outer[3] >= inner[3]-EPS)


class SegmentIndex:
    """Sparse XY grid; index long segments through bounded subsegments."""
    def __init__(self,cell):
        self.cell=cell
        self.grid=defaultdict(list)

    def add(self,j,a,b):
        cell=self.cell
        steps=max(1,math.ceil(math.dist(a,b)/cell))
        if steps>100000: raise GCodeError('Excessively long segment for spatial index')
        for k in range(steps):
            t,u=k/steps,(k+1)/steps
            x,y=a[0]+(b[0]-a[0])*t,a[1]+(b[1]-a[1])*t
            X,Y=a[0]+(b[0]-a[0])*u,a[1]+(b[1]-a[1])*u
            for ix in range(math.floor(min(x,X)/cell),math.floor(max(x,X)/cell)+1):
                for iy in range(math.floor(min(y,Y)/cell),math.floor(max(y,Y)/cell)+1):
                    bucket=self.grid[ix,iy]
                    if not bucket or bucket[-1]!=j: bucket.append(j)

    def cells(self,x0,y0,x1,y1):
        seen=set()
        for ix in range(x0,x1+1):
            for iy in range(y0,y1+1):
                for j in self.grid.get((ix,iy),()):
                    if j not in seen:
                        seen.add(j);yield j

    def candidates(self,a,b):
        cell=self.cell
        yield from self.cells(math.floor(min(a[0],b[0])/cell),math.floor(min(a[1],b[1])/cell),
                              math.floor(max(a[0],b[0])/cell),math.floor(max(a[1],b[1])/cell))


class ContourIndex:
    """Index a closed polyline for local geometric pairing (PR #68)."""
    def __init__(self, points, cell):
        self.points = points
        self.cell = cell
        self.edges = []
        self.spatial = SegmentIndex(cell)
        self.rows = defaultdict(list)
        self.length = 0.0
        self.ends = []
        self.projections = {}
        for a,b in zip(points,points[1:]):
            length = math.dist(a,b)
            if length <= EPS:
                continue
            j = len(self.edges)
            self.edges.append((a,b,self.length,length))
            self.length += length
            self.ends.append(self.length)
            self.spatial.add(j,a,b)
            for iy in range(math.floor(min(a[1],b[1])/cell),math.floor(max(a[1],b[1])/cell)+1):
                self.rows[iy].append(j)

    def inside(self,p):
        x,y = p
        inside = False
        for j in self.rows.get(math.floor(y/self.cell),()):
            a,b,_,_ = self.edges[j]
            if (a[1] > y) != (b[1] > y):
                if x < a[0]+(y-a[1])*(b[0]-a[0])/(b[1]-a[1]):
                    inside = not inside
        return inside

    def project(self,p):
        # Wall-local cache: adjacency and zigzag construction reuse vertices.
        if p in self.projections:
            return self.projections[p]
        ix,iy = (math.floor(v/self.cell) for v in p)
        best = None
        for j in sorted(self.spatial.cells(ix-1,iy-1,ix+1,iy+1)):
            a,b,offset,length = self.edges[j]
            d,q,t = project_segment(p,a,b,length*length)
            if best is None or d < best[0]:
                best = (d,q,offset+length*t)
        self.projections[p] = best
        return best


    def between(self,start,end):
        """Original vertices strictly between two unwrapped arc positions."""
        if end <= start+EPS:
            return
        turn = math.floor(start/self.length)
        while turn*self.length < end-EPS:
            offset = turn*self.length
            lo = bisect_right(self.ends,start-offset+EPS)
            hi = bisect_left(self.ends,end-offset-EPS)
            for i in range(lo,hi):
                yield self.edges[i][1]
            turn += 1

    def crosses(self,p,q):
        """Reject connector intersections in its interior, including overlaps."""
        candidates = self.spatial.candidates(p,q)
        dx,dy = q[0]-p[0],q[1]-p[1]
        d2 = dx*dx+dy*dy
        if d2 <= EPS*EPS:
            return False
        for j in candidates:
            a,b,_,length = self.edges[j]
            ex,ey = b[0]-a[0],b[1]-a[1]
            ax,ay = a[0]-p[0],a[1]-p[1]
            det = dx*ey-dy*ex
            if abs(det) <= EPS*math.sqrt(d2)*length:
                if abs(ax*dy-ay*dx) > EPS*math.sqrt(d2):
                    continue
                t0=(ax*dx+ay*dy)/d2
                t1=((b[0]-p[0])*dx+(b[1]-p[1])*dy)/d2
                if min(max(t0,t1),1-EPS) > max(min(t0,t1),EPS):
                    return True
            else:
                t=(ax*ey-ay*ex)/det
                u=(ax*dy-ay*dx)/det
                if EPS < t < 1-EPS and -EPS <= u <= 1+EPS:
                    return True
        return False


@dataclass(slots=True)
class PairedContours:
    a: list
    b: list
    first: ContourIndex
    second: ContourIndex
    a_stations: list
    b_stations: list

    def path(self):
        result = [self.a[0]]
        n = len(self.a)
        for i in range(n):
            points,index,stations = ((self.b,self.second,self.b_stations) if i%2==0
                                     else (self.a,self.first,self.a_stations))
            result.append(points[i])
            j = (i+1)%n
            result.extend(index.between(stations[i],stations[j] if j else stations[0]+index.length))
            result.append(points[j])
        return result


@dataclass(slots=True)
class ContourRelation:
    inner: PrintPath
    outer: PrintPath
    gap: float

    def index(self,outer=True,oriented=False):
        path=self.outer if outer else self.inner
        return path.index(self.gap,outer and oriented and self.inner.area*self.outer.area<0)

    @staticmethod
    def probes(index,points):
        for pt in points:
            yield index.inside(pt),index.project(pt)


def contour_relation(w1,w2,opts):
    if not w1.closed or not w2.closed or min(abs(w1.area),abs(w2.area))<=EPS:
        return None
    inner,outer=(w2,w1) if abs(w1.area)>=abs(w2.area) else (w1,w2)
    if not contains_bounds(outer.bbox,inner.bbox): return None
    return ContourRelation(inner,outer,opts.max_wall_gap)


def wall_adjacency(w1,w2,opts,relation=None):
    if any(e.after.f is None for e in w1.moves+w2.moves): return None
    rel=relation if relation is not None else contour_relation(w1,w2,opts)
    if rel is None: return None
    inner,outer=rel.inner,rel.outer
    swapped=inner is w2
    li,lo=inner.length,outer.length
    if min(li,lo)<=EPS or min(li,lo)/max(li,lo)<.65: return None
    idx=rel.index(oriented=True);rev=rel.index(outer=False)
    # Validate original vertices plus samples along long edges, independently
    # of zigzag pitch. This is cheaper than constructing a replacement path.
    def probes(points):
        for p,q in zip(points,points[1:]):
            count=max(1,math.ceil(math.dist(p,q)/opts.max_wall_gap))
            if count>opts.max_segments:
                raise GCodeError('Excessive adjacency sampling')
            for i in range(count):
                t=i/count
                yield (p[0]+(q[0]-p[0])*t,p[1]+(q[1]-p[1])*t)
    for inside,hit in rel.probes(idx,probes(inner.contour)):
        if not inside or hit is None or not .02<=hit[0]<=opts.max_wall_gap:
            return None
    for inside,hit in rel.probes(rev,probes(idx.points)):
        if inside or hit is None or not .02<=hit[0]<=opts.max_wall_gap:
            return None
    return inner,outer,idx,rev,swapped


def pair_geometry(w1,w2,opts,relation=None):
    adj = wall_adjacency(w1,w2,opts,relation)
    if adj is None:
        return None
    inner,outer,index,reverse,swapped = adj
    li,lo = inner.length,outer.length
    n=max(20,math.ceil(max(li,lo)/opts.zigzag_length))
    n+=n%2
    if n>opts.max_segments:
        raise GCodeError('Excessive zigzag segmentation')
    a=resample(inner.contour,n)
    for pt in resample(index.points,n):
        hit=reverse.project(pt)
        if reverse.inside(pt) or hit is None or not .02<=hit[0]<=opts.max_wall_gap:
            return None
    b,stations=[],[]
    last=first=None
    total=0.
    max_jump=3*opts.zigzag_length+2*opts.max_wall_gap
    for pt in a:
        hit=index.project(pt)
        if hit is None or not .02<=hit[0]<=opts.max_wall_gap or not index.inside(pt):
            return None
        _,qpos,offset=hit
        if index.crosses(pt,qpos) or reverse.crosses(pt,qpos):
            return None
        if first is None:
            first=offset
        if last is not None:
            delta=(offset-last)%lo
            if delta>lo-EPS:
                delta=0.
            if delta>max_jump:
                return None
            total+=delta
        last=offset
        b.append(qpos)
        stations.append(first+total)
    delta=(first-last)%lo
    if delta>max_jump or not close(total+delta,lo,1e-4):
        return None
    inner_stations=[li*i/n for i in range(n)]
    return (PairedContours(b,a,index,reverse,stations,inner_stations) if swapped
            else PairedContours(a,b,reverse,index,inner_stations,stations))


# Geometric layer window and composed transforms. Ideas inspired by GeekDetour
# and corbel (GPL-3.0-or-later); independent Python implementation.
def layer_ranges(text):
    out=[]
    for item in text.split(',') if text.strip() else ():
        m=re.fullmatch(r'\s*(\d+)(?:\s*-\s*(\d+))?\s*',item)
        if not m or int(m[1])<1 or int(m[2] or m[1])<int(m[1]):
            raise ValueError(f'Invalid layer range: {item!r}')
        out.append((int(m[1]),int(m[2] or m[1])))
    return out


def setting_float(meta, names, default):
    for name in names:
        val=meta.settings.get(name,os.environ.get('SLIC3R_'+name.upper(),''))
        match=re.match(r'\s*([0-9]+(?:\.[0-9]+)?|\.[0-9]+)(%?)',val)
        if match:
            x=float(match[1])
            if math.isfinite(x) and x>0 and not match[2]:
                return x
    return default


def width_for(meta,feature,base):
    names = (('external_perimeter_extrusion_width','outer_wall_line_width') if feature in OUTER else
             ('perimeter_extrusion_width','inner_wall_line_width') if feature in INNER else
             ('top_infill_extrusion_width','top_surface_line_width') if feature in TOP else
             ('infill_extrusion_width','sparse_infill_line_width') if feature in INFILL else
             ('solid_infill_extrusion_width','internal_solid_infill_line_width'))
    return setting_float(meta,names,base)


def solid_density(meta):
    names=('fill_density','sparse_infill_density')
    vals=[meta.settings[name] for name in names if name in meta.settings]
    if not vals:
        vals=[os.environ['SLIC3R_'+name.upper()] for name in names if 'SLIC3R_'+name.upper() in os.environ]
    return bool(vals) and all(re.fullmatch(r'\s*100(?:\.0+)?\s*%?\s*',v) for v in vals)


def chord_points(ev, opts, max_length=None):
    if ev.arc:
        yield from ev.arc.sample(ev.before,ev.after,opts.curve_tolerance,
                                 max_length or opts.max_segment_length,opts.max_segments)
    else:
        yield 1.,(ev.after.x,ev.after.y)


@dataclass(frozen=True,slots=True)
class MotionSegment:
    a: tuple
    b: tuple
    za: float | None
    zb: float | None
    t0: float
    t1: float
    de: float


def motion_segments(ev,opts,max_length=None):
    """Chords of linear or circular motion with original progress, Z and E."""
    a=(ev.before.x,ev.before.y); za=ev.before.z; t0=0.;de=ev.de
    for t,b in chord_points(ev,opts,max_length):
        zb=(ev.before.z+(ev.after.z-ev.before.z)*t
            if None not in (ev.before.z,ev.after.z) else ev.after.z)
        yield MotionSegment(a,b,za,zb,t0,t,de*(t-t0))
        a,za,t0=b,zb,t


def project_segment(p,a,b,length_squared=None):
    dx,dy=b[0]-a[0],b[1]-a[1]
    d=dx*dx+dy*dy if length_squared is None else length_squared
    t=max(0.,min(1.,((p[0]-a[0])*dx+(p[1]-a[1])*dy)/d)) if d>EPS*EPS else 0.
    q=(a[0]+t*dx,a[1]+t*dy)
    return math.dist(p,q),q,t


@dataclass(slots=True)
class Bead:
    a: tuple
    b: tuple
    za: float
    zb: float
    width: float
    feature: str | None
    owner: int


class BeadMap:
    """Sparse spatial index of swept bead centrelines, with interpolated Z."""
    def __init__(self,cell):
        self.cell=max(.2,cell)
        self.spatial=SegmentIndex(self.cell)
        self.beads=[]
        self.max_width=0.
        self.max_z=-math.inf

    def add(self,a,b,za,zb,width,feature,owner=-1):
        if None in (*a,*b,za,zb) or math.dist(a,b)<=EPS:
            return
        self.max_width=max(self.max_width,width)
        self.max_z=max(self.max_z,za,zb)
        j=len(self.beads)
        self.beads.append(Bead(a,b,za,zb,width,feature,owner))
        self.spatial.add(j,a,b)

    def near(self,p,radius,features=None,exclude=None):
        x,y=p
        for j in self.spatial.candidates((x-radius,y-radius),(x+radius,y+radius)):
            b=self.beads[j]
            if (features is not None and b.feature not in features) or (exclude is not None and b.owner==exclude): continue
            d,q,t=project_segment(p,b.a,b.b)
            if d<=radius+EPS:
                yield d,q,b.za+(b.zb-b.za)*t,b

    def nearest(self,p,radius,features=None,exclude=None):
        if not self.beads: return None
        r=min(radius,self.cell)
        while True:
            hit=min(self.near(p,r,features,exclude),key=lambda h:h[0],default=None)
            if hit is not None or r>=radius: return hit
            r=min(radius,r*2)

    def covered(self,p,width,features=None):
        return any(d<=max(.03,(width+b.width)*.36) for d,_,_,b in self.near(p,max(width,self.max_width),features))

    def ground(self,p,width):
        # Centreline-nearest support, not a neighbouring wall merely touched by
        # the edge of the nozzle. Include overlapping beads at the same centre.
        hits=[h for h in self.near(p,max(width,self.max_width)) if h[0]<=h[3].width*.5+EPS]
        if not hits: return None
        nearest=min(h[0] for h in hits)
        return max(h[2] for h in hits if h[0]<=nearest+min(.04,width*.1))

    def crest(self,p,radius,nominal=None):
        if nominal is not None and self.max_z<=nominal+.002:return None
        return max((z for d,_,z,b in self.near(p,radius+self.max_width*.5)
                    if d<=radius+b.width*.5 and (nominal is None or z>nominal+.002)),default=None)


@dataclass
class PrintPath:
    start: int
    end: int
    events: list
    feature: str
    width: float
    opts: object
    ordinal: int
    rank: int | None=None
    anchor: bool=False
    component: int | None=None
    widths: dict[int,float]=field(default_factory=dict)
    transformed: bool=False
    nominal: float | None=None

    @cached_property
    def planar(self):
        return self.nominal is not None and all(close(e.before.z,self.nominal,.002) and close(e.after.z,self.nominal,.002) for e in self.moves)

    @property
    def protected(self):
        return self.transformed or not self.planar

    def move_width(self,ev):
        return self.widths.get(ev.line,self.width)

    @cached_property
    def moves(self):
        return [e for e in self.events if e.deposits]

    @cached_property
    def points(self):
        first=self.moves[0].before
        return [(first.x,first.y),*(p for ev in self.moves for _,p in chord_points(ev,self.opts))]

    @cached_property
    def closed(self):
        return len(self.points)>=4 and math.dist(self.points[0],self.points[-1])<=max(.02,self.width*.8)

    @cached_property
    def contour(self):
        if not self.closed: return None
        return self.points[:-1]+[self.points[0]] if math.dist(self.points[0],self.points[-1])<.02 else self.points+[self.points[0]]

    @cached_property
    def area(self):
        return signed_area(self.contour) if self.closed else 0.

    @cached_property
    def bbox(self):
        return bounds(self.points)

    @cached_property
    def length(self):
        return sum(math.dist(a,b) for a,b in zip(self.contour,self.contour[1:])) if self.closed else 0.

    def index(self,cell,reverse=False):
        if not hasattr(self,'_indexes'): self._indexes={}
        key=(cell,reverse)
        if key not in self._indexes:
            self._indexes[key]=ContourIndex(list(reversed(self.contour)) if reverse else self.contour,cell)
        return self._indexes[key]


class LayerGeometry:
    def __init__(self,info,events,meta,opts):
        self.info=info; self.events=events; self.paths=[]; self.relations={}
        self.map=BeadMap(max(opts.nozzle_diameter,opts.line_width)*2)
        self.outline=BeadMap(max(1.,opts.line_width*4))
        start=None; last=None; feature=None; width=opts.line_width; explicit_width=None; widths={}
        tagged=False; pending_tag=False
        def finish():
            nonlocal start,last,widths,tagged
            if start is not None:
                self.paths.append(PrintPath(start,last+1,events[start:last+1],feature,width,opts,len(self.paths),widths=widths,transformed=tagged,nominal=info.z if info.nominal_known else None))
            start=last=None;widths={};tagged=False
        for i,ev in enumerate(events):
            raw=ev.cmd.raw.strip()
            if raw.startswith(PATH_STAMP):
                finish();pending_tag=True;continue
            if FEATURE.match(raw):
                finish(); explicit_width=None
            hint=WIDTH_HINT.match(raw)
            if hint:
                w=float(hint[1]);
                if .01<=w<=10 and (explicit_width is None or not close(w,explicit_width)):
                    explicit_width=w
            if ev.deposits and ev.feature and not ev.wipe:
                if start is None or feature!=ev.feature:
                    finish();start=i;feature=ev.feature
                    tagged=pending_tag;pending_tag=False
                    width=explicit_width or width_for(meta,feature,opts.line_width)
                widths[ev.line]=explicit_width or width
                last=i
            elif not harmless(ev):
                finish()
        finish()
        for path in self.paths:
            for ev in path.moves:
                for seg in motion_segments(ev,opts):
                    args=(seg.a,seg.b,seg.za,seg.zb,path.move_width(ev),path.feature,path.ordinal)
                    self.map.add(*args)
                    if path.feature in OUTER: self.outline.add(*args)

    def relation(self,p,q,opts):
        key=tuple(sorted((p.ordinal,q.ordinal)))
        if key not in self.relations: self.relations[key]=contour_relation(p,q,opts)
        return self.relations[key]

    def number(self,opts,concentric):
        eligible=[p for p in self.paths if p.closed and (p.feature in INNER|OUTER or (concentric and p.feature in INFILL))]
        byid={p.ordinal:p for p in eligible}; graph=defaultdict(set)
        for p in eligible:
            # Candidates from actual nearby deposited centrelines; no quadratic
            # all-pairs pass on layers with hundreds of unrelated islands.
            samples=resample(p.contour,min(24,max(8,math.ceil(p.length/max(p.width*3,.1)))))
            candidates=defaultdict(int)
            for pt in samples:
                nearby={b.owner for d,_,_,b in self.map.near(pt,opts.max_wall_gap,INNER|OUTER|INFILL,exclude=p.ordinal)
                        if b.owner in byid and d>=.015}
                for j in nearby: candidates[j]+=1
            for j,count in candidates.items():
                if j<=p.ordinal or count<len(samples)*.60: continue
                q=byid[j]
                if p.feature in OUTER and q.feature in OUTER: continue
                rel=self.relation(p,q,opts)
                if rel is None: continue
                # Numbering allows a less strict fit than zigzag pairing.
                probes=resample(rel.inner.contour,24)
                hits=list(rel.probes(rel.index(),probes))
                if not all(inside for inside,_ in hits): continue
                if sum(hit is not None and .015<=hit[0]<=opts.max_wall_gap for _,hit in hits)<len(probes)*.9: continue
                ds=[hit[0] for _,hit in hits if hit is not None]
                if not ds or sorted(ds)[len(ds)//2]>min(opts.max_wall_gap,(p.width+q.width)*.72): continue
                graph[p.ordinal].add(j);graph[j].add(p.ordinal)
        unseen=set(byid)
        while unseen:
            root=min(unseen); component={root}; queue=[root];unseen.remove(root)
            for j in queue:
                for k in graph[j]&unseen:
                    unseen.remove(k);component.add(k);queue.append(k)
            anchors=[byid[j] for j in component if byid[j].feature in OUTER]
            if not anchors and concentric and all(byid[j].feature in INFILL for j in component) and len(component)>1:
                anchors=[max((byid[j] for j in component),key=lambda p:abs(p.area))]
            # A missing external anchor is ambiguous; leave the wall unchanged.
            queue=deque()
            for p in anchors:
                p.rank=0;p.anchor=True;p.component=p.ordinal;queue.append(p.ordinal)
            while queue:
                j=queue.popleft();p=byid[j]
                for k in sorted(graph[j]):
                    q=byid[k]
                    if q.rank is None:
                        q.rank=p.rank+1;q.component=p.component;queue.append(k)
        return graph


def automatic_flow(height,width,nozzle,extra):
    # Rounded rectangular cross-section. Corbel's reference-profile model.
    c=1-math.pi/4
    spacing=width-height*c
    ref_spacing=.45-.2*c
    if spacing<=EPS: return 1.
    reference=extra/100*.2/.4
    junction=(height/spacing)/(.2/ref_spacing)
    return max(1.,min(1+reference*junction,2-height*c/spacing))


def section_area(height,width):
    # Keep the cap model valid even with unusually tall layers.
    return height*max(width-height*(1-math.pi/4),width*.1)


class SurfaceField:
    """Conservative ZAA from three neighbouring external-wall outlines.

    Requires an approximately monotonic retreat of both adjacent contours;
    vertical walls, flat tops, unsupported ledges and abrupt steps stay flat.
    """
    def __init__(self,prev,cur,nxt,opts):
        self.prev=prev;self.cur=cur;self.nxt=nxt;self.o=opts

    def offset(self,p,width):
        if not self.prev or not self.nxt or not all(g.info.nominal_known for g in (self.prev,self.cur,self.nxt)): return None
        h=self.cur.info.height; hn=self.nxt.info.height
        reach=min(25.,max(h,hn)/math.tan(math.radians(self.o.zaa_min_slope))+width)
        a=self.cur.outline.nearest(p,reach)
        if a is None: return None
        q=a[1]
        b=self.nxt.outline.nearest(q,reach);c=self.prev.outline.nearest(q,reach)
        if b is None or c is None: return None
        dx,dy=b[1][0]-q[0],b[1][1]-q[1]; d=math.hypot(dx,dy)
        ex,ey=q[0]-c[1][0],q[1]-c[1][1]; e=math.hypot(ex,ey)
        if min(d,e)<=.02: return None
        if dx*ex+dy*ey<.85*d*e: return None
        if not .45< (d/hn)/(e/h) <2.2: return None
        slope=math.degrees(math.atan2(hn,d))
        if not self.o.zaa_min_slope<=slope<=self.o.zaa_max_slope: return None
        ux,uy=dx/d,dy/d
        px,py=p[0]-q[0],p[1]-q[1]
        t=(px*ux+py*uy)/d
        if not -.1<=t<=1.05 or abs(px*uy-py*ux)>width*1.5: return None
        # Do not ramp under the next wall's core or outside this layer.
        t=max(0.,min(1.,t))
        return -.5*h+t*.5*(h+hn)


def wave_weights(points, surface, fade, closed):
    """Fade the wave over path distance outside ZAA regions, including the seam."""
    anchors=[i for i,v in enumerate(surface) if v is not None]
    if not anchors: return [1.]*len(points)
    if len(anchors)==len(points): return [0.]*len(points)
    along=[0.]
    for a,b in zip(points,points[1:]): along.append(along[-1]+math.dist(a,b))
    period=along[-1]+math.dist(points[-1],points[0])
    nearest=[math.inf]*len(points)
    last=along[anchors[-1]]-period if closed else -math.inf
    for i,x in enumerate(along):
        if surface[i] is not None: last=x
        nearest[i]=x-last
    last=along[anchors[0]]+period if closed else math.inf
    for i in range(len(points)-1,-1,-1):
        if surface[i] is not None: last=along[i]
        nearest[i]=min(nearest[i],last-along[i])
    weights=[]
    for d in nearest:
        t=min(1.,d/fade)
        weights.append(t*t*(3.-2.*t))
    return weights


@dataclass(slots=True)
class Piece:
    p: tuple
    z: float
    de: float
    f: float | None


@dataclass
class MotionPlan:
    path: PrintPath
    start_z: float
    moves: dict[int,list[Piece]] = field(default_factory=dict)
    # Uniform planar-Z arc paths can preserve G2/G3.
    arc_uniform: dict[int,tuple[float,float]] = field(default_factory=dict)
    raised: bool=False
    zaa_moves: int=0
    local_caps: int=0


class GeometryWriter(Writer):
    def __init__(self,dst,opts):
        super().__init__(dst,opts)
        self.ground=None;self.previous=None;self.nominal=None;self.previous_nominal=None
        self.carried=0;self.lifts=0;self.zaa_moves=0;self.local_caps=0;self.rebuilt_wipes=0
        self.last_path=[]
        self.output_feature=None
        self.pending_layer_stamp=None

    def emit(self,raw,cmd=None):
        stripped=raw.strip();m=FEATURE.match(stripped)
        if m:
            self.output_feature=m[1].lower().rstrip(',').rstrip()
        elif LAYER.match(stripped) or END.match(stripped):
            self.output_feature=None
        super().emit(raw,cmd)
        if self.pending_layer_stamp is not None and LAYER.match(stripped):
            marker=LAYER_STAMP+' '+fmt(self.pending_layer_stamp)+'\n'
            super().emit(marker,Command(marker))
            self.pending_layer_stamp=None

    def raw(self,ev):
        c=ev.cmd
        if not c.code or c.code in ('M82','M83','G90','G91','G10','G11') or (c.code=='G92' and c.args.keys()=={'E'}) or (ev.plain and c.args.keys() in ({'F'},{'E'},{'E','F'})):
            if c.code in ('G0','G1') and 'E' in c.args:
                self.move(ev,de=ev.de,feed=ev.after.f,comment=c.comment)
            else:
                self.emit(c.raw,c)
            return
        super().raw(ev)

    def record(self,a,b,za,zb,width,feature):
        if self.ground is not None:
            self.ground.add(a,b,za,zb,width,feature)
        if self.last_path and math.dist(self.last_path[-1][0],a)<.002:
            self.last_path.append((b,zb))
        else:
            self.last_path=[(a,za),(b,zb)]

    def crest(self,p):
        # Only new raised material needs added clearance; the slicer already
        # planned the original planar geometry.
        hits=[]
        if self.ground is not None:
            h=self.ground.crest(p,self.opts.nozzle_diameter*.5,self.nominal)
            if h is not None:hits.append(h)
        if self.previous is not None:
            h=self.previous.crest(p,self.opts.nozzle_diameter*.5,self.previous_nominal)
            if h is not None:hits.append(h)
        return max(hits,default=None)

    def limited_feed(self,feed,length,dz):
        # F is the vector speed, not independent axis velocity.
        if feed is None or abs(dz)<=.000001: return feed
        return min(feed,self.opts.z_feed*math.hypot(length,dz)/abs(dz))

    def travel_to(self,ev,p,z,feed,comment=''):
        s=self.state
        if None in (s.x,s.y,s.z,*p,z) or feed is None:
            self.raw(ev);return
        a=(s.x,s.y);z0=s.z;length=math.dist(a,p)
        if length<=EPS:
            self.z_to(z,feed);return
        n=max(1,math.ceil(length/max(.1,self.opts.nozzle_diameter*.45)))
        if n>self.opts.max_segments: raise GCodeError('Travel too long for clearance sampling')
        lift=None
        # Ignore the very ends, where the original seam approaches its own bead.
        # Never lower an intentional Z-hop along the way.
        for j in range(1,n):
            t=j/n
            if min(t,1-t)*length<self.opts.nozzle_diameter*.5: continue
            q=(a[0]+(p[0]-a[0])*t,a[1]+(p[1]-a[1])*t)
            crest=self.crest(q)
            if crest is not None and z0+(z-z0)*t<crest+self.opts.clearance:
                lift=max(lift or 0.,crest+self.opts.clearance,z0,z)
        if lift is not None:
            self.z_to(lift,feed)
            self.move(ev,x=p[0],y=p[1],feed=feed,comment=comment,code='G1')
            self.z_to(z,feed);self.lifts+=1
            return
        if (ev.linear and not ev.deposits and 'E' not in ev.cmd.args and close(a[0],ev.before.x,.000001) and close(a[1],ev.before.y,.000001)
                and close(p[0],ev.after.x,.000001) and close(p[1],ev.after.y,.000001) and close(z0,ev.before.z,.000001) and close(z,ev.after.z,.000001)
                and close(s.f,ev.before.f,.000001)):
            self.raw(ev);return
        speed=self.limited_feed(feed,length,z-z0)
        if not close(z0,z,.000001): self.carried+=1
        self.move(ev,x=p[0],y=p[1],z=z,feed=speed,comment=comment,code='G1' if ev.arc else ev.cmd.code)
        self.restore_feed(feed)

    def gap(self,items,target_z=None,target_xy=None,rebuild=False):
        # A lead can contain retract/wipe, Z-hop, travel and prime. Move the Z
        # transition onto the last eligible travel, without erasing any hop.
        travels=[i for i,e in enumerate(items) if e.linear and e.xylen>EPS and 'E' not in e.cmd.args and not e.wipe]
        carrier=travels[-1] if travels else None
        hop=any(e.cmd.code in ('G0','G1','G2','G3') and 'Z' in e.cmd.args and not close(e.before.z,e.after.z)
                for e in items)
        if hop: carry_z=None
        else: carry_z=target_z
        for i,ev in enumerate(items):
            c=ev.cmd
            if ev.wipe and ev.xylen>EPS and (ev.linear or ev.arc) and ev.de<=EPS:
                if rebuild:
                    self.rebuild_wipe(ev)
                else:
                    # Wipe follows the previously deposited contour, including Z.
                    if close(self.state.z,ev.before.z,.000001) and not self.last_path:
                        self.raw(ev)
                    else:
                        for seg in motion_segments(ev,self.opts):
                            p=seg.b
                            z=self.ground.ground(p,self.opts.line_width) if self.ground else None
                            self.move(ev,x=p[0],y=p[1],z=z if z is not None else self.state.z,
                                      de=seg.de if 'E' in c.args else None,feed=ev.after.f,
                                      comment=c.comment if seg.t1==1 else '',code='G1')
                continue
            if rebuild and ev.linear and ev.xylen<=EPS and not ev.wipe and 'E' not in c.args and ({'X','Y'}&c.args.keys()) and close(ev.before.z,ev.after.z):
                self.restore_feed(ev.after.f)
                if c.comment:self.emit(';'+c.comment,Command(';'+c.comment))
                continue
            if i in travels and self.state.z is not None and ev.after.z is not None:
                p=target_xy if rebuild and i==carrier and target_xy is not None else (ev.after.x,ev.after.y)
                z=carry_z if i==carrier and carry_z is not None else ev.after.z
                # If no Z was commanded on this travel and an explicit hop was
                # already issued, maintain the actual hop height until descent.
                if hop and 'Z' not in c.args and self.state.z>z: z=self.state.z
                self.travel_to(ev,p,z,ev.after.f,c.comment)
            elif ev.arc and 'E' not in c.args and not ev.wipe:
                if ev.before.z is None or ev.after.z is None:
                    self.raw(ev);continue
                # Preserve native travel arcs when their original path is clear;
                # otherwise use bounded chords with the same intended Z profile.
                hits=list(motion_segments(ev,self.opts,max_length=min(.2,self.opts.max_segment_length)))
                safe=close(self.state.x,ev.before.x,.000001) and close(self.state.y,ev.before.y,.000001) and close(self.state.z,ev.before.z,.000001)
                if safe:
                    for seg in hits:
                        crest=self.crest(seg.b)
                        if crest is not None and crest+self.opts.clearance>seg.zb and seg.t1<1:
                            safe=False;break
                if safe:self.raw(ev)
                else:
                    for seg in hits:
                        self.travel_to(ev,seg.b,seg.zb,ev.after.f,c.comment if seg.t1==1 else '')
            elif c.code in ('G0','G1') and 'Z' in c.args and not ev.xylen and 'E' not in c.args:
                z=ev.after.z
                if target_z is not None and not any(j>i for j in travels) and close(z,self.nominal,.002): z=target_z
                if self.state.z is None or (ev.after.f or self.state.f) is None:
                    self.raw(ev);continue
                self.z_to(z,ev.after.f or self.state.f)
                self.restore_feed(ev.after.f)
                if c.comment: self.emit(';'+c.comment,Command(';'+c.comment))
            else:
                self.raw(ev)
        if target_xy is not None and (not close(self.state.x,target_xy[0],.000002) or not close(self.state.y,target_xy[1],.000002)):
            raise GCodeError('Reordered lead did not reach its intended seam')
        if target_z is not None:
            self.z_to(target_z,self.state.f)

    def rebuild_wipe(self,ev):
        length=ev.xylen; source=list(reversed(self.last_path)); remaining=length
        if len(source)<2 or length<=EPS or None in (self.state.x,self.state.y):
            if close(self.state.x,ev.before.x,.000001) and close(self.state.y,ev.before.y,.000001) and close(self.state.z,ev.before.z,.000001):
                self.raw(ev);return
            if 'E' in ev.cmd.args: self.move(ev,de=ev.de,feed=ev.after.f,code='G1')
            return
        # Consecutive wipe commands continue from the current point on the
        # reverse path, not repeatedly from its end.
        pos=(self.state.x,self.state.y)
        candidates=[(project_segment(pos,a,b),i) for i,((a,za),(b,zb)) in enumerate(zip(source,source[1:]))]
        (distance,q,t),i=min(candidates,key=lambda v:v[0][0])
        if distance>.02:
            if 'E' in ev.cmd.args: self.move(ev,de=ev.de,feed=ev.after.f,code='G1')
            return
        a,za=source[i];b,zb=source[i+1]
        source=[(q,za+(zb-za)*t),*source[i+1:]]
        for (a,za),(b,zb) in zip(source,source[1:]):
            d=math.dist(a,b)
            if d<=EPS: continue
            step=min(remaining,d);t=step/d
            self.move(ev,x=a[0]+(b[0]-a[0])*t,y=a[1]+(b[1]-a[1])*t,z=za+(zb-za)*t,
                      de=ev.de*step/length if 'E' in ev.cmd.args else None,feed=ev.after.f,code='G1')
            remaining-=step
            if remaining<=EPS: break
        if remaining>EPS and 'E' in ev.cmd.args:
            self.move(ev,de=ev.de*remaining/length,feed=ev.after.f,code='G1')
        self.rebuilt_wipes+=1


def safe_lead(items,entry=False):
    """A relocatable approach must contain at least one travel, balanced E and
    firmware retract/prime, and no unrelated state-changing command."""
    travel=0;charge=0.;firm=0
    for e in items:
        c=e.cmd
        if not c.code:
            if END.match(c.raw.strip()) or LAYER.match(c.raw.strip()): return False
            continue
        if c.code in ('G10','G11') and not c.args:
            firm+=1 if c.code=='G10' else -1
            if not entry and not 0<=firm<=1: return False
            continue
        if c.code=='G92' and c.args.keys()=={'E'}:
            continue
        if not e.plain or not e.before.xyz_absolute: return False
        if e.deposits and not e.wipe: return False
        if e.wipe and e.de>EPS: return False
        if e.xylen>EPS and not e.wipe:
            if 'E' in c.args: return False
            travel+=1
        charge+=e.de
        if not entry and charge>1e-5: return False
    return travel>=1 and (entry or abs(charge)<1e-5 and firm==0)


@dataclass(frozen=True,slots=True)
class PeriodicOffset:
    amplitude: float=0.
    frequency: float=0.
    dx: float=0.
    dy: float=0.
    kind: str='sine'
    phase: float=0.

    def angle(self,p):
        return self.frequency*(self.dx*p[0]+self.dy*p[1])+self.phase

    def value(self,p,weight,v=None):
        return self.amplitude*weight*(wave(self.kind,self.angle(p)) if v is None else v)

    def cuts(self,a,b,length,opts):
        if self.amplitude<=EPS or length<=EPS: return {}
        angle=self.angle(a)
        return adaptive_wave(self.kind,angle,self.angle(b)-angle,self.amplitude,length,opts)


def sample_path(path,periodic,opts):
    first=path.moves[0]
    yield None,0.,(first.before.x,first.before.y),path.move_width(first),None
    for ev in path.moves:
        width=path.move_width(ev);count=0
        step=min(opts.max_segment_length,max(.12,width*.5))
        for seg in motion_segments(ev,opts,max_length=step):
            a,b=seg.a,seg.b
            length=math.dist(a,b);n=max(1,math.ceil(length/step))
            cuts={j/n:None for j in range(1,n+1)}
            cuts.update(periodic.cuts(a,b,length,opts))
            count+=len(cuts)
            if count>opts.max_segments: raise GCodeError('Excessive geometry segmentation')
            for u,v in sorted(cuts.items()):
                q=(a[0]+(b[0]-a[0])*u,a[1]+(b[1]-a[1])*u)
                yield ev,seg.t0+(seg.t1-seg.t0)*u,q,width,v


def compose_offsets(brick,wave,surface,height,upper):
    """Surface corrections take precedence locally, including zero crossings."""
    if surface is not None: return surface
    if wave is None: return brick
    return max(-.45*height,min(upper,brick+wave))


def deposition_ratio(z,nominal,height,width,ground,supported):
    """Bead-area ratio for the local gap, shared independently of mode."""
    if ground is None and not supported: return 1.
    gap=z-(ground if ground is not None else nominal-height)
    return section_area(max(.25*height,min(1.75*height,gap)),width)/section_area(height,width)


def limit_heights(points,targets,z):
    """Attenuate signed offsets near caps, respecting the deposition floor."""
    pos=[max(0.,zz-z) for zz,_ in targets];neg=[max(0.,z-zz) for zz,_ in targets]
    distances=[math.dist(a,b)*.5 for a,b in zip(points,points[1:])]
    for values in (pos,neg):
        for i,d in enumerate(distances,1): values[i]=min(values[i],values[i-1]+d)
        for i in range(len(distances)-1,-1,-1): values[i]=min(values[i],values[i+1]+distances[i])
    return [max(floor,z+a-b) for (_,floor),a,b in zip(targets,pos,neg)]


def build_motion_plan(plan,periodic,surface_at,target,factor,raised):
    """Compose local offsets, limit heights and meter extrusion on one sample stream."""
    path=plan.path; o=path.opts; z=path.nominal
    samples=list(sample_path(path,periodic,o))
    points=[p for _,_,p,_,_ in samples]
    surface=[surface_at(p,width) for _,_,p,width,_ in samples] if surface_at else [None]*len(samples)
    weights=wave_weights(points,surface,max(o.nozzle_diameter,path.width),path.closed) if periodic.amplitude>EPS and surface_at else [1.]*len(samples)
    targets=[target(p,width,v,offset,weight) for (_,_,p,width,v),offset,weight in zip(samples,surface,weights)]
    heights=limit_heights(points,targets,z)
    plan.start_z=last_z=heights[0]
    rows=zip(samples,heights,surface)
    next(rows)
    for source,group in groupby(rows,key=lambda row:row[0][0]):
        a=(source.before.x,source.before.y);width=path.move_width(source)
        p0=a;z0=last_z;t0=0.;pieces=[];zaa_changed=False
        for (_,t,p,_,_),zz,offset in group:
            zaa_changed|=offset is not None and abs(zz-z)>.002
            d=math.dist(p0,p)
            if d<=EPS: continue
            middle=((p0[0]+p[0])/2,(p0[1]+p[1])/2)
            de=source.de*(t-t0)*math.hypot(d,zz-z0)/d*factor(middle,(z0+zz)/2,width)
            pieces.append(Piece(p,zz,de,source.after.f))
            t0=t;p0=p;z0=zz
        if not pieces:continue
        uniform=all(close(p.z,last_z,.000002) for p in pieces)
        total=sum(p.de for p in pieces)
        if uniform and close(last_z,z,.000002) and close(total,source.de,.000002):
            pass
        elif source.arc and uniform:
            plan.arc_uniform[source.line]=(last_z,total)
        else:
            plan.moves[source.line]=compact_pieces(a,last_z,pieces,o)
        last_z=pieces[-1].z
        plan.raised|=any(p.z>z+.002 for p in pieces)
        plan.zaa_moves+=zaa_changed
        if raised and any(close(p.z,z,.002) for p in pieces): plan.local_caps+=1
    return plan


def emit_piece(writer,ev,piece,width,feature,comment='',start=None):
    a=(writer.state.x,writer.state.y);za=writer.state.z
    f=writer.limited_feed(piece.f,math.dist(a,piece.p),piece.z-za)
    writer.move(ev,x=piece.p[0],y=piece.p[1],z=piece.z,de=piece.de,feed=f,comment=comment,code='G1')
    writer.record(a if start is None else start,piece.p,za,writer.state.z,width,feature)


class ComposedProcessor:
    def __init__(self,writer,meta,opts):
        self.w=writer; self.meta=meta; self.o=opts
        self.printable=[l.index for l in meta.layers if l.deposited]
        self.ord={idx:i+1 for i,idx in enumerate(self.printable)}
        self.modes=set(opts.modes)
        self.brick=False
        self.concentric=False
        self.dense=solid_density(meta)
        self.prev_output=None
        self.rebuild_next=False

    def selected(self,idx):
        n=self.ord[idx]; o=self.o
        return self.meta.layers[idx].nominal_known and n>=o.start_layer and (o.end_layer is None or n<=o.end_layer) and not any(a<=n<=b for a,b in o.excluded)

    def history(self,idx):
        n=self.ord[idx]; done=set()
        for run in self.meta.history:
            if n<run.get('start_layer',1) or (run.get('end_layer') is not None and n>run['end_layer']) or any(a<=n<=b for a,b in run['_excluded']):continue
            done.update(run['modes'])
        return done

    def wave_spec(self,path,layer):
        o=self.o;f=path.feature
        distance=min(self.ord[layer.index]-1,len(self.printable)-self.ord[layer.index])
        taper=min(1.,distance*o.max_step_size)
        if 'interlocking-infill' in self.modes and f in INFILL:
            return PeriodicOffset(min(o.infill_amplitude*taper,layer.height*.45),o.infill_frequency,
                                  *DIRECTIONS[o.infill_direction],o.infill_function)
        if 'interlocking-perimeters' in self.modes and f in INNER|OUTER:
            phase=((path.rank or path.ordinal)%2)*math.pi/2 if o.alternate_loops else 0.
            return PeriodicOffset(min(o.wall_amplitude*taper,layer.height*.45),o.wall_frequency,
                                  *DIRECTIONS[o.wall_direction],o.perimeter_function,phase)
        return None

    def plan(self,path,cur,prev,nxt,field,enabled,vertical=False,disable_raise=False):
        o=self.o; l=cur.info; f=path.feature; z=l.z; h=l.height
        # A passthrough plan represents the real incoming path, including
        # sloped moves and already staggered, constant-height perimeters.
        plan=MotionPlan(path,path.moves[0].before.z)
        if not enabled or path.protected:return plan
        brick=self.brick and not vertical and path.rank is not None and not path.anchor and (f in INNER or self.concentric and f in INFILL)
        raised=brick and path.rank%2==1 and not disable_raise
        spec=self.wave_spec(path,l) if not vertical else None
        zaa='zaa' in self.modes and not vertical and (f in TOP or f in OUTER or (f in INNER and not self.brick and spec is None and not self.previous_brick))
        meter=self.brick and not vertical and f in FILLER|SOLID and f not in {'bridge infill','internal bridge infill'}
        if not (brick or spec or zaa or meter): return plan
        # Last/first selected layers are not special global multipliers; local
        # overlap above and actual thickness below determine the deposited area.
        periodic=spec or PeriodicOffset()
        amplitude=periodic.amplitude
        next_selected=nxt is not None and self.selected(nxt.info.index)
        allowed=INNER | (INFILL if self.concentric and f in INFILL else set())
        if f in OUTER: allowed=OUTER
        if f in INFILL and not brick: allowed=INFILL
        def is_supported(p,width):
            return prev is None or prev.map.covered(p,width)
        def can_raise(p,width):
            if not next_selected or not is_supported(p,width): return False
            if not nxt.map.covered(p,width,allowed): return False
            if nxt.map.covered(p,width,TOP|SUPPORT|{'bridge infill','bottom surface'}): return False
            if cur.map.nearest(p,(width+o.nozzle_diameter)*.75,SUPPORT) is not None: return False
            return True
        surface_at=field.offset if zaa and not raised and next_selected else None
        def target(p,width,wave_val,surface,weight):
            # Existing non-planar paths form fixed geometry in this pass.
            # Keep the original height wherever their swept bead would overlap.
            if self.fixed_owners and any(b.owner in self.fixed_owners and abs(zz-z)>.002 and d<(.5*o.nozzle_diameter+.5*b.width) for d,_,zz,b in cur.map.near(p,max(width,o.nozzle_diameter)+cur.map.max_width*.5)):
                return z,z
            supported=can_raise(p,width) if raised or amplitude>EPS else False
            upper=.5*min(h,nxt.info.height) if supported else 0.
            brick_offset=upper if raised and supported else 0.
            wave_offset=periodic.value(p,weight,wave_val) if amplitude>EPS and supported and surface is None else None
            if surface is not None:
                surface=surface if is_supported(p,width) else 0.
                if cur.map.nearest(p,(width+o.nozzle_diameter)*.75,SUPPORT): surface=0.
            off=compose_offsets(brick_offset,wave_offset,surface,h,0. if disable_raise else upper)
            ground=self.prev_output.ground(p,width) if self.prev_output else None
            floor=max(0.,ground+.30*h) if ground is not None else 0.
            return max(floor,0.,min(z+.5*h,z+off)),floor
        def factor(p,zz,width):
            if f=='ironing': return 1.
            ground=self.prev_output.ground(p,width) if self.prev_output else None
            ratio=deposition_ratio(zz,z,h,width,ground,ground is not None or prev is None or is_supported(p,width))
            if brick and (abs(zz-z)>EPS or abs(ratio-1)>EPS):
                ratio*=o.extrusion_multiplier if o.extrusion_multiplier is not None else automatic_flow(h,width,o.nozzle_diameter,o.extra_flow)
            return ratio
        plan=build_motion_plan(plan,periodic,surface_at,target,factor,raised)
        self.w.zaa_moves+=plan.zaa_moves;self.w.local_caps+=plan.local_caps
        return plan

    def emit_plan(self,plan):
        w=self.w;path=plan.path; w.last_path=[]
        if plan.moves or plan.arc_uniform:
            w.emit(PATH_STAMP+' '+','.join(m for m in MODE_ORDER if m in self.modes)+'\n')
        for ev in path.events:
            if not ev.deposits:
                w.raw(ev);continue
            a=(w.state.x,w.state.y);width=path.move_width(ev)
            if ev.line in plan.arc_uniform:
                z,de=plan.arc_uniform[ev.line];w.z_to(z,ev.after.f)
                args=dict(ev.cmd.args)
                old_e=w.state.e; desired=de+w.e_residual
                args['E']=old_e+desired if w.state.e_absolute else desired
                # Constant-Z transformation retains the original arc exactly.
                if 'Z' in args: args['Z']=z if w.state.xyz_absolute else 0.
                w.generated_line(ev.cmd.code,args,ev.cmd.comment)
                w.e_residual=desired-(w.state.e-old_e)
                w.modified+=1
            elif ev.line in plan.moves:
                pieces=plan.moves[ev.line]
                for i,p in enumerate(pieces):
                    emit_piece(w,ev,p,width,path.feature,ev.cmd.comment if i==len(pieces)-1 else '')
                w.restore_feed(ev.after.f);w.modified+=1
                continue
            else:
                z=None;w.raw(ev)
            for seg in motion_segments(ev,self.o):
                w.record(a,seg.b,seg.za if z is None else z,seg.zb if z is None else z,width,path.feature)
                a=seg.b

    def zigzag(self,a,b,geometry,lead):
        w=self.w;pts=geometry.path();moves=a.moves+b.moves
        rate=sum(e.de for e in moves)/sum(math.dist(p,q) for p,q in zip(pts,pts[1:]))
        ev=moves[0];speed=min(e.after.f for e in moves if e.after.f is not None)
        w.last_path=[]
        w.emit(PATH_STAMP+' wall-zigzag\n')
        # The reconstructed path starts at the first ring's seam (projected
        # contour samples can start elsewhere). Approach it at planar height.
        if not (close(w.state.x,pts[0][0],.000002) and close(w.state.y,pts[0][1],.000002)):
            w.travel_to(ev,pts[0],w.nominal,speed)
        for p,q in zip(pts,pts[1:]):
            d=math.dist(p,q)
            if d>EPS:
                emit_piece(w,ev,Piece(q,w.nominal,d*rate,speed),(a.width+b.width)/2,a.feature,start=p)
        # Replay the balanced original retract/wipe/travel/prime against the
        # replacement contour to reach the original second exit seam.
        w.gap(lead,w.nominal,b.points[-1],rebuild=True)
        w.restore_feed(b.moves[-1].after.f)
        w.pairs+=1;w.modified+=len(moves)

    def layer(self,prev,cur,nxt):
        w,o=self.w,self.o; l=cur.info
        w.nominal=l.z;w.ground=BeadMap(max(o.nozzle_diameter,o.line_width)*2);w.previous=self.prev_output;w.previous_nominal=prev.info.z if prev else None
        done=self.history(l.index)
        self.modes=set(o.modes)-done
        self.brick='brick' in self.modes
        self.previous_brick='brick' in done
        self.concentric=self.brick and self.dense
        enabled=self.selected(l.index) and bool(self.modes)
        if l.nominal_known and l.nominal_stamp is None:w.pending_layer_stamp=l.z
        else:w.pending_layer_stamp=None
        paths=cur.paths
        self.fixed_owners={p.ordinal for p in paths if p.protected}
        graph=cur.number(o,self.concentric) if enabled and (self.brick or 'wall-zigzag' in self.modes) else {}
        field=SurfaceField(prev,cur,nxt,o)
        # Wall zigzag owns paired inner contours. The other transforms operate on
        # unpaired paths; they never reinterpret generated zigzags as perimeters.
        pairs={};used=set()
        if enabled and 'wall-zigzag' in self.modes and not self.fixed_owners:
            for i,(a,b) in enumerate(zip(paths,paths[1:])):
                if i in used or a.feature not in INNER or b.feature not in INNER: continue
                if a.rank is not None and b.rank is not None:
                    if a.component!=b.component or abs(a.rank-b.rank)!=1 or min(a.rank,b.rank)%2!=self.ord[l.index]%2:continue
                elif i%2!=self.ord[l.index]%2: continue
                lead=cur.events[a.end:b.start]
                if not safe_lead(lead): continue
                rel=cur.relation(a,b,o)
                geom=pair_geometry(a,b,o,rel) if rel is not None else None
                if geom:
                    pairs[i]=geom;used.update((i,i+1))
                else:w.skipped_pairs+=1
        plans=[self.plan(p,cur,prev,nxt,field,enabled,vertical=i in used) for i,p in enumerate(paths)]
        # Preserve feature/width annotation when a loop is moved into another
        # slot. Slicer markers often occur only before the first of several loops.
        marker_names={}; prefix=';TYPE:';width_prefix=';WIDTH:'
        for e in cur.events:
            m=FEATURE.match(e.cmd.raw.strip())
            if m:
                marker_names[m[1].lower().rstrip(',').rstrip()]=m[1]
                prefix='; FEATURE: ' if 'FEATURE' in e.cmd.raw.upper() else ';TYPE:'
            if e.cmd.raw.strip().upper().startswith('; LINE_WIDTH:'):width_prefix='; LINE_WIDTH: '
        def annotate(path):
            w.emit(prefix+marker_names.get(path.feature,path.feature)+'\n')
            w.emit(width_prefix+fmt(path.width)+'\n')
        def eligible(p):return p.feature in INNER|OUTER or self.concentric and p.feature in INFILL
        cursor=0;i=0;rebuild_next=self.rebuild_next;self.rebuild_next=False
        while i<len(paths):
            p=paths[i]
            j=i+1
            while j<len(paths) and i not in used and j not in used and eligible(p) and eligible(paths[j]) and paths[j].component==p.component and p.component is not None and safe_lead(cur.events[paths[j-1].end:paths[j].start]):j+=1
            order=list(range(i,j))
            if enabled and self.brick and len(order)>1 and not self.fixed_owners:
                desired=sorted(order,key=lambda k:plans[k].raised)
                firstlead=cur.events[cursor:p.start]
                split=0
                for k,e in enumerate(firstlead):
                    if (e.cmd.code and not e.plain and e.cmd.code not in ('G10','G11') and not (e.cmd.code=='G92' and e.cmd.args.keys()=={'E'})) or LAYER.match(e.cmd.raw.strip()) or END.match(e.cmd.raw.strip()):split=k+1
                tail=cur.events[paths[j-1].end:paths[j].start] if j<len(paths) else cur.events[paths[j-1].end:]
                exit_changed=desired[-1]!=order[-1]
                # A layer boundary with only non-travel tail commands can
                # carry the relocated seam into the next layer's absolute lead.
                across_layer=False
                if j==len(paths) and nxt is not None and nxt.paths:
                    nextlead=nxt.events[:nxt.paths[0].start]
                    cut=0
                    for t,e in enumerate(nextlead):
                        if LAYER.match(e.cmd.raw.strip()) or END.match(e.cmd.raw.strip()):cut=t+1
                    tail_ok=all(not e.cmd.code or e.cmd.code in ('G10','G11') or (e.plain and e.xylen<=EPS) or (e.wipe and e.de<=EPS) or (e.cmd.code=='G92' and e.cmd.args.keys()=={'E'}) for e in tail)
                    across_layer=tail_ok and safe_lead(nextlead[cut:],entry=True)
                can_exit=not exit_changed or (j<len(paths) and safe_lead(tail)) or across_layer
                # Use travel/retraction templates in SLOT order, not original
                # destination order: setup, G92 and initial prime remain first.
                if desired!=order and can_exit and safe_lead(firstlead[split:],entry=True):
                    w.gap(firstlead[:split],rebuild=rebuild_next); leads=[firstlead[split:]]
                    for k in order[1:]:leads.append(cur.events[paths[k-1].end:paths[k].start])
                    for lead,k in zip(leads,desired):
                        q=paths[k];w.gap(lead,plans[k].start_z,q.points[0],rebuild=True);annotate(q);self.emit_plan(plans[k])
                    w.reordered+=1;cursor=paths[j-1].end;i=j;rebuild_next=exit_changed;continue
            # If a raised wall would precede a nearby flat wall and safe
            # relocation was impossible, flatten it rather than print the
            # subsequent wall into an elevated neighbour.
            if enabled and self.brick and plans[i].raised and i not in used:
                later=[k for k in graph.get(p.ordinal,()) if k>i and not plans[k].raised]
                if later:
                    plans[i]=self.plan(p,cur,prev,nxt,field,enabled,disable_raise=True)
                    w.local_caps+=1
            w.gap(cur.events[cursor:p.start],plans[i].start_z,p.points[0] if rebuild_next else None,rebuild=rebuild_next)
            rebuild_next=False
            if w.output_feature!=p.feature:annotate(p)
            if i in pairs:
                q=paths[i+1];self.zigzag(p,q,pairs[i],cur.events[p.end:q.start]);cursor=q.end;i+=2
            else:
                self.emit_plan(plans[i]);cursor=p.end;i+=1
        w.gap(cur.events[cursor:],rebuild=rebuild_next);w.flush();self.prev_output=w.ground
        self.rebuild_next=rebuild_next


def compact_pieces(start,z,pieces,opts):
    # Exact-enough collinear XYZ and proportional E in generated paths; the
    # chord error is controlled by the original adaptive/sampled geometry.
    if not opts.merge_collinear or len(pieces)<2:return pieces
    out=[];a=(*start,z)
    for p in pieces:
        if out:
            last=out[-1];b=(*last.p,last.z);c=(*p.p,p.z)
            u=tuple(y-x for x,y in zip(a,b));v=tuple(y-x for x,y in zip(b,c))
            lu=math.hypot(*u);lv=math.hypot(*v)
            if lu>EPS and lv>EPS and last.f==p.f and math.dist(a[:2],c[:2])<=opts.max_segment_length+EPS and all(abs(x/lu-y/lv)<1e-7 for x,y in zip(u,v)) and abs(last.de/lu-p.de/lv)<1e-7:
                out[-1]=Piece(p.p,p.z,last.de+p.de,p.f);continue
            a=b
        out.append(p)
    return out


def positive(value):
    v=float(value)
    if not math.isfinite(v) or v<=0:
        raise argparse.ArgumentTypeError('must be finite and > 0')
    return v


def nonnegative(value):
    v=float(value)
    if not math.isfinite(v) or v<0:
        raise argparse.ArgumentTypeError('must be finite and >= 0')
    return v


def positive_int(value):
    v=int(value)
    if v<1:
        raise argparse.ArgumentTypeError('must be >= 1')
    return v


def arguments(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('input_file',type=Path)
    p.add_argument('--mode',required=True,action='append',metavar='MODE[,MODE...]',help=', '.join(MODE_ORDER)+' (repeat or comma-separate)')
    p.add_argument('--version',action='version',version=VERSION)
    p.add_argument('--start-layer',type=positive_int,default=1,help='first printable layer, one-based')
    p.add_argument('--end-layer',type=positive_int,help='last printable layer, one-based, inclusive; close Z offsets before excluded layers')
    p.add_argument('--exclude-layers',default='',help='one-based layers/ranges, e.g. 3,7-10')
    p.add_argument('--nozzle-diameter',type=positive,help='override slicer nozzle diameter')
    p.add_argument('--line-width',type=positive,help='fallback extrusion width')
    p.add_argument('--extra-flow',type=nonnegative,default=5.,help='automatic brick extra flow reference percentage')
    p.add_argument('--clearance',type=positive,default=.05,help='additional clearance above newly raised beads, mm')
    p.add_argument('--zaa-min-slope',type=positive,default=1.,help='minimum slope angle in degrees')
    p.add_argument('--zaa-max-slope',type=positive,default=45.,help='maximum slope angle in degrees')
    p.add_argument('--output',type=Path,help='write to another file instead of replacing input')
    p.add_argument('--dry-run',action='store_true',help='validate and generate into /dev/null without modifying input')
    p.add_argument('--debug',action='store_true')
    p.add_argument('--bgcode',action='store_true',help='require binary input (otherwise detected automatically); requires pybgcode')
    p.add_argument('--z-feed',type=positive,default=600,help='feed for generated Z-only moves, mm/min')
    p.add_argument('--max-segments',type=positive_int,default=100000,help='maximum subdivisions per source move / wall pair')
    b=p.add_argument_group('brick')
    b.add_argument('--layer-height',type=positive,help='optional assertion of regular layer height; actual Z used')
    b.add_argument('--extrusion-multiplier',type=positive,default=None,help='explicit brick flow factor (default: geometric automatic flow)')
    w=p.add_argument_group('interlocking')
    w.add_argument('--alternate-loops',action='store_true')
    for region in ('wall','infill'):
        w.add_argument('--'+region+'-amplitude',type=nonnegative,default=.3)
        w.add_argument('--'+region+'-frequency',type=positive,default=1.1)
        w.add_argument('--'+region+'-direction',choices=DIRECTIONS,default='x')
    w.add_argument('--infill-function',choices=WAVES,default='sine')
    w.add_argument('--perimeter-function',choices=WAVES,default='sine')
    w.add_argument('--max-step-size',type=nonnegative,default=.1)
    w.add_argument('--curve-tolerance',type=positive,default=.005,help='maximum continuous-wave Z chord error, mm')
    w.add_argument('--max-segment-length',type=positive,default=2.,help='maximum adaptive segment XY length, mm (default: 2)')
    p.add_argument('--no-merge-collinear',dest='merge_collinear',action='store_false',help='disable exact collinear generated-move merging')
    v=p.add_argument_group('wall-zigzag')
    v.add_argument('--zigzag-length',type=positive,default=.4)
    v.add_argument('--max-wall-gap',type=positive,default=.8,help='maximum allowed separation between sampled adjacent walls, mm')
    o=p.parse_args(argv)
    requested={m.strip() for arg in o.mode for m in arg.split(',')}
    if requested-set(MODE_ORDER):
        p.error('Unknown modes: '+', '.join(sorted(requested-set(MODE_ORDER))))
    o.modes=tuple(m for m in MODE_ORDER if m in requested)
    o.mode=','.join(o.modes)
    try:
        o.excluded=layer_ranges(o.exclude_layers)
    except ValueError as exc:
        p.error(str(exc))
    if o.end_layer is not None and o.end_layer<o.start_layer:
        p.error('--end-layer precedes --start-layer')
    if o.extra_flow>50 or not 0<o.zaa_min_slope<o.zaa_max_slope<=60:
        p.error('extra-flow must be 0..50 and ZAA slopes must be ordered in 0..60 degrees')
    if o.max_step_size>1:
        p.error('--max-step-size must be between 0 and 1')
    return o


def file_identity(path):
    st = path.stat()
    return (st.st_dev,st.st_ino,st.st_size,st.st_mtime_ns,st.st_ctime_ns)


def signature(path):
    with path.open('rb') as src:
        return src.read(4096)


def convert_bgcode(source,target,expect_binary):
    # Optional native binding, imported only for actual binary conversion.
    try:
        import pybgcode as bg
    except ImportError as exc:
        raise GCodeError('Binary G-code requires the optional pybgcode module') from exc
    try:
        src=bg.open(str(source),'rb')
        try:
            dst=bg.open(str(target),'wb')
            try:
                result=(bg.from_ascii_to_binary(src,dst) if expect_binary
                        else bg.from_binary_to_ascii(src,dst,True))
                if result!=bg.EResult.Success:
                    raise GCodeError(f'BGCode conversion failed: {bg.translate_result(result)}')
            finally:
                bg.close(dst)
        finally:
            bg.close(src)
    except (RuntimeError,AttributeError) as exc:
        raise GCodeError(f'pybgcode conversion failed: {exc}') from exc
    if not target.is_file() or target.stat().st_size==0:
        raise GCodeError('pybgcode produced no output')
    prefix=signature(target)
    if expect_binary and not prefix.startswith(b'GCDE'):
        raise GCodeError('pybgcode output is missing the binary signature')
    if not expect_binary and (prefix.startswith(b'GCDE') or b'\x00' in prefix):
        raise GCodeError('pybgcode decoding did not produce text G-code')
    return target


def detect_flavor(path, opts):
    opts.gcode_flavor = None
    # Slicers write the configuration in the header or footer. Bound this
    # probe even for huge files. The scan proves equivalence if none is found.
    window = 1024 * 1024
    with path.open('rb') as f:
        size = os.fstat(f.fileno()).st_size
        head = f.read(window)
        if size > window:
            f.seek(max(window, size-window))
            tail = f.read(window)
            if size > 2*window:
                tail = tail.partition(b'\n')[2]
            head = head[:head.rfind(b'\n')+1] if size > 2*window else head
            chunks = head + tail
        else:
            chunks = head
    values = set()
    for raw in chunks.decode('utf-8',errors='surrogateescape').splitlines():
        setting = SETTING.match(raw.strip())
        if setting and setting[1].lower() == 'gcode_flavor':
            values.add(setting[2].strip().strip('"').lower())
    if len(values) > 1:
        raise GCodeError('Conflicting gcode_flavor metadata in the input G-code')
    value = next(iter(values), None)
    source = 'file metadata'
    if value is not None:
        aliases = {'marlin':'marlin','marlin2':'marlin','klipper':'klipper'}
        if value not in aliases:
            raise GCodeError(f'Unsupported firmware dialect {value!r} in {source}; supported dialects: Marlin, Klipper')
        opts.gcode_flavor = aliases[value]
        LOG.debug('G-code flavor: %s (%s)',opts.gcode_flavor,source)


def process_text(path,destination,opts):
    detect_flavor(path,opts)
    with path.open('r',encoding='utf-8',errors='surrogateescape',newline='') as src:
        meta=scan(src,opts)
        opts.nozzle_diameter=opts.nozzle_diameter or setting_float(meta,('nozzle_diameter',),.4)
        opts.line_width=opts.line_width or setting_float(meta,('extrusion_width','line_width'),opts.nozzle_diameter*1.125)
        if not .05<=opts.nozzle_diameter<=5 or not .01<=opts.line_width<=10:
            raise GCodeError('Implausible nozzle diameter / extrusion width')
        src.seek(0)
        with destination.open('w',encoding='utf-8',errors='surrogateescape',newline='') as dst:
            writer=GeometryWriter(dst,opts)
            processor=ComposedProcessor(writer,meta,opts)
            batches=iter(layer_batches(src,opts,meta))
            def next_geometry():
                gap=[]
                for idx,batch in batches:
                    if idx<0 or not meta.layers[idx].deposited:
                        gap.extend(batch);continue
                    return gap,LayerGeometry(meta.layers[idx],list(batch),meta,opts)
                return gap,None
            prefix,cur=next_geometry()
            for ev in prefix:writer.raw(ev)
            # Keep the slicer's leading header before the stamp (BGCode metadata).
            stamp={k:v for k,v in vars(opts).items() if k not in ('input_file','output','dry_run','debug','excluded','mode')}
            writer.emit(STAMP+' '+VERSION+' '+json.dumps(stamp,separators=(',',':'),sort_keys=True)+'\n')
            prev=None
            while cur is not None:
                gap,nxt=next_geometry()
                processor.layer(prev,cur,nxt)
                for ev in gap:writer.raw(ev)
                # Drop event buffers and cached paths of the preceding layer;
                # only its source footprint/outline is needed by ZAA/coverage.
                cur.events=[];cur.paths=[];cur.relations.clear()
                prev,cur=cur,nxt
            writer.flush()
        return writer,len(processor.printable)


def process_file(opts):
    path=opts.input_file.resolve(strict=True)
    if not path.is_file():
        raise GCodeError('Input must be a regular file')
    target=opts.output.resolve() if opts.output else path
    original=path.stat()
    identity=file_identity(path)
    if not stat.S_ISREG(original.st_mode):
        raise GCodeError('Input must be a regular file')
    if target.exists() and not target.is_file():
        raise GCodeError('Output must be a regular file')
    prefix=signature(path)
    binary=prefix.startswith(b'GCDE')
    if opts.bgcode and not binary:
        raise GCodeError('--bgcode requires a file with the GCDE signature')
    if not binary and b'\x00' in prefix:
        raise GCodeError('Unrecognized binary file')
    # A private directory on the destination filesystem makes replacement
    # atomic; dry runs never touch the destination or require it to exist.
    with tempfile.TemporaryDirectory(prefix='.bricklayers-',dir=None if opts.dry_run else target.parent) as tmp:
        work=Path(tmp)
        source=path
        if binary:
            source=convert_bgcode(path,work/'input.gcode',False)
        destination=work/'output.gcode' if binary or not opts.dry_run else Path(os.devnull)
        writer,layers=process_text(source,destination,opts)
        if not binary and writer.modified==0 and not opts.dry_run:
            if target==path: destination=None
            else: shutil.copyfile(path,destination)
        if binary:
            # Dry run also exercises encoding; no final file is published.
            # If no moves changed, preserve the original binary bytes instead.
            if writer.modified:
                destination=convert_bgcode(destination,work/'output.bgcode',True)
            elif not opts.dry_run and target!=path:
                destination=work/'unchanged.bgcode'
                shutil.copyfile(path,destination)
            else:
                destination=None
        if not opts.dry_run and destination is not None:
            with destination.open('rb') as f:
                os.fchmod(f.fileno(),stat.S_IMODE(original.st_mode))
                os.fsync(f.fileno())
        if file_identity(path)!=identity:
            raise GCodeError('Input changed during processing')
        if not opts.dry_run and destination is not None:
            os.replace(destination,target)
    LOG.info('%s: %d layers, %d transformed moves, %d generated commands, %d reordered runs, %d zigzag pairs, %d rejected pair boundaries',
             opts.mode,layers,writer.modified,writer.generated,writer.reordered,writer.pairs,writer.skipped_pairs)
    LOG.info('Z transitions on travel: %d; clearance lifts: %d; reconstructed wipes: %d; ZAA source moves: %d; local wall caps: %d',writer.carried,writer.lifts,writer.rebuilt_wipes,writer.zaa_moves,writer.local_caps)
    LOG.debug('Merged %d exact collinear generated moves',writer.merged)
    if writer.modified==0:
        LOG.warning('No eligible moves transformed; review slicer markers and selected options')
    if opts.dry_run:
        LOG.info('Dry run: input unchanged')


def main(argv=None):
    opts=arguments(argv)
    logging.basicConfig(level=logging.DEBUG if opts.debug else logging.INFO,format='%(levelname)s: %(message)s',stream=sys.stderr)
    try:
        process_file(opts)
    except (OSError,GCodeError,ValueError,ArithmeticError) as exc:
        LOG.error('%s',exc)
        return 1
    return 0


if __name__=='__main__':
    sys.exit(main())
