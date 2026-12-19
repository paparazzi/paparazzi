#!/usr/bin/env python3
#
# Copyright (C) 2026 Ewoud Smeur
#
# This file is part of paparazzi.
#
# paparazzi is free software; you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation; either version 2, or (at your option)
# any later version.
#
# paparazzi is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with paparazzi; see the file COPYING.  If not, see
# <http://www.gnu.org/licenses/>.

'''
Convert stabilization_indi airframe files to the control effectiveness per
normalized command (STABILIZATION_INDI_EFF_U_NORMALIZED).

This is a migration tool: remove it together with the EFF_U_NORMALIZED flag
(and the #error in stabilization_indi.c) a few releases after its introduction.

The control effectiveness of stabilization_indi used to be given per 1000 PPRZ
units of command (INDI_G_SCALING). It is now given per normalized command, i.e.
per MAX_PPRZ (9600): for a motor from 0 to full throttle, for a servo from
neutral to full deflection. This script:
- multiplies by 9600/1000 = 9.6: G1, G1_ROLL/PITCH/YAW/THRUST/THRUST_X, G2, the
  forward values G1_*_FWD and FWD_G1*, and the values of eff_scheduling_cyfoam
  and eff_scheduling_falcon,
- multiplies SQUARED_ROLL_EFF (eff_scheduling_cyfoam, per command squared) by
  9600^2/1000 = 92160,
- removes STABILIZATION_INDI_ADAPTIVE_MU,
- adds STABILIZATION_INDI_EFF_U_NORMALIZED = TRUE.

Only files with G1 or G1_ROLL in the STABILIZATION_INDI_ section are changed,
so airframes of stabilization_indi_simple (G1_P/Q/R) are left alone. Files are
edited as text: formatting, comments and 'f' suffixes are kept and the
arithmetic is exact. Commented-out values are converted too, so they are still
right when uncommented.

Usage:
  indi_eff_u_normalized.py AIRFRAME.xml [...]   convert in place
  indi_eff_u_normalized.py --all                 convert every airframe in conf/airframes
  indi_eff_u_normalized.py -n ...                dry run: only report
  indi_eff_u_normalized.py --check REV [...]     verify converted files against git revision REV
'''

import argparse
import difflib
import os
import re
import subprocess
import sys
from dataclasses import dataclass, field
from decimal import Decimal

FACTOR = Decimal(9600) / Decimal(1000)
FACTOR_SQUARED = Decimal(9600) * Decimal(9600) / Decimal(1000)

FLAG = 'STABILIZATION_INDI_EFF_U_NORMALIZED'
FLAG_LINE = '<define name="EFF_U_NORMALIZED" value="TRUE" description="G1, G2 per normalized command (MAX_PPRZ)"/>'
ADAPTIVE_MU = 'STABILIZATION_INDI_ADAPTIVE_MU'
INDI_G1 = {'STABILIZATION_INDI_G1', 'STABILIZATION_INDI_G1_ROLL'}

# full define names (section prefix + name) that are scaled in every converted file
SCALED = {'STABILIZATION_INDI_' + n for n in [
    'G1', 'G1_ROLL', 'G1_PITCH', 'G1_YAW', 'G1_THRUST', 'G1_THRUST_X', 'G2',
    'G1_ROLL_FWD', 'G1_PITCH_FWD', 'G1_YAW_FWD', 'G1_THRUST_FWD']} | \
    {'FWD_G1', 'FWD_G1_ROLL', 'FWD_G1_PITCH', 'FWD_G1_YAW', 'FWD_G1_THRUST'}
# names that are only scaled when the file loads the module that uses them
MODULE_SCALED = {
    'eff_scheduling_cyfoam': {'PITCH_EFF_AT_60', 'YAW_EFF_AT_60', 'CE_PITCH_A', 'CE_PITCH_B',
                              'CE_YAW_A', 'CE_YAW_B', 'INDI_THRUST_ON_PITCH_EFF'},
    'eff_scheduling_falcon': {'EFF_PITCH_A', 'EFF_YAW_A'},
}
MODULE_SQUARED = {'eff_scheduling_cyfoam': {'SQUARED_ROLL_EFF'}}

COMMENT = re.compile(r'<!--.*?-->', re.S)
SECTION = re.compile(r'<section\b([^>]*)>(.*?)</section>', re.S)
DEFINE = re.compile(r'<define\b([^>]*?)(?:/>|>(.*?)</define>)', re.S)
FIELD_VALUE = re.compile(r'<field\b[^>]*?\bvalue="([^"]*)"')
NUMBER = re.compile(r'(?<![\w.])(?:([-+])(\s*))?((?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?)([fF]?)(?![\w.])')


def attr(attrs, name):
    m = re.search(r'\b%s="([^"]*)"' % name, attrs)
    return m.group(1) if m else None


@dataclass
class Define:
    name: str           # full name: section prefix + name
    start: int          # span of the element
    end: int
    commented: bool
    values: list = field(default_factory=list)  # spans of the value attributes


@dataclass
class Airframe:
    text: str
    defines: list
    modules: set

    def factor(self, d):
        '''scale factor of a define, None if it is not converted'''
        if d.name in SCALED:
            return FACTOR
        bare = d.name
        for mod, names in MODULE_SCALED.items():
            if bare in names and mod in self.modules:
                return FACTOR
        for mod, names in MODULE_SQUARED.items():
            if bare in names and mod in self.modules:
                return FACTOR_SQUARED
        return None

    def active(self, names):
        return [d for d in self.defines if not d.commented and d.name in names]

    def is_indi(self):
        return bool(self.active(INDI_G1))

    def is_converted(self):
        return bool(self.active({FLAG}))


def parse(text):
    comments = [m.span() for m in COMMENT.finditer(text)]
    decommented = COMMENT.sub(lambda m: re.sub(r'[^\n]', ' ', m.group(0)), text)
    sections = []
    for m in SECTION.finditer(decommented):
        sections.append((m.start(), m.end(), attr(m.group(1), 'prefix') or ''))
    modules = set(re.findall(r'<module\s+name="([^"]+)"', decommented))
    defines = []
    for m in DEFINE.finditer(text):
        name = attr(m.group(1), 'name')
        if name is None:
            continue
        prefix = next((p for a, b, p in sections if a <= m.start() < b), '')
        d = Define(prefix + name, m.start(), m.end(), any(a <= m.start() < b for a, b in comments))
        v = re.search(r'\bvalue="([^"]*)"', m.group(1))
        if v:
            d.values.append((m.start(1) + v.start(1), m.start(1) + v.end(1)))
        if m.group(2) is not None:
            for f in FIELD_VALUE.finditer(m.group(2)):
                d.values.append((m.start(2) + f.start(1), m.start(2) + f.end(1)))
        defines.append(d)
    return Airframe(text, defines, modules)


def scalable(value):
    '''the value only holds numbers, braces, commas and spaces'''
    return re.fullmatch(r'[\s{},]*', NUMBER.sub('', value)) is not None and NUMBER.search(value)


def scale_number(num, factor):
    d = Decimal(num) * factor
    if 'e' in num.lower():
        return str(d.normalize())
    s = format(d.normalize(), 'f')
    if '.' in num and '.' not in s:
        s += '.' if num.endswith('.') else '.0'
    return s


def scale_value(value, factor):
    '''scale every number of a value, keeping columns aligned where there is room'''
    out = ''
    pos = 0
    for m in NUMBER.finditer(value):
        sign, space, num, suffix = m.group(1) or '', m.group(2) or '', m.group(3), m.group(4)
        new = sign + space + scale_number(num, factor) + suffix
        out += value[pos:m.start()]
        grow = len(new) - len(m.group(0))
        pad = len(out) - len(out.rstrip(' '))
        if pad > 0 and grow > 0:
            out = out[:len(out) - min(grow, pad - 1)]
        elif pad > 0 and grow < 0:
            out += ' ' * -grow
        out += new
        pos = m.end()
    return out + value[pos:]


def numbers(value):
    return [(m.group(1) or '', m.group(3), m.group(4)) for m in NUMBER.finditer(value)]


def line_bounds(text, start, end):
    a = text.rfind('\n', 0, start) + 1
    b = text.find('\n', end)
    return a, (len(text) if b < 0 else b + 1)


def convert(text):
    '''returns (new text, list of messages); new text is None if the file is not converted'''
    af = parse(text)
    if not af.is_indi():
        return None, ['not a stabilization_indi airframe (no STABILIZATION_INDI_G1 or G1_ROLL), skipped']
    if af.is_converted():
        return None, ['already converted (%s present), skipped' % FLAG]
    msgs = []
    edits = []  # (start, end, replacement)
    for d in af.defines:
        factor = af.factor(d)
        if factor is None:
            continue
        for a, b in d.values:
            value = text[a:b]
            if not scalable(value):
                if not d.commented:
                    return None, ['cannot convert %s = "%s": convert this file by hand' % (d.name, value)]
                msgs.append('left commented-out %s = "%s" as it is' % (d.name, value))
                continue
            edits.append((a, b, scale_value(value, factor)))
    for d in af.active({ADAPTIVE_MU}):
        a, b = line_bounds(text, d.start, d.end)
        rest = (text[a:d.start] + text[d.end:b]).strip()
        if rest == '' or COMMENT.fullmatch(rest):
            edits.append((a, b, ''))
        else:
            edits.append((d.start, d.end, ''))
    # flag in front of the first G1 define, above the comment lines right before it
    g1 = min(af.active(INDI_G1), key=lambda d: d.start)
    a, _ = line_bounds(text, g1.start, g1.end)
    indent = re.match(r'[ \t]*', text[a:]).group(0)
    while a > 0:
        pa, _ = line_bounds(text, a - 1, a - 1)
        prev = text[pa:a].strip()
        if not (prev.startswith('<!--') and prev.endswith('-->')):
            break
        a = pa
    edits.append((a, a, indent + FLAG_LINE + '\n'))
    for m in re.finditer(r'[^\n]*(?:INDI_G_SCALING|G_SCALING)[^\n]*', text):
        msgs.append('line %d mentions the old scaling, update by hand: %s'
                    % (text.count('\n', 0, m.start()) + 1, m.group(0).strip()))
    new = text
    for a, b, rep in sorted(edits, key=lambda e: (e[0], e[1]), reverse=True):
        new = new[:a] + rep + new[b:]
    return new, msgs


def masked_lines(text, af, drop):
    '''text with the numbers of the converted values masked and the defines in drop removed'''
    edits = []
    for d in af.defines:
        if af.factor(d) is not None:
            for a, b in d.values:
                if scalable(text[a:b]):
                    edits.append((a, b, re.sub(r'\s+', '', NUMBER.sub('#', text[a:b]))))
        if not d.commented and d.name in drop:
            a, b = line_bounds(text, d.start, d.end)
            rest = (text[a:d.start] + text[d.end:b]).strip()
            edits.append((a, b, '') if rest == '' or COMMENT.fullmatch(rest) else (d.start, d.end, ''))
    for a, b, rep in sorted(edits, reverse=True):
        text = text[:a] + rep + text[b:]
    return text.splitlines()


def check_file(old, new):
    '''compare an airframe at the old revision with its converted version, returns (errors, notes)'''
    errors, notes = [], []
    af_old, af_new = parse(old), parse(new)
    if len(af_new.active({FLAG})) != 1:
        errors.append('%s is not defined once' % FLAG)
    if af_new.active({ADAPTIVE_MU}):
        errors.append('%s still defined' % ADAPTIVE_MU)
    vals_old = [(d.name, d.commented, old[a:b], af_old.factor(d)) for d in af_old.defines
                if af_old.factor(d) is not None for a, b in d.values]
    vals_new = [(d.name, d.commented, new[a:b]) for d in af_new.defines
                if af_new.factor(d) is not None for a, b in d.values]
    if [v[:2] for v in vals_old] != [v[:2] for v in vals_new]:
        errors.append('the converted defines differ: %s / %s' % ([v[0] for v in vals_old], [v[0] for v in vals_new]))
    else:
        for (name, commented, vo, factor), (_, _, vn) in zip(vals_old, vals_new):
            if not scalable(vo):
                if vo != vn:
                    errors.append('%s = "%s" could not be converted but changed to "%s"' % (name, vo, vn))
                continue
            no, nn = numbers(vo), numbers(vn)
            ok = len(no) == len(nn) and all(so == sn and fo == fn and Decimal(xn) == Decimal(xo) * factor
                                            for (so, xo, fo), (sn, xn, fn) in zip(no, nn))
            if not ok:
                errors.append('%s: "%s" is not "%s" times %s' % (name, vn, vo, factor))
    lo = masked_lines(old, af_old, {ADAPTIVE_MU})
    ln = masked_lines(new, af_new, {FLAG})
    for tag, i1, i2, j1, j2 in difflib.SequenceMatcher(None, lo, ln, autojunk=False).get_opcodes():
        if tag == 'equal':
            continue
        def code(lines):
            return [c for c in (COMMENT.sub('', l).rstrip() for l in lines) if c.strip()]
        if code(lo[i1:i2]) == code(ln[j1:j2]):
            notes.append('comment changed: %s -> %s' % (' | '.join(l.strip() for l in lo[i1:i2]),
                                                         ' | '.join(l.strip() for l in ln[j1:j2])))
        else:
            errors.append('other change: %s -> %s' % (lo[i1:i2], ln[j1:j2]))
    return errors, notes


def git(*args):
    return subprocess.run(['git', *args], check=True, capture_output=True, text=True).stdout


def check(rev, files):
    root = git('rev-parse', '--show-toplevel').strip()
    os.chdir(root)
    if not files:
        files = sorted(set(git('ls-tree', '-r', '--name-only', rev, 'conf/airframes').split()) |
                       set(git('diff', '--name-only', rev, '--', 'conf/airframes').split()))
        files = [f for f in files if f.endswith('.xml')]
    failed = 0
    converted = 0
    for f in files:
        try:
            old = git('show', '%s:%s' % (rev, f))
        except subprocess.CalledProcessError:
            old = None
        new = open(f).read() if os.path.exists(f) else None
        if old is None or new is None:
            print('%s: added or removed since %s' % (f, rev))
            continue
        if not parse(old).is_indi():
            if old != new:
                print('%s: changed, but not a stabilization_indi airframe' % f)
            continue
        errors, notes = check_file(old, new)
        converted += 1
        for n in notes:
            print('%s: %s' % (f, n))
        for e in errors:
            print('%s: ERROR %s' % (f, e))
        failed += bool(errors)
    print('%d stabilization_indi airframes checked against %s, %d with errors' % (converted, rev, failed))
    return failed == 0


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0],
                                     formatter_class=argparse.RawDescriptionHelpFormatter,
                                     epilog=__doc__.split('\n\n', 1)[1])
    parser.add_argument('files', nargs='*', help='airframe files')
    parser.add_argument('--all', action='store_true', help='all airframe files in conf/airframes')
    parser.add_argument('-n', '--dry-run', action='store_true', help='only report, change nothing')
    parser.add_argument('--check', metavar='REV',
                        help='verify the files (default: all stabilization_indi airframes) against git revision REV')
    args = parser.parse_args()

    if args.check:
        sys.exit(0 if check(args.check, args.files) else 1)

    files = args.files
    if args.all:
        root = git('rev-parse', '--show-toplevel').strip()
        files += [os.path.join(root, f) for f in git('-C', root, 'ls-files', 'conf/airframes').split()
                  if f.endswith('.xml')]
    if not files:
        parser.error('no airframe files given')
    done = errors = 0
    for f in files:
        text = open(f).read()
        new, msgs = convert(text)
        quiet = args.all and new is None and msgs[0].startswith('not a')
        if not quiet:
            for m in msgs:
                print('%s: %s' % (f, m))
        if new is None:
            errors += msgs[0].startswith('cannot')
            continue
        done += 1
        if args.dry_run:
            sys.stdout.writelines(difflib.unified_diff(text.splitlines(True), new.splitlines(True), f, f))
        else:
            with open(f, 'w') as fh:
                fh.write(new)
            print('%s: converted' % f)
    print('%d file(s) %s, %d could not be converted' % (done, 'to convert' if args.dry_run else 'converted', errors))
    sys.exit(1 if errors else 0)


if __name__ == '__main__':
    main()
