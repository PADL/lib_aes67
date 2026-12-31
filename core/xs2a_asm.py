#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 PADL Software Pty Ltd. All rights reserved.
"""Rewrites upstream LLVM's assembly for XS1 into what the XMOS tools' assembler accepts and
the XS2A ABI requires, and adds the symbols by which the linker sums the stack a task needs.

    xs2a_asm.py <input.s> <output.s>

The ABI differs in that the stack pointer is always aligned to 8 bytes, so that frames have
an even number of words; that functions are aligned to 4 bytes; and that each starts with a
32-bit ENTSP, which also puts the core in single issue mode.
"""
import re
import sys

FRAME = re.compile(r'^(\s*(entsp|extsp|retsp)\s+)(\d+)(.*)$')
LOAD_SP = re.compile(r'^(\s*ldaw sp, sp)\[(\d+)\](.*)$')
STACK_SLOT = re.compile(r'^(\s*(?:ldw|stw|ldaw)\s+r\d+, sp)\[(\d+)\](.*)$')
CALL = re.compile(r'^\s*bl ([A-Za-z_$.][\w$.]*)\s*$')
INDIRECT_CALL = re.compile(r'^\s*bla ')
ALIAS = re.compile(r'^\s*\.set\s+([A-Za-z_$][\w$.]*),\s*([A-Za-z_$][\w$.]*)\s*$')
RESOURCES = {'nstackwords': None, 'maxcores': 1, 'maxtimers': 0, 'maxchanends': 0}

# A recursive function here sorts or merges the payload formats of an m= line, of which there
# are at most 128, halving them each time.
RECURSION_DEPTH = 8


def fail(message):
    sys.exit(f'{sys.argv[1]}: {message}')


def rewrite_function(name, body):
    """Makes the function's frame even, and its first instruction a 32-bit ENTSP. Returns the
    new body and its frame's size."""
    first = next((l.strip() for l in body
                  if l.strip() and not l.strip().startswith(('.', '#')) and not l.rstrip().endswith(':')), '')
    if any(re.match(r'\s*set sp', l) for l in body):
        fail(f'{name}: dynamic stack frame')
    sizes = {int(m.group(3)) for m in map(FRAME.match, body) if m and int(m.group(3))}
    if len(sizes) > 1:
        fail(f'{name}: frame sizes {sizes}')
    size = next(iter(sizes), 0)
    if size & 1:
        padded = []
        for l in body:
            if (m := FRAME.match(l)) and int(m.group(3)):
                l = f'{m.group(1)}{size + 1}{m.group(4)}'
            if m := LOAD_SP.match(l):
                if int(m.group(2)) != size:
                    fail(f'{name}: {l}')
                l = f'{m.group(1)}[{size + 1}]{m.group(3)}'
            # beyond the frame are the caller's arguments
            if (m := STACK_SLOT.match(l)) and int(m.group(2)) >= size:
                l = f'{m.group(1)}[{int(m.group(2)) + 1}]{m.group(3)}'
            padded.append(l)
        body = padded
        size += 1
    if not first.startswith('entsp'):
        return ['\tENTSP_lu6 0'] + body, size
    return [re.sub(r'^(\s*)entsp ', r'\1ENTSP_lu6 ', l) for l in body], size


def cycles(calls):
    """Tarjan's strongly connected components: the function to its component."""
    index, low, stack, component = {}, {}, [], {}
    sys.setrecursionlimit(10000)

    def visit(v):
        index[v] = low[v] = len(index)
        stack.append(v)
        for w in calls[v]:
            if w not in calls:
                continue
            if w not in index:
                visit(w)
                low[v] = min(low[v], low[w])
            elif w not in component:
                low[v] = min(low[v], index[w])
        if low[v] == index[v]:
            members = stack[stack.index(v):]
            del stack[stack.index(v):]
            for w in members:
                component[w] = members

    for v in calls:
        if v not in index:
            visit(v)
    return component


def usage(functions, aliases, other):
    """What each function needs, in terms of what it calls, as xcc writes it."""
    # what a pointer may point to
    taken = {n for n in functions
             if any(re.search(rf'(?<![\w$.]){re.escape(n)}(?![\w$.])', l) and not CALL.match(l) and '.size' not in l
                    for l in other + [l for body, _ in functions.values() for l in body])}
    calls = {}
    for name, (body, _) in functions.items():
        calls[name] = {m.group(1) for m in map(CALL.match, body) if m}
        if any(map(INDIRECT_CALL.match, body)):
            if not taken:
                fail(f'{name}: calls an unknown function')
            calls[name] |= taken - {name}
    component = cycles(calls)
    out = []
    for name in functions:
        members = component[name]
        callees = sorted(set().union(*(calls[m] for m in members)) - set(members))
        is_recursive = len(members) > 1 or name in calls[name]
        frame = sum(functions[m][1] for m in members) * (RECURSION_DEPTH if is_recursive else 1)
        for what, own in RESOURCES.items():
            terms = [f'{c}.{what}' for c in callees]
            if own is None:
                value = f'(({" $M ".join(terms)}) + {frame})' if terms else str(frame)
            else:
                value = ' $M '.join(terms + [str(own)])
            out += [f'\t.globl\t{name}.{what}', f'\t.weak\t{name}.{what}', f'\t.set\t{name}.{what},{value}']
    for name, target in aliases.items():
        for what in RESOURCES:
            out += [f'\t.globl\t{name}.{what}', f'\t.weak\t{name}.{what}', f'\t.set\t{name}.{what},{target}.{what}']
    return out


def main():
    out, other, functions, aliases = ['\t.issue_mode single'], [], {}, {}
    skipping, name, body = False, None, None
    with open(sys.argv[1]) as f:
        lines = f.read().split('\n')
    for l in lines:
        l = re.sub(r'(\.p2align\s+\d+),.*', r'\1', l)
        if re.search(r'llvm_linker_options|llvm_addrsig|\.section\s+"?\.(linker-options|deplibs|note|llvm)', l):
            skipping = True
            continue
        if skipping and re.match(r'\s*\.(text|section|data|bss)', l):
            skipping = False
        if skipping and re.match(r'\s*\.(set|globl|weak|hidden)\s', l):
            skipping = False  # aliases, which come last
        if m := ALIAS.match(l):
            aliases[m.group(1)] = m.group(2)
        if skipping or re.match(r'\s*\.(addrsig|ident)', l):
            continue
        if m := re.match(r'\s*\.type\s+([^,]+),@function', l):
            name = m.group(1).strip()
        if body is not None:
            if '.cc_bottom' in l:
                functions[name] = rewrite_function(name, body)
                out += functions[name][0] + [l]
                name, body = None, None
            else:
                body.append(l)
            continue
        if name and ':' in l and l.split(':')[0] == name:
            out += ['\t.p2align 2', l]
            body = []
            continue
        if re.match(r'\s*\.(long|word|int)\s', l):
            other.append(l)
        out.append(l)
    if body is not None:
        fail(f'{name}: no end')
    out += usage(functions, aliases, other)
    with open(sys.argv[2], 'w') as f:
        f.write('\n'.join(out).rstrip('\n') + '\n')


main()
