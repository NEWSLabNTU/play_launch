#!/usr/bin/env python3
"""Whether a compiled BPF object's control flow has a loop.

Linux before 5.3, and 5.15 for a loader the kernel does not count as
`bpf_capable`, refuses any back-edge in its CFG check ("back-edge from insn A
to B", play_launch #229), before counting a single instruction. A jump to a
lower address is not one by itself: it closes a loop only if its target can
reach it again. This builds the graph from `llvm-objdump -d` and reports each
edge on a cycle, so `just check` can refuse a loop before a kernel does. It
also refuses a program over 4096 instruction slots, the most such a loader may
load. It reads control flow and size only: the verifier's other refusals (a
pointer ORed, say) are caught by CI's bpf-load job, which loads the program.

usage: bpf_cfg_acyclic.py <object.o> [<section>]
"""
import glob
import os
import re
import shutil
import subprocess
import sys


def find_objdump():
    """llvm-objdump under any of the names distributions give it.

    Ubuntu's llvm-N package ships only llvm-objdump-N on PATH (and the plain
    name in /usr/lib/llvm-N/bin); the unversioned llvm package adds
    /usr/bin/llvm-objdump. Ask the clang that builds the object first, so the
    disassembler matches it when several LLVMs are installed.
    """
    try:
        named = subprocess.run(["clang", "-print-prog-name=llvm-objdump"],
                               capture_output=True, text=True).stdout.strip()
        if os.path.isabs(named) and os.access(named, os.X_OK):
            return named
    except OSError:
        pass
    found = shutil.which("llvm-objdump")
    if found:
        return found
    versioned = sorted(glob.glob("/usr/bin/llvm-objdump-*") +
                       glob.glob("/usr/lib/llvm-*/bin/llvm-objdump"))
    if versioned:
        return versioned[-1]
    sys.exit("llvm-objdump not found: install llvm (or llvm-<N>) beside clang")


obj = sys.argv[1]
section = sys.argv[2] if len(sys.argv) > 2 else None
args = [find_objdump(), "-d", "--no-show-raw-insn", obj]
if section:
    args[2:2] = ["-j", section]
text = subprocess.run(args, check=True, capture_output=True, text=True).stdout

insn = re.compile(r"^\s+(\d+):\s+(.*)$")
prog = {}
for line in text.splitlines():
    m = insn.match(line)
    if m:
        prog[int(m.group(1))] = m.group(2).strip()
if not prog:
    sys.exit(f"{obj}: no instructions found")

# A 16-byte `r = imm ll` occupies two slots; the next index is the successor.
order = sorted(prog)
succ = {}
for i, pc in enumerate(order):
    body = prog[pc]
    nxt = order[i + 1] if i + 1 < len(order) else None
    out = []
    jump = re.search(r"goto ([+-]\d+)", body)
    if body.startswith("exit"):
        out = []
    elif jump:
        target = pc + 1 + int(jump.group(1))
        out.append(target)
        if body.startswith("if ") and nxt is not None:
            out.append(nxt)
    elif nxt is not None:
        out.append(nxt)
    succ[pc] = out

# Iterative DFS with colours: an edge to a node still on the stack closes a loop.
WHITE, GREY, BLACK = 0, 1, 2
colour = {pc: WHITE for pc in order}
loops = []
for root in order[:1]:
    stack = [(root, iter(succ[root]))]
    colour[root] = GREY
    while stack:
        node, it = stack[-1]
        nxt = next(it, None)
        if nxt is None:
            colour[node] = BLACK
            stack.pop()
            continue
        if nxt not in colour:
            sys.exit(f"{obj}: jump from {node} to {nxt}, outside the program")
        if colour[nxt] == GREY:
            loops.append((node, nxt))
        elif colour[nxt] == WHITE:
            colour[nxt] = GREY
            stack.append((nxt, iter(succ[nxt])))

# The kernel counts 8-byte slots (a `r = imm ll` takes two). A loader it does
# not count as bpf_capable may load at most BPF_MAXINSNS of them, which is the
# case the back-edge refusal on 5.15 points to (#229).
MAXINSNS = 4096
slots = order[-1] + (2 if prog[order[-1]].endswith(" ll") else 1)
print(f"{obj}: {slots} instruction slots (limit {MAXINSNS}), {len(loops)} loop edge(s)")
for a, b in loops:
    print(f"  back-edge from insn {a} to {b}: {prog[a]}")
if slots > MAXINSNS:
    print(f"  {slots} slots is over the {MAXINSNS} a loader without bpf_capable may load")
sys.exit(1 if loops or slots > MAXINSNS else 0)
