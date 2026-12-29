#!/usr/bin/env python3
#
# Copyright (c) 2026 Realtek Semiconductor Corp.
# SPDX-License-Identifier: Apache-2.0

"""
Rename the `.text.<func>` input section of the listed functions in Zephyr-built
archives, so that the .ramfunc output section claims them.

The generic `*(".text.*")` rule of the main linker script comes before .ramfunc,
so the rename is what lets .ramfunc claim them.

Each placement file is one group, named after the file. Its functions go to
.ramfunc.<group>.
"""

import argparse
import json
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

# GCC appends these to a function's section name when it clones the function.
CLONE_SUFFIX = re.compile(r'\.(constprop|isra|part|cold|lto_priv)(\.\d+)?')


def load_json5(path):
    """Parse the small JSON5 subset used by the placement file."""
    text = Path(path).read_text(encoding='utf-8')
    text = re.sub(r'/\*.*?\*/', '', text, flags=re.DOTALL)
    text = re.sub(r'//[^\n]*', '', text)
    text = re.sub(r',(\s*[}\]])', r'\1', text)
    text = re.sub(r'([{\[,])\s*([A-Za-z_]\w*)\s*:', r'\1 "\2":', text)
    try:
        return json.loads(text)
    except json.JSONDecodeError as e:
        sys.exit(f'{path}: JSON5 parse error: {e}')


def load_placements(paths):
    """Return {func: section} from the placement files."""
    placements = {}
    for path in paths:
        group = Path(path).stem
        for entry in load_json5(path):
            if entry.keys() != {'func'} or not entry['func']:
                sys.exit(f'{path}: entry takes "func" and nothing else: {entry}')
            func, section = entry['func'], f'.ramfunc.{group}'
            if placements.get(func, section) != section:
                sys.exit(f'{path}: {func} is already assigned to {placements[func]}')
            placements[func] = section
    return placements


def run(cmd, cwd=None):
    result = subprocess.run(cmd, cwd=cwd, capture_output=True, text=True)
    if result.returncode != 0:
        sys.exit(f'{" ".join(map(str, cmd))} failed:\n{result.stderr}')
    return result.stdout


def section_names(objdump, target):
    """Return {member basename: [section names]} for an object or an archive."""
    out = {}
    member = Path(target).name
    for line in run([objdump, '-h', target]).splitlines():
        m = re.match(r'^(\S+):\s+file format', line)
        if m:
            # Archive members are printed by name, a plain object by full path.
            member = Path(m.group(1)).name
            continue
        tokens = line.split()
        if len(tokens) > 2 and tokens[0].isdigit():
            out.setdefault(member, []).append(tokens[1])
    return out


def func_of(section, prefix):
    """`.text.foo.constprop.0` with prefix `.text.` -> `foo`"""
    return CLONE_SUFFIX.split(section[len(prefix) :], maxsplit=1)[0]


def to_rename(sections, placements, groups):
    """Return [(old, new)] for the sections that need renaming."""
    out = []
    for section in sections:
        if section.startswith('.text.'):
            func = func_of(section, '.text.')
            if func in placements:
                out.append((section, placements[func] + section[len('.text') :]))
            continue
        # Renamed by an earlier run: follow the list if the entry moved or is gone.
        for group in groups:
            prefix = f'.ramfunc.{group}.'
            if section.startswith(prefix):
                target = placements.get(func_of(section, prefix), '.text')
                if target != f'.ramfunc.{group}':
                    out.append((section, f'{target}.{section[len(prefix) :]}'))
    return out


def placed(sections, placements):
    """Functions found, whether still in `.text.<func>` or already renamed."""
    found = set()
    for section in sections:
        if section.startswith('.text.'):
            func = func_of(section, '.text.')
            if func in placements:
                found.add(func)
        for func, target in placements.items():
            if section.startswith(target + '.') and func_of(section, target + '.') == func:
                found.add(func)
    return found


def process_archive(archive, placements, groups, tools, tmp_root, verbose):
    """Rename sections in one archive. Returns the set of functions found."""
    all_sections = [s for secs in section_names(tools['objdump'], archive).values() for s in secs]
    found = placed(all_sections, placements)
    if not to_rename(all_sections, placements, groups):
        # Already renamed, or none of the listed functions is in here.
        return found

    work = Path(tempfile.mkdtemp(dir=tmp_root))

    # Plain `ar x` writes same-named members to one file and loses all but the
    # last, so extract each member into its own directory: `ar xN <n>` picks
    # the n-th member of that name.
    seen = {}
    extracted = []
    for member in run([tools['ar'], 't', archive]).split():
        seen[member] = seen.get(member, 0) + 1
        slot = work / str(len(extracted))
        slot.mkdir()
        run([tools['ar'], 'xN', str(seen[member]), archive, member], cwd=slot)
        extracted.append(slot / member)

    for obj in extracted:
        sections = section_names(tools['objdump'], obj).get(obj.name, [])
        renames = to_rename(sections, placements, groups)
        if not renames:
            continue
        args = []
        for old, new in renames:
            args += ['--rename-section', f'{old}={new}']
            if verbose:
                print(f'section_rename: {archive.name}({obj.name}): {old} -> {new}')
        run([tools['objcopy'], *args, obj])

    # Rebuild in the original member order, then the symbol index.
    rebuilt = work / archive.name
    run([tools['ar'], 'qcD', rebuilt, *extracted])
    run([tools['ar'], 's', rebuilt])
    shutil.move(rebuilt, archive)
    shutil.rmtree(work)
    return found


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument('--config', required=True, nargs='+', help='JSON5 placement files')
    parser.add_argument('--ar', required=True)
    parser.add_argument('--objcopy', required=True)
    parser.add_argument('--objdump', required=True)
    parser.add_argument('--stamp', required=True, help='touched on success')
    parser.add_argument(
        '--strict', action='store_true', help='fail if a listed function is not found'
    )
    parser.add_argument('--verbose', action='store_true')
    parser.add_argument('archives', nargs='+')
    args = parser.parse_args()

    placements = load_placements(args.config)
    # Every list next to the given ones, including those this build leaves out.
    groups = sorted({p.stem for c in args.config for p in Path(c).parent.glob('*.json5')})
    tools = {'ar': args.ar, 'objcopy': args.objcopy, 'objdump': args.objdump}

    found = set()
    with tempfile.TemporaryDirectory(prefix='section_rename_') as tmp_root:
        for archive in map(Path, args.archives):
            if archive.is_file():
                found |= process_archive(archive, placements, groups, tools, tmp_root, args.verbose)

    missing = sorted(set(placements) - found)
    for func in missing:
        print(
            f'section_rename: note: {func}: no .text.{func} section found '
            f'(inlined, not built, or misspelled)',
            file=sys.stderr,
        )
    if missing and args.strict:
        sys.exit(1)

    Path(args.stamp).touch()


if __name__ == '__main__':
    main()
