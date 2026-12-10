#!/usr/bin/env python3
"""Save your own menuconfig settings to sdkconfig.local, so a pull never loses them.

Run it in esp32/ with ESP-IDF loaded (get_idf), after setting things up the way you like
with `idf.py menuconfig`:

    python3 tools/save_local_config.py

It makes a fresh configuration from sdkconfig.defaults alone (in a temporary folder, your
build is not touched), compares it with your sdkconfig, and writes every option you changed
to sdkconfig.local. The build reads sdkconfig.local on top of sdkconfig.defaults whenever a
new sdkconfig is made, and git ignores it, so your Wi-Fi password stays on your computer.

    python3 tools/save_local_config.py --dry-run   # only print what it would save
"""
import argparse
import json
import os
import re
import subprocess
import sys
import tempfile

LINE = re.compile(r'^(CONFIG_\w+)=(.*)$')
NOT_SET = re.compile(r'^# (CONFIG_\w+) is not set$')

# Options that only describe the build machine or tools, never worth saving.
SKIP = ('CONFIG_IDF_INIT_VERSION', 'CONFIG_IDF_TARGET_', 'CONFIG_SOC_')


def read_config(path):
    """Option name -> value as written in the file ('n' for "is not set")."""
    opts = {}
    with open(path) as f:
        for line in f:
            line = line.rstrip('\n')
            m = LINE.match(line)
            if m:
                opts[m.group(1)] = m.group(2)
                continue
            m = NOT_SET.match(line)
            if m:
                opts[m.group(1)] = 'n'
    return opts


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--dry-run', action='store_true', help='print the settings instead of writing sdkconfig.local')
    ap.add_argument('idf_args', nargs='*', help='extra idf.py arguments, after --')
    args = ap.parse_args()

    project = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    mine = os.path.join(project, 'sdkconfig')
    if not os.path.exists(mine):
        sys.exit('No sdkconfig in %s: run idf.py menuconfig (or a build) first.' % project)

    with tempfile.TemporaryDirectory() as tmp:
        fresh = os.path.join(tmp, 'sdkconfig')
        defaults = os.path.join(project, 'sdkconfig.defaults')
        cmd = ['idf.py', '-C', project, '-B', os.path.join(tmp, 'build'),
               '-D', 'SDKCONFIG=' + fresh, '-D', 'SDKCONFIG_DEFAULTS=' + defaults] + args.idf_args + ['reconfigure']
        print('Making a default configuration to compare with (takes about a minute)...')
        r = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        if r.returncode != 0 or not os.path.exists(fresh):
            print(r.stdout[-3000:])
            sys.exit('idf.py reconfigure failed. Is ESP-IDF loaded in this terminal (get_idf)?')
        base = read_config(fresh)
        # Only options you can set in menuconfig (ones with a prompt); hidden ones follow from those.
        shown = set()

        def walk(items):
            for it in items:
                if it.get('name') and it.get('title'):
                    shown.add('CONFIG_' + it['name'])
                walk(it.get('children') or [])

        with open(os.path.join(tmp, 'build', 'config', 'kconfig_menus.json')) as f:
            walk(json.load(f))

    current = read_config(mine)
    changed = []
    for name, value in current.items():
        if name.startswith(SKIP) or name not in base or name not in shown or base[name] == value:
            continue
        changed.append('# %s is not set' % name if value == 'n' else '%s=%s' % (name, value))

    text = ('# Your own settings, written by tools/save_local_config.py. Not in git.\n'
            '# Applied on top of sdkconfig.defaults whenever a new sdkconfig is made.\n'
            + ''.join(line + '\n' for line in changed))
    if args.dry_run:
        sys.stdout.write(text)
        return
    with open(os.path.join(project, 'sdkconfig.local'), 'w') as f:
        f.write(text)
    print('Saved %d setting(s) to sdkconfig.local:' % len(changed))
    for line in changed:
        print('  ' + (re.sub(r'(PASSWORD\w*=).*', r'\1"..."', line)))


if __name__ == '__main__':
    main()
