#!/usr/bin/env python3
"""Check the SDK selected by the current loader environment without opening USB."""
import argparse
import ctypes
import hashlib
import json
from pathlib import Path


def inspect_sdk(library='librealsense2.so.2.58'):
    result = {'requested_library': library, 'device_opened': False}
    try:
        sdk = ctypes.CDLL(library)
        # These exported methods identify this checkout's hardware-clock polling
        # guard. A matching version string alone does not distinguish the builds.
        symbols = ['_ZNK12librealsense16time_diff_keeper10is_enabledEv',
                   '_ZN12librealsense16time_diff_keeper16add_enabling_optESt10shared_ptrINS_18global_time_optionEE']
        result['polling_guard_present'] = all(hasattr(sdk, name) for name in symbols)
        paths = sorted({line.split()[-1] for line in Path('/proc/self/maps').read_text().splitlines()
                        if '/librealsense2.so' in line})
        result['loaded_libraries'] = [dict(path=p, sha256=hashlib.sha256(Path(p).read_bytes()).hexdigest())
                                      for p in paths]
        result['passed'] = result['polling_guard_present'] and bool(paths)
    except (OSError, AttributeError) as exc:
        result.update(passed=False, error=str(exc))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--library', default='librealsense2.so.2.58')
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    result = inspect_sdk(args.library)
    output = json.dumps(result, indent=2) + '\n'
    if args.output:
        args.output.write_text(output)
    print(output, end='')
    return 0 if result['passed'] else 2


if __name__ == '__main__':
    raise SystemExit(main())
