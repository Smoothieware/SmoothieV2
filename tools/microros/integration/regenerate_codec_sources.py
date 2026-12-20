#!/usr/bin/env python3
"""Regenerate package codecs for fast diagnostics against an existing runtime.

This deliberately mixed link is a generator regression check, not qualification
of a clean library build. The complete library must subsequently be rebuilt.
Invoke inside the hash-checked, offline generator environment on ni-vm.
"""
import argparse
import json
from pathlib import Path
import sys


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--workspace', type=Path, required=True)
    parser.add_argument('--package', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--package-name', default='smoothie_interfaces')
    parser.add_argument('--only-interface', action='append', default=[])
    args = parser.parse_args()
    rosidl = args.workspace / 'mcu_ws/ros2/rosidl'
    for directory in rosidl.iterdir():
        if directory.is_dir():
            sys.path.insert(0, str(directory))
    generator = args.workspace / 'mcu_ws/uros/rosidl_typesupport_microxrcedds/rosidl_typesupport_microxrcedds_c'
    sys.path.insert(0, str(generator))
    from rosidl_adapter import convert_to_idl
    from rosidl_typesupport_microxrcedds_c import generate_typesupport_microxrcedds_c
    args.output.mkdir(parents=True)
    adapted = args.output / 'idl'
    adapted.mkdir()
    sources = sorted([*args.package.glob('msg/*.msg'), *args.package.glob('srv/*.srv'),
                      *args.package.glob('action/*.action')])
    if args.only_interface:
        selected = set(args.only_interface)
        known = {str(source.relative_to(args.package)) for source in sources}
        if selected - known:
            raise ValueError('unknown diagnostic interface subset')
        sources = [source for source in sources if str(source.relative_to(args.package)) in selected]
    if not sources:
        raise ValueError('no interface sources to regenerate')
    tuples = []
    for source in sources:
        path = convert_to_idl(args.package, args.package_name, source.relative_to(args.package), adapted)
        tuples.append(str(adapted) + ':' + str(path.relative_to(adapted)))
    arguments = args.output / 'generator.json'
    arguments.write_text(json.dumps({
        'package_name': args.package_name, 'idl_tuples': tuples,
        'output_dir': str(args.output / args.package_name),
        'template_dir': str(generator / 'resource'),
        'target_dependencies': [str(generator / 'resource/msg__type_support_c.c.em')],
        'ros_interface_files': [str(source) for source in sources],
    }))
    generate_typesupport_microxrcedds_c(str(arguments))
    files = sorted((args.output / args.package_name).rglob('*__type_support_c.c'))
    if len(files) != len(sources):
        raise RuntimeError('codec regeneration did not cover the exact interface-file inventory')
    print(json.dumps({'type': 'result', 'check': 'diagnostic_codec_regeneration',
                      'interface_files': len(sources), 'generated_c_files': len(files),
                      'clean_library_qualification': False}))


if __name__ == '__main__':
    main()
