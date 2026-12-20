"""Generate synthetic min/max-storage fixtures, never production machine values.

This inventory includes generated service events even though the firmware does
not presently advertise service introspection. External unbounded frame IDs use
a stated test cap; they do not become bounded production interfaces.
"""
from dataclasses import dataclass
from pathlib import Path
import re


PRIMITIVES = {'bool', 'byte', 'char', 'float32', 'float64',
              'int8', 'uint8', 'int16', 'uint16', 'int32', 'uint32', 'int64', 'uint64'}
TYPE = re.compile(r'^(\w+(?:/\w+){0,2})(?:<=(\d+))?(?:\[(<=\d+|\d*)\])?$')


@dataclass(frozen=True)
class Message:
    package: str
    category: str
    name: str
    file: str
    fields: tuple

    @property
    def key(self):
        return f'{self.package}/{self.category}/{self.name}'

    @property
    def ctype(self):
        return self.key.replace('/', '__')


def snake(name):
    return re.sub(r'([a-z0-9])([A-Z])', r'\1_\2',
                  re.sub(r'([A-Z]+)([A-Z][a-z])', r'\1_\2', name)).lower()


def fields(text):
    result = []
    for line in text.splitlines():
        line = line.split('#', 1)[0].strip()
        if not line:
            continue
        declaration = line.split()
        if len(declaration) != 2:
            raise ValueError(f'unsupported fixture declaration: {line}')
        kind, name = declaration
        if '=' in name:
            continue
        if not TYPE.fullmatch(kind) or not re.fullmatch(r'\w+', name):
            raise ValueError(f'unsupported fixture field: {line}')
        result.append((kind, name))
    return tuple(result)


def inventory(package, standard_sources=None):
    messages = {}

    def add(pkg, category, name, file, declaration):
        message = Message(pkg, category, name, file, fields(declaration))
        if message.key in messages:
            raise ValueError(f'duplicate fixture type: {message.key}')
        messages[message.key] = message

    # Match the pinned external definitions, verified by compiling their actual
    # generated structures and codecs. Only Header.frame_id is unbounded here.
    external = {
        ('builtin_interfaces', 'Time'): 'int32 sec\nuint32 nanosec',
        ('unique_identifier_msgs', 'UUID'): 'uint8[16] uuid',
        ('std_msgs', 'Header'): 'builtin_interfaces/Time stamp\nstring frame_id',
        ('sensor_msgs', 'Temperature'): 'std_msgs/Header header\nfloat64 temperature\nfloat64 variance',
        ('service_msgs', 'ServiceEventInfo'): 'uint8 event_type\nbuiltin_interfaces/Time stamp\nuint8[16] client_gid\nint64 sequence_number',
    }
    for (pkg, name), declaration in external.items():
        add(pkg, 'msg', name, snake(name), declaration)
    if standard_sources:
        for pkg, names in {'sensor_msgs': ['JointState'],
                           'diagnostic_msgs': ['DiagnosticArray', 'DiagnosticStatus', 'KeyValue']}.items():
            for name in names:
                path = standard_sources / pkg / 'msg' / (name + '.msg')
                add(pkg, 'msg', name, snake(name), path.read_text())

    def service(category, name, file, request, response):
        add('smoothie_interfaces', category, name + '_Request', file, request)
        add('smoothie_interfaces', category, name + '_Response', file, response)
        add('smoothie_interfaces', category, name + '_Event', file,
            'service_msgs/ServiceEventInfo info\n'
            f'smoothie_interfaces/{category}/{name}_Request[<=1] request\n'
            f'smoothie_interfaces/{category}/{name}_Response[<=1] response')

    for path in sorted(package.glob('msg/*.msg')):
        add('smoothie_interfaces', 'msg', path.stem, snake(path.stem), path.read_text())
    for path in sorted(package.glob('srv/*.srv')):
        request, response = path.read_text().split('---')
        service('srv', path.stem, snake(path.stem), request, response)
    for path in sorted(package.glob('action/*.action')):
        goal, result, feedback = path.read_text().split('---')
        name, file = path.stem, snake(path.stem)
        for suffix, declaration in [('Goal', goal), ('Result', result), ('Feedback', feedback)]:
            add('smoothie_interfaces', 'action', name + '_' + suffix, file, declaration)
        service('action', name + '_SendGoal', file,
                f'unique_identifier_msgs/UUID goal_id\nsmoothie_interfaces/action/{name}_Goal goal',
                'bool accepted\nbuiltin_interfaces/Time stamp')
        service('action', name + '_GetResult', file, 'unique_identifier_msgs/UUID goal_id',
                f'int8 status\nsmoothie_interfaces/action/{name}_Result result')
        add('smoothie_interfaces', 'action', name + '_FeedbackMessage', file,
            f'unique_identifier_msgs/UUID goal_id\nsmoothie_interfaces/action/{name}_Feedback feedback')
    return messages


def resolve(base, package='smoothie_interfaces'):
    parts = base.split('/')
    if len(parts) == 1:
        return package + '/msg/' + base
    if len(parts) == 2:
        return parts[0] + '/msg/' + parts[1]
    return base


def verify_headers(messages, headers):
    """Fail if generated fields or callback inventory drift from fixture input."""
    expected_callbacks = set()
    actual_callbacks = set()
    for message in messages.values():
        prefix = headers / message.package / message.category / 'detail' / message.file
        source = Path(str(prefix) + '__struct.h').read_text()
        source = re.sub(r'/\*.*?\*/|//[^\n]*', '', source, flags=re.DOTALL)
        structures = dict(re.findall(r'typedef struct (\w+)\s*\{(.*?)\}\s*\1;', source, re.DOTALL))
        if message.ctype not in structures:
            raise ValueError('missing generated fixture structure: ' + message.key)
        names = []
        for declaration in structures[message.ctype].split(';'):
            if not declaration.strip():
                continue
            match = re.fullmatch(r'\s*\w+\s+(\w+)(?:\[\d+\])?\s*', declaration)
            if not match:
                raise ValueError('unsupported generated fixture member: ' + declaration)
            names.append(match[1])
        expected_names = [name for _, name in message.fields] or ['structure_needs_at_least_one_member']
        if names != expected_names:
            raise ValueError('generated fixture fields differ: ' + message.key)
        if message.package == 'smoothie_interfaces':
            expected_callbacks.add(message.ctype)
            callback = Path(str(prefix) + '__rosidl_typesupport_microxrcedds_c.h').read_text()
            actual_callbacks.update(re.findall(r'size_t max_serialized_size_(\w+)\(', callback))
    if actual_callbacks != expected_callbacks:
        raise ValueError('generated callback inventory differs from fixture inventory')


def emit(package, output, headers, selected=(), standard_sources=None, profile=None):
    messages = inventory(package, standard_sources)
    verify_headers(messages, headers)
    emitted = []
    includes = set()
    for message in messages.values():
        prefix = f'{message.package}/{message.category}/detail/{message.file}'
        includes.update([f'#include "{prefix}__functions.h"',
                         f'#include "{prefix}__rosidl_typesupport_microxrcedds_c.h"'])
    emitted.extend(sorted(includes))
    emitted.append('#include "rosidl_runtime_c/primitives_sequence_functions.h"')
    for message in messages.values():
        emitted.append(f'static void fill_{message.ctype}({message.ctype} *value, bool maximum);')

    def bounded(key, stack=()):
        if key in stack:
            raise ValueError('recursive fixture type: ' + key)
        for declaration, _ in messages[key].fields:
            base, bound, array = TYPE.fullmatch(declaration).groups()
            if array == '':
                return False
            if base == 'string' and bound is None:
                return False
            if base not in PRIMITIVES and base != 'string' and not bounded(resolve(base, messages[key].package), (*stack, key)):
                return False
        return True

    for message in messages.values():
        emitted.append(f'static void fill_{message.ctype}({message.ctype} *value, bool maximum) {{')
        emitted.append('  (void)value; (void)maximum;')
        for declaration, name in message.fields:
            base, bound, array = TYPE.fullmatch(declaration).groups()
            caps = (profile or {}).get('field_caps', {}).get(message.key + '.' + name, {})
            expression = f'value->{name}'
            if base == 'string':
                element = 'rosidl_runtime_c__String'
            elif base in PRIMITIVES:
                element = 'rosidl_runtime_c__' + base
            else:
                element = messages[resolve(base, message.package)].ctype
            if array is not None:
                sequence = array.startswith('<=') or array == ''
                length = caps['sequence'] if array == '' else int(array.removeprefix('<='))
                if sequence:
                    emitted.append(f'  {element}__Sequence__fini(&{expression});')
                    emitted.append(f'  if (!{element}__Sequence__init(&{expression}, maximum ? {length} : 0)) finish(97);')
                    count, access = expression + '.size', expression + '.data[i]'
                else:
                    count, access = str(length), expression + '[i]'
                emitted.append(f'  for (size_t i = 0; i < {count}; ++i) {{')
            else:
                access = expression
            if base == 'string':
                # Explicit synthetic frame-id cap, not a maximum for its schema.
                emitted.append(f"    text(&{access}, maximum ? {int(bound) if bound else caps.get('string', 32)} : 0, 'x');")
            elif base in PRIMITIVES:
                emitted.append(f'    {access} = maximum ? 1 : 0;')
            else:
                emitted.append(f'    fill_{element}(&{access}, maximum);')
            if array is not None:
                emitted.append('  }')
        emitted.append('}')
    targets = [message for message in messages.values() if message.package == 'smoothie_interfaces']
    if standard_sources:
        targets += [messages['sensor_msgs/msg/JointState'], messages['diagnostic_msgs/msg/DiagnosticArray']]
    if selected:
        missing = set(selected) - {message.name for message in targets}
        if missing:
            raise ValueError('unknown fixture types: ' + ', '.join(sorted(missing)))
        targets = [message for message in targets if message.name in selected]
    emitted.append('static void run_full_inventory(void) {')
    for message in targets:
        emitted.append(f'  CHECK_CODEC_PACKAGE({message.package}, {message.name}, {message.category}, fill_{message.ctype}, {str(bounded(message.key)).lower()});')
    emitted.append('}')
    output.write_text('\n'.join(emitted) + '\n')
    return {message.name for message in targets}
