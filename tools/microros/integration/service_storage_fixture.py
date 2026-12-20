"""Synthetic codec fill for every bounded MCU service message, never machine input.

Use the independent codec fixture inventory, not the backing renderer's parsed
model. Every generated root uses the production backing type and real codec.
"""
from pathlib import Path
from codec_fixture_model import inventory, TYPE, PRIMITIVES, resolve
from endpoint_manifest import SERVICE_TYPES


def emit(package: Path, destination: Path):
    messages = inventory(package)
    roots = [messages[f"smoothie_interfaces/srv/{name}_{suffix}"]
             for name in SERVICE_TYPES.values() for suffix in ("Request", "Response")]
    selected = {}

    def visit(message):
        if message.key in selected:
            return
        selected[message.key] = message
        for declaration, _ in message.fields:
            base, _, _ = TYPE.fullmatch(declaration).groups()
            if base not in PRIMITIVES and base != "string":
                visit(messages[resolve(base, message.package)])

    for message in roots:
        visit(message)
    lines = sorted({f"#include <smoothie_interfaces/srv/detail/{root.file}__rosidl_typesupport_microxrcedds_c.h>"
                    for root in roots})
    for message in selected.values():
        lines.append(f"static void fill_static_{message.ctype}({message.ctype} &value, bool maximum);")
    for message in selected.values():
        lines += [f"static void fill_static_{message.ctype}({message.ctype} &value, bool maximum) {{",
                  "    (void)maximum;"]
        for declaration, name in message.fields:
            base, bound, array = TYPE.fullmatch(declaration).groups()
            expression = "value." + name
            if array is not None:
                sequence = array.startswith("<=")
                count = int(array.removeprefix("<="))
                if sequence:
                    lines += [f"    if({expression}.capacity != {count}) finish(30);",
                              f"    {expression}.size = maximum ? {count} : 0;"]
                    limit, access = expression + ".size", expression + ".data[i]"
                else:
                    limit, access = str(count), expression + "[i]"
                lines.append(f"    for(size_t i = 0; i < {limit}; ++i) {{")
            else:
                access = expression
            if base == "string":
                if not bound:
                    raise ValueError("unbounded service fixture string")
                lines.append(f"        text({access}, maximum ? {int(bound)} : 0);")
            elif base in PRIMITIVES:
                lines.append(f"        {access} = maximum ? 1 : 0;")
            else:
                child = messages[resolve(base, message.package)]
                lines.append(f"        fill_static_{child.ctype}({access}, maximum);")
            if array is not None:
                lines.append("    }")
        lines.append("}")
    lines.append("static void run_all_service_codecs() {")
    for root in roots:
        lines += ["    {", f"        Storage_{root.ctype} source, target;",
                  "        source.bind(); target.bind();",
                  "        for(unsigned maximum = 0; maximum < 2; ++maximum) {",
                  f"            fill_static_{root.ctype}(source.value, maximum);",
                  f"            roundtrip(SUPPORT({root.name}), &source.value, &target.value);",
                  "        }", "    }"]
    lines.append("}")
    with destination.open("x") as output:
        output.write("\n".join(lines) + "\n")
    return len(roots)
