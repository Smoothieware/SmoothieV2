"""Board endpoint names (copy of tools/microros/endpoint_manifest.py, which the
tests compare it with), so the installed package needs no source tree."""

SERVICE_TYPES = {
    'bed_level/run': 'Level',
    'capabilities': 'ListResources',
    'config/get': 'GetSetting',
    'config/save': 'SaveSettings',
    'config/set': 'SetSetting',
    'control': 'Control',
    'cycles/run': 'RunCycle',
    'extruders/control': 'ExtruderControl',
    'faults/control': 'FaultControl',
    'gcode/send': 'SendGcode',
    'gpio': 'Gpio',
    'heaters/control': 'HeaterControl',
    'info': 'GetInfo',
    'jobs/control': 'JobControl',
    'jobs/list': 'ListJobs',
    'lifecycle': 'SetLifecycle',
    'motion/control': 'MotionControl',
    'motion/home': 'Home',
    'motion/move': 'Move',
    'motors/control': 'MotorControl',
    'operations/cancel': 'CancelOperation',
    'operations/get': 'GetOperation',
    'outputs/control': 'OutputControl',
    'probe/run': 'Probe',
    'requests/get': 'GetRequest',
    'tools/control': 'ToolControl',
}

READ_SERVICES = {'capabilities', 'config/get', 'info', 'jobs/list', 'operations/get', 'requests/get'}

HOST_ACTIONS = {
    'bed_level/run_action': 'Level',
    'heaters/autotune_action': 'HeaterAutotune',
    'heaters/wait_action': 'HeaterWait',
    'jobs/run_action': 'RunJob',
    'motion/home_action': 'Home',
    'motion/move_action': 'Move',
    'probe/run_action': 'Probe',
    'tools/select_action': 'SelectTool',
}
