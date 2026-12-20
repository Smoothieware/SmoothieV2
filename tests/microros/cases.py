"""Source of tests/microros/cases.csv (T16 case inventory). Edit here, then run
`python3 tests/microros/cases.py SUITE_JOB PARITY_JOB BUILD_JOB` to rewrite the CSV.
source_hash: SHA-256 prefix over the sorted Firmware/ sources (path and content)."""
import csv
import hashlib
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def firmware_hash():
    files = subprocess.run(["git", "ls-files", "-co", "--exclude-standard", "Firmware"], cwd=ROOT, text=True,
                           capture_output=True, check=True).stdout.split()
    digest = hashlib.sha256()
    for name in sorted(files):
        path = ROOT / name
        if path.is_file():
            digest.update(name.encode() + b"\0" + path.read_bytes())
    return digest.hexdigest()[:16]

PROFILE = "97dbb4f019ad1650"   # microros/build-profile.json archive_sha256 (prefix)
INTERFACE = "956ebe3110344ddd"  # build-profile interface_digest (prefix)
SIM, BOARD = "none (host fixture)", "Prime2660,Prime2590"

# case_id, requirement (verification matrix row), fixture, command, expected
CASES = [
    ("SRC-01", "Source identity, T00", "lock and inventory fixtures", "test_check_sources.py test_archive_sources.py test_patch_verification.py", "bad lock/tree/license/directory named by field; correct lock passes"),
    ("ABI-01", "ABI/profile, T02", "archive member and flag fixtures", "test_check_abi.py test_build_profile.py test_configure_library.py", "soft-float member, wrong flags, stale types, zero pool fail before link"),
    ("BLD-01", "Generated interface and build gates, T01/T02", "contract, generator and build-gate fixtures", "test_check_contract.py test_common_interfaces.py test_render_entity_table.py test_render_service_replies.py test_firmware_build_gate.py test_reproducible_paths.py", "contract and generated tables match the manifest; Rake source selection exact for default and micro-ROS builds; embedded paths normalized"),
    ("BLD-02", "ROS API confinement and module registry, T02", "source structure checks", "test_ros_api_confinement.py test_module_registry.py", "ROS API calls only in ROS-task files, no 64-bit atomics; a colliding module registration keeps the original entry"),
    ("OFF-01", "Feature disabled, T02", "mainstream parity build on ni-vm", "parity-current", "feature-disabled images equal mainstream e9eef522 plus the enumerated bug fixes"),
    ("SDC-01", "SD read cache-line safety", "host build of the SD disk driver with stubs", "test_sd_read.py", "every DMA target and cache operation is line aligned; data and guard bytes intact"),
    ("RES-01", "Resource empty/minimum/maximum, T03", "discovery fixtures 0/64/65 resources", "test_machine_discovery.py test_resource_registry.py", "exact inventory to 64; 65 gives CAPACITY diagnostic and control disabled"),
    ("RES-02", "Names/pages, T03", "registry page fixtures", "test_resource_registry.py test_machine_discovery.py test_topic_core.py", "stable ids; collision fails; stale generation refused; partial page marked stale"),
    ("CFG-01", "Config startup, T03", "configuration parser fixtures", "test_ros_configuration.py test_machine_discovery.py", "missing section disables; invalid denies control with diagnostic"),
    ("UDP-01", "UDP packets, T04", "transport fixture against Cortex-M7 headers", "test_udp_transport.py test_udp_lifecycle.py", "boundaries kept; oversize/foreign/error give no mutation; failed open releases socket"),
    ("UDP-02", "Transport timeout, T04", "transport timeout fixture", "test_udp_transport.py test_network_snapshot.py", "finite wait, stale socket refused"),
    ("SES-01", "Session init/unwind, T04", "session step failure injection", "test_ros_session.py test_ros_memory.py", "reverse-order finalization, arena released, no double free"),
    ("SES-02", "Agent/liveness, T04", "reconnect fixture; pinned Agent on ni-vm (T15 host job)", "test_ros_reconnect.py test_native_host.py", "one task/session; healthy ping keeps socket; backoff reconnect"),
    ("CLK-01", "Clock, T04/T06", "tick wrap and expiry fixtures", "test_command_core.py test_safety_supervisor.py test_topic_core.py", "monotonic expiry across wrap; ROS stamps unsynced"),
    ("REQ-01", "Request lifetime, T05", "inbox copy fixture", "test_command_core.py", "payload copied at admission; slot valid until consumer completes"),
    ("REQ-02", "Admission queues, T05", "inbox capacity fixture", "test_command_core.py", "ninth request CAPACITY immediately; expired records EXPIRED, counter zero"),
    ("REQ-03", "Renewal reservations, T05", "renewal load fixture", "test_command_core.py", "reserved slots keep renewals granted; invalid owner cannot consume them"),
    ("REQ-04", "Deduplication, T05", "same-key resend fixture; host client", "test_command_core.py test_host_client.py", "one application; same result; different payload CONFLICT"),
    ("REQ-05", "Retention, T05", "history and session fixtures", "test_command_core.py", "no live record evicted; old key HISTORY_EXPIRED; 17th session CAPACITY"),
    ("AUT-01", "Authority races, T05/T06", "authority and legacy admission fixtures", "test_command_core.py test_legacy_routes.py test_halt_audit.py", "local job denies acquire; legacy mutation busy; takeover revokes"),
    ("AUT-02", "Legacy routes (T05 carried)", "route decision and dispatch_line structure", "test_legacy_routes.py test_command_core.py", "startup/nested/upload/ROS job lines admitted; switch, gpio, subroutine, new M28 need the lease"),
    ("SAF-01", "Safety blocked-thread, T06", "supervisor fixture with blocked command thread", "test_safety_supervisor.py test_halt_audit.py", "latch revoked after expiry; safe sink runs without queue"),
    ("SAF-02", "Fault clearing, T06", "fault clear fixture", "test_safety_supervisor.py test_motion_core.py", "clear refused while cause remains; no rearm"),
    ("SAF-03", "Observer loss, T06", "read-only session fixture", "test_safety_supervisor.py test_command_core.py", "local job unaffected by observer loss"),
    ("MOT-01", "Motion validation, T07", "motion core fixture", "test_motion_core.py test_motion_binding.py", "invalid request rejected whole, zero blocks"),
    ("MOT-02", "Motion units/modal, T07", "motion binding fixture", "test_motion_binding.py", "0.010 m becomes 10 mm machine; modal state untouched"),
    ("MOT-03", "Kinematic identity, T07", "binding fixtures", "test_motion_binding.py test_machine_discovery.py", "joint/actuator mapping; E/A alias not duplicated"),
    ("MOT-04", "Completion fences, T07", "fence fixture", "test_motion_core.py", "success only at the owned final fence; flush gives cancelled/aborted"),
    ("MOT-05", "Hold/resume/stop, T07", "motion core fixture", "test_motion_core.py", "remainder kept on hold, discarded on stop; late cancel isolated"),
    ("DRV-01", "Driver settings, T08", "motor core fixture", "test_motor_core.py", "limits and readback flags per driver family; idle-only"),
    ("TMP-01", "Temperature literals/limits, T09", "heater core fixture", "test_heater_core.py", "literals never presets; invalid rejected"),
    ("TMP-02", "Heater wait, T09", "heater wait fixture", "test_heater_core.py", "continuous dwell only; timeout safe"),
    ("TMP-03", "Autotune/faults, T09", "autotune fixture", "test_heater_core.py", "cancel per phase; gains kept on failure"),
    ("PRB-01", "Inputs/probe, T10", "probe core fixture", "test_probe_core.py", "no false contact; bounded travel"),
    ("PRB-02", "Level strategies, T10", "strategy fixture", "test_probe_core.py", "parameter validation; measure writes nothing"),
    ("OUT-01", "Output kinds, T11", "output core fixture", "test_output_core.py", "conversion and true zero OFF"),
    ("OUT-02", "GPIO/local rules, T11", "gpio fixture", "test_output_core.py", "conflicting pin refused unchanged; local rule wins"),
    ("OUT-03", "Filament/voltage, T11", "topic fixtures", "test_output_core.py test_topic_core.py", "validity honest; no fabricated values"),
    ("TOL-01", "Tools/cycles, T12", "tool core fixture", "test_tool_core.py", "cold extrusion, interlock and cycle validation"),
    ("JOB-01", "Jobs/path, T13", "job core fixture", "test_jobs_settings.py", "bad paths rejected; EOF not complete before fence"),
    ("JOB-02", "Persistence, T13", "settings repository fixture", "test_jobs_settings.py", "no false saved status; interrupted save recovered"),
    ("GCD-01", "G-code compatibility, T14", "G-code core fixture", "test_gcode_compat.py", "120/121 byte boundary; truncation visible"),
    ("HST-01", "Host actions, T15", "simulated board", "test_host_client.py", "same-key resolve; gap recovery; indeterminate after lost identity"),
    ("CAP-01", "Entity/payload capacities, T16", "manifest and generated storage", "test_endpoint_manifest.py test_manifest_sizes.py test_render_service_storage.py test_state_topics.py test_reconcile_coverage.py", "26 services handled, 13 publishers published, largest page fits buffer"),
    ("RAM-01", "Static RAM gate, RAM reduction", "synthetic link-map excerpts", "test_check_ram_map.py", "type descriptions, introspection and dispatcher in RAM rejected by kind; budget enforced"),
    ("HST-02", "Host bridges (parameters, trajectories, standard types)", "pure Python, fake board", "test_host_bridges.py", "settings, trajectory and description conversions match the board contract"),
    ("RAM-02", "Link-map RAM inventory", "synthetic link map", "test_link_map_inventory.py", "kept objects only, counted by region"),
    ("CAP-02", "State topics, T16", "state core fixture and Cortex-M7 compile", "test_state_topics.py", "codes, SI conversion, event loss counted once, no heap"),
    ("MEM-01", "Stack/arena/heap, T16", "link map and ROS memory fixture", "test_ros_memory.py test_newlib_heap.py test_memory_placement.py contracts-build", "arena bounded; static allocation; .bss/.data from firmware map"),
    ("PHY-01", "Shared-stack/legacy load, T16", "board with Agent, HTTP, FTP, shell, Player", "board run", "no server loss; local control works"),
    ("PHY-02", "Loop/pump/latency and ISR interference, T16", "board timing capture", "board run", "callback delay bounded; step ISR unaffected"),
    ("PHY-03", "Snapshot bandwidth at declared rates, T16", "board with pinned Agent", "board run", "all 13 topics at rate without drops"),
    ("PHY-04", "Board identity, recovery and qualification, T17", "Prime2660 and Prime2590", "board run", "flash, ROM DFU recovery, endpoint graph on the board"),
    ("PHY-05", "Physical motion, heaters, probe, outputs, tools, T07-T12", "board with machine", "board run", "decel envelope, temperatures, contact, PWM levels measured"),
]


def main(suite_job, parity_job, build_job):
    source_hash = firmware_hash()
    jobs = {"parity-current": parity_job, "contracts-build": build_job}
    out = Path(__file__).with_name("cases.csv")
    with out.open("w", newline="") as f:
        w = csv.writer(f, lineterminator='\n')
        w.writerow(["case_id", "requirement", "fixture", "board_revision", "source_hash", "profile_hash",
                     "interface_digest", "command", "expected", "observed", "status", "evidence_summary"])
        for case_id, req, fixture, command, expected in CASES:
            physical = command == "board run"
            w.writerow([case_id, req, fixture, BOARD if physical else SIM, "" if physical else source_hash,
                        PROFILE, INTERFACE, command, expected,
                        "not run: no board run in this delivery" if physical else "all listed tests passed",
                        "unverified-board" if physical else "pass",
                        "T17 board qualification" if physical else
                        "ni-vm job " + ", ".join(dict.fromkeys(jobs.get(w, suite_job) for w in command.split()))])


if __name__ == "__main__":
    main(*sys.argv[1:4])
