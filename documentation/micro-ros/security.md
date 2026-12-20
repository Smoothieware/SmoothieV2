# Security and network limits

micro-ROS on the Smoothieboard has **no authentication and no encryption**.
Anyone who can send UDP to the board's Agent port, or join the same DDS
domain as the Agent, can read every topic and, when control is enabled in
`config.ini`, take the lease and move the machine. The lease stops two
cooperating clients from fighting over the machine. It does not stop an
attacker.

## Use only on a trusted network

- Put the board and the Agent host on a dedicated network or VLAN, with no
  route from the internet or from guest devices.
- Filter the Agent's UDP port (default 8888) on the host firewall so that
  only the board's address can reach it, and the board's ROS traffic only
  reaches the Agent host. Example with nftables, board at 192.168.10.50:
  `nft add rule inet filter input ip saddr != 192.168.10.50 udp dport 8888 drop`.
- Close the DDS side too. DDS discovery uses UDP 7400 and up (the exact range
  depends on `ROS_DOMAIN_ID`; domain 0 uses 7400 to 7500 and 9000 and up).
  Allow it only on the loopback interface or on the interface of the ROS
  hosts that should see the board, for example with nftables:
  `nft add rule inet filter input iifname != "lo" ip saddr != 192.168.10.0/24 udp dport 7400-7500 drop`.
- The board's own services (HTTP, FTP, telnet) are not part of this
  protocol; block them on the same VLAN rules when they are not needed.
- The DDS side of the Agent uses the normal ROS 2 discovery. Use a
  `ROS_DOMAIN_ID` not used by other robots, and
  `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` (Jazzy) or a dedicated
  network interface when other ROS 2 systems share the LAN.
- Give every board its own `domain_id` and its own Agent (and Agent
  port). The firmware creates its endpoints at the ROS root (`/info`,
  `/control`, ...); `device_name` names only the node, so two boards in
  one domain would answer the same service names.

## On the board

- Everything that moves or changes the machine is off until enabled:
  `allow_control = true` and then, per family, `allow_motion`, `allow_heaters`,
  `allow_outputs`, `allow_tools`, `allow_jobs`, `allow_config`,
  `allow_gcode` (`configuration.md`). A read-only board is the default.
- Pins, clocks, the Ethernet PHY and the network settings cannot be changed
  over ROS (`jobs-and-configuration.md`). Firmware update, file deletion
  and shell commands are not reachable (`gcode-compatibility.md`).
- The kill button, `M112` on any console and `ros takeover` (console
  command that ends a ROS client's control) always work, whatever a ROS client does. A lost lease halts the machine.
- File uploads over FTP and the web interface stay open while a ROS client
  holds control, as in mainstream Smoothieware. They write files on the SD
  card but never move or heat the machine, and they do not pass the console
  admission check (the FTP server is separate C code). Two writers to the
  same file at once (an upload and a ROS `config/save` or job, for example)
  are not locked against each other: the SD file system is built without
  file locking, as in mainstream. Do not upload over a file a ROS client is
  using, and block FTP and HTTP at the firewall when they are not needed.
  Starting an upload from a console with `M28` is refused under ROS control.
- The MCU side of micro-ROS (XRCE-DDS client) has no DDS Security. ROS 2
  SROS2 on the host protects only the host's DDS side, not the board link.

## Host defaults

The host tools (`host.md`) are read-only unless started with
`control_enabled:=true`, never re-acquire a lost lease by themselves and
never replay a request after a board restart. The examples never energise
heaters, motors or tools unless you edit them to.
