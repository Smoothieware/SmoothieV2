# Dispatched build jobs

Scripts run as whole jobs on ni-vm with the pinned GCC 10.3 toolchain. Each
expects its inputs as files in the job's working directory and writes evidence
to `result/`.

| Script | Inputs | Checks |
|---|---|---|
| `stage-library.sh` | parent project `microros/fetch-vendor.sh` output (source tar, wheelhouse) | Stages the `library-gcc10.sh` job root (with `apply_candidates.py`, which applies every locked patch, and `verify-toolchain-custody.py`) and checks the source tar hash |
| `library-gcc10.sh` | `vendor/uros-jazzy-src.tar` (`library.source_archive_sha256` in `microros/build-profile.json`), `microros/` patches, metadata and port, `ros2/smoothie_interfaces` | Builds `libmicroros.a`; two clean runs must give `library.archive_sha256` |
| `parity.sh` | `mainstream.tar` (`git archive e9eef522`), `mainstream-fixes.tar` (plus the heap and module-registry fixes), `fork.tar`, `gitmeta.tar` (fixed one-commit repo) | Fork without `MICROROS` equals mainstream plus fixes byte for byte at -O2; debug images must have identical symbol addresses and sizes; their remaining byte differences (known `__LINE__` immediates and trailing MD5) are listed in `result/debug-cmp.txt` |
| `contracts.sh` | `fork.tar`, `lib.tar` (`libmicroros.a`, `include/`), `mainstream.tar`, `gitmeta.tar` | Links `TEST_microros_contracts` with `MICROROS=1` (default and debug); all-tests build without micro-ROS fails exactly as mainstream does |

Before running `library-gcc10.sh`, verify the source archive with
`check_archive_sources.py --workspace dev_ws --workspace mcu_ws`.
