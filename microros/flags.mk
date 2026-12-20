# Candidate micro-ROS library flags; firmware integration remains unqualified.
# Shared ABI inputs for the future Rake/library build boundary.
MCU_FLAGS := -mcpu=cortex-m7 -mthumb -mfloat-abi=hard -mfpu=fpv5-d16

# Section flags, needed so the firmware link with --gc-sections drops unused
# micro-ROS code. Not ABI-critical, but kept equal in firmware and library.
SECTION_FLAGS := -ffunction-sections -fdata-sections

# What the firmware must pass for every translation unit that includes micro-ROS
# headers or links libmicroros.a.
UROS_ABI_FLAGS := $(MCU_FLAGS) $(SECTION_FLAGS)

# Optimisation level used for the LIBRARY only (small footprint). The firmware
# may use another level; this does not change the ABI. Set explicitly in the
# toolchain file, because CMAKE_BUILD_TYPE=Release would otherwise append -O3.
UROS_LIB_OPT := -O2
UROS_LIB_DEFS := -DNDEBUG

# Library only: make embedded __FILE__ strings independent of the build folder.
# The build job substitutes @WORK@ with its (random) work directory.
UROS_LIB_PREFIX_MAP := -ffile-prefix-map=@WORK@=/uros

# Pinned toolchain banner the job must report (checked by the job).
UROS_GCC_VERSION_BANNER := arm-none-eabi-gcc (GNU Arm Embedded Toolchain 10.3-2021.10) 10.3.1 20210824 (release)

print_abi_flags:
	@echo '$(UROS_ABI_FLAGS)'
print_opt:
	@echo '$(UROS_LIB_OPT) $(UROS_LIB_DEFS)'
print_prefix_map:
	@echo '$(UROS_LIB_PREFIX_MAP)'
print_gcc_banner:
	@echo '$(UROS_GCC_VERSION_BANNER)'
.PHONY: print_abi_flags print_opt print_prefix_map print_gcc_banner
