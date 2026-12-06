# This script will be called just before starting build process for BL602
# It allows you to make changes to the SDK, for example..
# For example, you can use changed files in the SDK for the automated build during the checks for a PR without changing the SDK itself:
# So your PR needs a modified define in the SDK, for example ? This script can make this change directly before the build.
#
#
# As an example you will find a script below which will copy all content of the "override"
# directory to the corresponding location in the SDK
#
#DIRNAME=$(dirname $0);
#echo "PREBUILD script! Executed from $DIRNAME!"
# allow whitespace in file or path, so take only newline as seperator
#OFS=$IFS
#IFS='
#'
#for X in $(find platforms/BL602/override/ -type f);do
#	# script is executed from main app directory, so take found file and path as source
#	S=${X};
#	# destination is path stripped from path to override
#	# so inside "override" we have the full path to the file
#	# starting with "sdk/OpenBL602/..."
#	D=${X#platforms/BL602/override/};
#	# if file is present, we replace it, otherwise file is added ...
#	[ -e $D ] && echo "PREBUILD: replacing file\n\t$D\n\twith file\n\t$S" || echo "PREBUILD: adding file\n\t$S\n\tas\n\t$D"
#	cp $S $D;
#done
## restore IFS to whatever it was before ...
#IFS=$OFS
# you can also use all other commands to change files, like
# sed -i "s/#define FOO bar/#define FOO baz/" sdk/OpenBL602/components/bl602/bl602_std/file_to_change.c
# or, let's assume you made a local change to your SDK
# and make a diff from that change (inside sdk/OpenBL602/)
# git diff > ../../platforms/BL602/my_change.diff
# ( or make the diff and copy this file to platforms/BL602)
#
# and then in pre_build.sh you apply this patch with:
#
# patch -p 1 -d sdk/OpenBL602 < platforms/BL602/my_change.diff

LWIP_MK="sdk/OpenBL602/components/network/lwip/bouffalo.mk"

if [ -f "$LWIP_MK" ]; then
	if grep -q 'src/apps/mdns' "$LWIP_MK"; then
		echo "PREBUILD BL602: lwIP mdns source already enabled"
	else
		echo "PREBUILD BL602: enabling lwIP mdns source"
		sed -i 's@src/apps/mqtt@src/apps/mqtt src/apps/mdns@' "$LWIP_MK"
	fi
else
	echo "PREBUILD BL602: WARN lwip component makefile not found: $LWIP_MK"
fi

# --- NZL debug/crystal patches --------------------------------------------
# The DALY BL602 dongle has a 32MHz crystal and its only usable debug adapter
# is a classic CP2102 (<=1Mbaud). The SDK logs at 2000000 which that adapter
# cannot read. Drop the stdio/log console to 115200 so it is readable, and set
# the bootheader crystal to 32M (xtal_type 4=40M -> 2=32M).

# 1) hardcoded early stdio console baud (printf path)
BFL_MAIN="sdk/OpenBL602/components/platform/soc/bl602/bl602/bfl_main.c"
if [ -f "$BFL_MAIN" ]; then
	if grep -q 'uart_stdio, 0, 16, 7, 2000000' "$BFL_MAIN"; then
		echo "PREBUILD BL602: setting stdio console 2000000 -> 115200 in bfl_main.c"
		sed -i 's/uart_stdio, 0, 16, 7, 2000000/uart_stdio, 0, 16, 7, 115200/' "$BFL_MAIN"
	else
		echo "PREBUILD BL602: WARN uart_stdio 2000000 decl not found in $BFL_MAIN"
	fi
else
	echo "PREBUILD BL602: WARN $BFL_MAIN not found"
fi

# 2) device-tree /dev/ttyS0 baud (vfs console path) - only ttyS0 is 2000000
DTS="sdk/OpenBL602/image_conf/bl602/bl_factory_params_IoTKitA_40M.dts"
if [ -f "$DTS" ]; then
	if grep -q 'baudrate = <2000000>' "$DTS"; then
		echo "PREBUILD BL602: setting dts ttyS0 baudrate 2000000 -> 115200"
		sed -i 's/baudrate = <2000000>/baudrate = <115200>/' "$DTS"
	else
		echo "PREBUILD BL602: note: no 2000000 baudrate in dts (already patched?)"
	fi
else
	echo "PREBUILD BL602: WARN $DTS not found"
fi

# NOTE: the DALY dongle crystal is 40 MHz (native xtal_type=4) - do NOT force
# 32M; that was the original bricking mistake. Leave the bootheader at 40M.

# 3) Partition resize for BLE headroom (Phase 1).
# The 484K 'media' (LittleFS) is unused here ("lfs absent"); reclaim it and grow
# the FW slots so a WiFi+BLE app fits: slot0 (XIP run) 0xC8000->0x100000 (1MB),
# slot1 (OTA compressed staging) 0x88000->0x90000 (576K). PSM/KEY/DATA/factory
# stay at their original offsets so no config/cal partition moves.
PART="sdk/OpenBL602/image_conf/bl602/partition_cfg_2M.toml"
if [ -f "$PART" ]; then
	echo "PREBUILD BL602: rewriting partition table for BLE headroom (1MB FW slot0)"
	cat > "$PART" <<'TOML'
[pt_table]
address0 = 0xE000
address1 = 0xF000

[[pt_entry]]
type = 0
name = "FW"
device = 0
address0 = 0x10000
size0 = 0x100000
address1 = 0x110000
size1 = 0x90000
len = 0

[[pt_entry]]
type = 1
name = "mfg"
device = 0
address0 = 0x1A0000
size0 = 0x10000
address1 = 0
size1 = 0
len = 0

[[pt_entry]]
type = 2
name = "media"
device = 0
address0 = 0x1B0000
size0 = 0x39000
address1 = 0
size1 = 0
len = 0

[[pt_entry]]
type = 3
name = "PSM"
device = 0
address0 = 0x1E9000
size0 = 0x8000
address1 = 0
size1 = 0
len = 0

[[pt_entry]]
type = 4
name = "KEY"
device = 0
address0 = 0x1F1000
size0 = 0x2000
address1 = 0
size1 = 0
len = 0

[[pt_entry]]
type = 5
name = "DATA"
device = 0
address0 = 0x1F3000
size0 = 0x5000
address1 = 0
size1 = 0
len = 0

[[pt_entry]]
type = 6
name = "factory"
device = 0
address0 = 0x1F8000
size0 = 0x8000
address1 = 0
size1 = 0
len = 0
TOML
else
	echo "PREBUILD BL602: WARN partition toml not found: $PART"
fi
# --------------------------------------------------------------------------

# --- NZL Phase 2: enable BLE peripheral (advertise + GATT) -----------------
# The bl602_sharedApp target already includes components/network/ble/ble_common.mk
# but ships with CONFIG_BT:=0 and, unlike the SDK's BLE demos, its Makefile lacks
# the controller+host link components. Here we: (1) drop in our peripheral source,
# (2) add the BLE link components under CONFIG_BT, (3) flip the BT config flags,
# (4) call OBK_BLE_Start() right after Main_Init() (WiFi fw already up -> coexist).
SA="sdk/OpenBL602/customer_app/bl602_sharedApp"
SAD="$SA/bl602_sharedApp"
BLE_SRC="platforms/BL602/obk_ble.c"

# (1) peripheral source into the app dir (sharedApp compiles all .c in it)
if [ -f "$BLE_SRC" ]; then
	echo "PREBUILD BL602: installing obk_ble.c into sharedApp"
	cp "$BLE_SRC" "$SAD/obk_ble.c"
else
	echo "PREBUILD BL602: WARN $BLE_SRC not found"
fi

# (2) link the controller + host stack when CONFIG_BT=1 (std = full controller;
#     switch to blecontroller_602_m0s1 if flash/RAM gets tight - peripheral-only, lighter)
MKF="$SA/Makefile"
if [ -f "$MKF" ]; then
	if grep -q 'blecontroller_602_std blestack' "$MKF"; then
		echo "PREBUILD BL602: Makefile BLE components already present"
	else
		echo "PREBUILD BL602: adding BLE link components to sharedApp Makefile"
		sed -i '/INCLUDE_COMPONENTS += $(PROJECT_NAME)/a ifeq ($(CONFIG_BT),1)\nINCLUDE_COMPONENTS += blecontroller_602_std blestack\nendif' "$MKF"
	fi
else
	echo "PREBUILD BL602: WARN sharedApp Makefile not found: $MKF"
fi

# (3) flip BT flags: enable, peripheral role, one connection
PC="$SA/proj_config.mk"
if [ -f "$PC" ]; then
	if grep -q '^CONFIG_BT:=1' "$PC"; then
		echo "PREBUILD BL602: proj_config CONFIG_BT already enabled"
	else
		echo "PREBUILD BL602: enabling CONFIG_BT peripheral in proj_config.mk"
		# CONFIG_BT_STACK_CLI:=0 is REQUIRED: ble_common.mk defaults it to 1 (?=1),
		# which pulls in blestack's ble_cli_cmds.c -> needs cli.h (cli component we
		# don't include). Setting it 0 here (proj_config is read first) excludes the
		# BLE CLI sources: builds clean + lighter. No debug CLI needed on the dongle.
		sed -i 's/^CONFIG_BT:=0/CONFIG_BT:=1\nCONFIG_BT_PERIPHERAL:=1\nCONFIG_BT_CONN:=1\nCONFIG_BT_STACK_CLI:=0/' "$PC"
	fi
else
	echo "PREBUILD BL602: WARN proj_config.mk not found: $PC"
fi

# (4) start BLE right after Main_Init()
MAIN="$SAD/main.c"
if [ -f "$MAIN" ]; then
	if grep -q 'OBK_BLE_Start();' "$MAIN"; then
		echo "PREBUILD BL602: main.c already calls OBK_BLE_Start()"
	else
		echo "PREBUILD BL602: hooking OBK_BLE_Start() after Main_Init() in main.c"
		sed -i 's/^[[:space:]]*Main_Init();/&\n\textern void OBK_BLE_Start(void);\n\tOBK_BLE_Start();/' "$MAIN"
	fi
else
	echo "PREBUILD BL602: WARN sharedApp main.c not found: $MAIN"
fi
# --------------------------------------------------------------------------

# --- NZL Mode A: BLE-CENTRAL BRIDGE (opt-in via env NZL_BLE_BRIDGE=1) -------
# Lets the dongle read the BMS over the BMS's OWN BLE (dongle = central) and
# serve the app over WiFi (/nzl/*). See platforms/BL602/BLE_CENTRAL_BRIDGE.md.
# OFF by default: obk_ble_central.c is an empty translation unit without the
# define, and no central/observer roles are added -> the shipping wired build is
# byte-identical. The bridge CI (nzl-jkbms-bl602-bridge.yaml) sets the env var.
BLE_CENTRAL_SRC="platforms/BL602/obk_ble_central.c"
if [ -f "$BLE_CENTRAL_SRC" ]; then
	echo "PREBUILD BL602: installing obk_ble_central.c into sharedApp"
	cp "$BLE_CENTRAL_SRC" "$SAD/obk_ble_central.c"
else
	echo "PREBUILD BL602: WARN $BLE_CENTRAL_SRC not found"
fi

if [ "$NZL_BLE_BRIDGE" = "1" ]; then
	echo "PREBUILD BL602: NZL_BLE_BRIDGE=1 -> enabling BLE central+observer and -DNZL_BLE_BRIDGE"
	# (a) enable central + observer roles for the stack build (peripheral stays on
	#     for setup/config; CONFIG_BT_CONN stays 1 -> single link at a time, Mode A).
	if [ -f "$PC" ] && ! grep -q '^CONFIG_BT_CENTRAL:=1' "$PC"; then
		printf '\nCONFIG_BT_CENTRAL:=1\nCONFIG_BT_OBSERVER:=1\n' >> "$PC"
	fi
	# (b) global -DNZL_BLE_BRIDGE so BOTH the OpenBeken src (drv_jkbms.c, symlinked
	#     into shared/src) AND the platform BLE files (obk_ble*.c) see it. Injected
	#     next to the global -DPLATFORM_BL602 in the SDK's project.mk.
	PRJ="sdk/OpenBL602/make_scripts_riscv/project.mk"
	if [ -f "$PRJ" ] && ! grep -q 'DNZL_BLE_BRIDGE' "$PRJ"; then
		sed -i 's/CFLAGS += -DPLATFORM_BL602=1/CFLAGS += -DPLATFORM_BL602=1\nCFLAGS += -DNZL_BLE_BRIDGE=1\nCFLAGS += -DCONFIG_BT_RX_BUF_LEN=517\nCFLAGS += -DCONFIG_BT_RX_BUF_COUNT=8/'   "$PRJ"
		sed -i 's/CXXFLAGS += -DPLATFORM_BL602=1/CXXFLAGS += -DPLATFORM_BL602=1\nCXXFLAGS += -DNZL_BLE_BRIDGE=1/' "$PRJ"
	else
		echo "PREBUILD BL602: note project.mk already carries -DNZL_BLE_BRIDGE (or not found)"
	fi

	# (c) RX-path diagnostics: patch the SDK host stack (conn.c/att.c) to count
	#     where inbound ATT notifications are dropped, surfaced at /nzl/bmsdbg.
	#     Localizes the multi-fragment-notification drop (sniffer proved the pack
	#     streams full data; frames=0 means our host loses it on receive).
	RXDBG_DIFF="platforms/BL602/nzl_rxdbg.diff"
	CONNC="sdk/OpenBL602/components/network/ble/blestack/src/host/conn.c"
	if [ -f "$RXDBG_DIFF" ]; then
		if grep -q 'g_nzl_acl_calls' "$CONNC" 2>/dev/null; then
			echo "PREBUILD BL602: rxdbg instrumentation already present"
		else
			echo "PREBUILD BL602: applying rxdbg instrumentation patch"
			patch -p1 -d sdk/OpenBL602 < "$RXDBG_DIFF" || { echo "PREBUILD BL602: ERROR rxdbg patch failed"; exit 1; }
		fi
	else
		echo "PREBUILD BL602: WARN rxdbg diff not found: $RXDBG_DIFF"
	fi
fi
# --------------------------------------------------------------------------
