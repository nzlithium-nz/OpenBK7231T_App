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

# 3) bootheader crystal 40M -> 32M
EFCONF="sdk/OpenBL602/image_conf/bl602/efuse_bootheader_cfg.conf"
if [ -f "$EFCONF" ]; then
	if grep -q '^xtal_type = 4' "$EFCONF"; then
		echo "PREBUILD BL602: setting bootheader xtal_type 4(40M) -> 2(32M)"
		sed -i 's/^xtal_type = 4/xtal_type = 2/' "$EFCONF"
	else
		echo "PREBUILD BL602: note: xtal_type already not 4 in efuse_bootheader_cfg.conf"
	fi
else
	echo "PREBUILD BL602: WARN $EFCONF not found"
fi
# --------------------------------------------------------------------------
