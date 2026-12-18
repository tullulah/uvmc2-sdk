# installer — the UVMC2's installer of Universal Vectrex Packages (uvmc2-sdk/tools/uvp.py).
#
#   make uvm2    ->  build_uvm2/installer.um2   (copy it to the card; start it from the menu)
#
# The cartridge's firmware is not ours, so it cannot install anything by itself: this program
# does, when it is started. Every *.uvp at the card's top is installed (uvm2_uvp.c: the .um2
# at the top, its files where the game opens them) and deleted; then the installed games can
# be uninstalled from a list. The console's reset button goes back to the cartridge's menu.
ifndef UVMC2_SDK
UVMC2_SDK := $(abspath $(dir $(lastword $(MAKEFILE_LIST)))../..)
endif
UVM2_SDK   ?= $(UVMC2_SDK)/uvm2-sdk
# (not "install": CMake reserves that name for a target)
UVM2_NAME   = installer
UVM2_SRCS   = src/main.c $(UVM2_SDK)/uvm2_uvp.c $(UVM2_SDK)/uvm2_toml.c
UVM2_BUILD  = build_uvm2
UVM2_HZ    ?= 50
export UVM2_HEAP ?= 0
export UVM2_PIO_STREAM ?= 1
# UVM2_SD_STREAM: the card layer's write in pieces (uvm2_sd.c), which installing is
UVM2_CFLAGS = -I$(UVM2_SDK) -mcpu=cortex-m33 -mthumb -ffreestanding -O2 \
              -ffunction-sections -fdata-sections -fno-common -Wall -Isrc -DUVM2_SD_STREAM \
              -DUVM2_RESET_MENU -DUVM2_REPLAY_LAST
# UVM2_RESET_MENU: one press of reset is the cartridge's menu, not this program again
# (uvm2_core1.c); restarting the installer only showed the same list.
# UVM2_REPLAY_LAST: while the card is busy and no new picture comes, core 1 draws the last one
# again, so the screen does not go dark between pictures.
# Not for a PiTrex: its menu installs packages itself (the PiTrex menu, VMMenu on the SDK).
UVM2_NO_PITREX = 1
include $(UVM2_SDK)/uvm2.mk
