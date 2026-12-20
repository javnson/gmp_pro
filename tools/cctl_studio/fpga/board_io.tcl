# Vivado hardware-manager entry. The board's boot chip is U2 (QSPI0, SPIx4).
# The secondary QSPI1 is intentionally not selected. Never store run data here.
if {$argc < 2} {error "usage: action cable_serial ?file?"}
lassign $argv action serial image
if {$action ni {probe backup ram verify program boot}} {error "Unknown action"}
if {![regexp {^[[:alnum:]]+$} $serial]} {error "Invalid debug serial"}
if {$action in {ram program verify} && ![file isfile $image]} {error "Input image required"}
if {$action eq "backup" && ($image eq "" || [file exists $image])} {error "Choose a new backup file"}
if {$action eq "program" && [lindex $argv 3] ne "WRITE_QSPI0"} {error "Explicit QSPI0 confirmation required"}
if {$action in {program verify} &&
        ([string tolower [file extension $image]] ne ".bin" ||
         [file size $image] == 0 || [file size $image] > 67108864)} {
    error "Expected a binary image that fits the primary flash"
}
open_hw_manager
connect_hw_server -url localhost:3121
set t [get_hw_targets -quiet */$serial]
if {[llength $t]!=1} {error "Target absent or ambiguous"}
current_hw_target $t
open_hw_target $t
set d [get_hw_devices -quiet xcku5p_0]
if {[llength $d]!=1} {error "FINC XCKU5P not found"}
current_hw_device $d
refresh_hw_device -update_hw_probes false $d
if {[get_property IDCODE_HEX $d] ne "04A62093"} {error "Unexpected FPGA"}
puts "FPGA [get_property PART $d] on $t"
if {$action in {backup program verify}} {
    set part [get_cfgmem_parts -quiet -of_objects $d -filter {NAME == "mt25qu512-spi-x1_x2_x4"}]
    if {[llength $part]!=1} {error "Missing or ambiguous single MT25QU512"}
    create_hw_cfgmem -hw_device $d $part
    set mem [get_property PROGRAM.HW_CFGMEM $d]
    set_property PROGRAM.BLANK_CHECK 0 $mem
    set_property PROGRAM.ERASE 0 $mem
    set_property PROGRAM.CFG_PROGRAM 0 $mem
    set_property PROGRAM.VERIFY 0 $mem
    if {$action ne "backup"} {
        set_property PROGRAM.ADDRESS_RANGE {use_file} $mem
        set_property PROGRAM.FILES [list [file normalize $image]] $mem
        set_property PROGRAM.VERIFY 1 $mem
        if {$action eq "program"} {
            set_property PROGRAM.ERASE 1 $mem
            set_property PROGRAM.CFG_PROGRAM 1 $mem
        }
    }
    create_hw_bitstream -hw_device $d [get_property PROGRAM.HW_CFGMEM_BITFILE $d]
    program_hw_devices $d
    refresh_hw_device -update_hw_probes false $d
    if {$action eq "backup"} {
        readback_hw_cfgmem -all -format bin -file [file normalize $image] $mem
        if {[file size $image]!=67108864} {error "Incomplete QSPI0 readback"}
    } else {
        program_hw_cfgmem -hw_cfgmem $mem
    }
} elseif {$action eq "ram"} {
    set_property PROGRAM.FILE [file normalize $image] $d
    program_hw_devices $d
} elseif {$action eq "boot"} {
    boot_hw_device $d
    after 3000
}
if {$action in {probe ram boot}} {
    after 1000
    refresh_hw_device -update_hw_probes false $d
    if {[llength [info commands get_hw_migs]]} {
        foreach mig [get_hw_migs -quiet] {
            puts "MIG=$mig"
            if {[llength [info commands refresh_hw_mig]]} {refresh_hw_mig $mig}
            report_property $mig
            if {[get_property CALIBRATION_FAIL.STATUS $mig] eq "TRUE"} {
                error "DDR4 calibration failure: [get_property CAL_ERROR_MSG $mig]"
            }
        }
    }
    set done [get_property {REGISTER.CONFIG_STATUS.BIT[14]_DONE_PIN} $d]
    puts "DONE=$done BOOT=[get_property REGISTER.BOOT_STATUS $d] USR=[get_property REGISTER.USR_ACCESS $d]"
    if {$action ne "probe" && !$done} {error "Startup failed"}
}
puts "GMP_HW_OK $action"
close_hw_target
disconnect_hw_server
close_hw_manager
exit
