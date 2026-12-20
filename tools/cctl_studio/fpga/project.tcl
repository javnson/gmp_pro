# Build only the design. Matrix banks and waveforms are host payloads.
# Usage: vivado -mode batch -source project.tcl -tclargs <qualified-dir> ?create|build?
if {$argc < 1 || $argc > 2} {error "Expected a fresh qualified directory and optional create/build"}
set tools [file dirname [file normalize [info script]]]
set root [file normalize [file join $tools ../../..]]
set board [file join $root vcore vctl hardware FINC_KU5P]
set data [file normalize [lindex $argv 0]]
set mode [lindex $argv 1]
if {$mode eq ""} {set mode build}
if {$mode ni {create build}} {error "Unknown build step"}
set python python
if {[info exists ::env(GMP_PYTHON)]} {set python $::env(GMP_PYTHON)}
puts [exec $python -I -B [file join $tools check_release.py] $data]
set work [file join $data ku]
if {[file exists $work]} {error "Use a fresh project path or open the existing XPR"}
set tmp [file join $data t]
file mkdir $tmp
set ::env(TEMP) $tmp
set ::env(TMP) $tmp
create_project ku $work -part xcku5p-ffvb676-1-i
add_files -norecurse [list [file join $root vcore TPU gmp_tpu_matvec.sv] [file join $data gmp_hil_axi.sv]]
source [file join $board board.tcl]
if {$mode eq "create"} {puts "GMP_PROJECT_OK"; exit}
set_param general.maxThreads 8
foreach {run options} {synth_1 {-jobs 6} impl_1 {-jobs 6 -to_step write_bitstream}} {
    launch_runs $run {*}$options
    wait_on_run $run
    if {[get_property PROGRESS [get_runs $run]] ne "100%"} {
        error "$run failed. Inspect the runme.log in the build directory."
    }
}
open_run impl_1
report_timing_summary -file [file join $data timing.rpt]
report_utilization -file [file join $data utilization.rpt]
report_drc -file [file join $data drc.rpt]
report_io -file [file join $data io.rpt]
report_cdc -details -file [file join $data cdc.rpt]
report_timing -from [get_cells -hier -filter {NAME =~ engine/* && IS_SEQUENTIAL}] \
    -max_paths 6 -file [file join $data engine_timing.rpt]
foreach delay {max min} {
    set path [get_timing_paths -delay_type $delay -max_paths 1]
    if {![llength $path] || [get_property SLACK $path] < 0} {error "No timing closure: $delay"}
}
set bit [file join $work ku.runs impl_1 finc_ku5p_hil.bit]
write_cfgmem -format bin -size 64 -interface SPIx4 -loadbit [list up 0x0 $bit] -file [file join $data qspi0.bin]
puts "GMP_IMPLEMENTATION_OK $bit"
exit
