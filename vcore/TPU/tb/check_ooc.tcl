# Run in a separate, empty build directory. Only in-memory projects are created.
# Optional arguments, in order, are part name, clock period (ns), ROWS, COLS,
# BANKS, LANES, WIDTH and FRAC. Keep the boundary registers for timing.
set default_args [list xcku5p-ffvb676-1-i 4.0 8 14 2 4 32 26]
if {$argc > [llength $default_args]} {
    error "expected at most part period_ns rows cols banks lanes width frac"
}
lassign [concat $argv [lrange $default_args $argc end]] part period rows cols banks lanes width frac
foreach n [list $rows $cols $banks $lanes $width] {
    if {![string is integer -strict $n] || $n < 1} {error "invalid dimension or width $n"}
}
if {![string is integer -strict $frac] || $frac < 0 || $frac >= $width || $width < 2 ||
    ![string is double -strict $period] || $period <= 0} {error "invalid fixed-point format or period"}

set bench [file dirname [file normalize [info script]]]
set rtl [file dirname $bench]
create_project -in_memory -part $part
read_verilog -sv [file join $rtl gmp_tpu_matvec.sv]
read_verilog -sv [file join $bench gmp_tpu_ooc.sv]
set fh [open core_clock.xdc {WRONLY CREAT EXCL}]
puts $fh "create_clock -name clk -period $period \[get_ports clk\]"
# Fixture input/output ports are outside the device model. Do not time an
# arbitrary package path. Every path inside and at the DUT remains timed.
puts $fh {set_false_path -from [get_ports -filter {DIRECTION == IN && NAME != clk}]}
puts $fh {set_false_path -to [get_ports -filter {DIRECTION == OUT}]}
close $fh
read_xdc core_clock.xdc
synth_design -top gmp_tpu_ooc -mode out_of_context -part $part \
    -generic ROWS=$rows -generic COLS=$cols -generic BANKS=$banks \
    -generic LANES=$lanes -generic WIDTH=$width -generic FRAC=$frac
opt_design
place_design
phys_opt_design
route_design
report_utilization -hierarchical -file utilization.rpt
report_timing_summary -report_unconstrained -file timing.rpt
report_timing -max_paths 10 -file critical.rpt
report_route_status -file routing.rpt
write_checkpoint matvec_ooc.dcp
set setup [get_property SLACK [get_timing_paths -delay_type max -max_paths 1]]
set hold [get_property SLACK [get_timing_paths -delay_type min -max_paths 1]]
puts "OOC part=$part period_ns=$period ROWS=$rows COLS=$cols BANKS=$banks LANES=$lanes WIDTH=$width FRAC=$frac setup_ns=$setup hold_ns=$hold"
if {$setup eq "" || $hold eq "" || $setup < 0 || $hold < 0} {
    error "OOC register timing failed or no timing paths"
}
exit 0
