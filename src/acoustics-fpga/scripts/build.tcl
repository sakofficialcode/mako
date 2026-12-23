# Bitstream: vivado -mode batch -source scripts/build.tcl -tclargs <repository> <build directory> [part] [image] [last step]
#   part:  xc7s50ftgb196-1 (default) or xc7s25ftgb196-1
#   image: both (default), pinger or modem: which receivers the FPGA holds (the modem includes the transmitter)
#   last step: bit (default) or synth (stop after synthesis: utilisation only)
# Steps: project, MicroBlaze MCS IP, sources, firmware into the MCS memory, synthesis, implementation, bitstream.
# Results in out/<device>_<image>/ (e.g. out/s50_both/): acoustics.bit, reports/, times.txt, summary.txt.
set root  [file normalize [lindex $argv 0]]
set build [file normalize [lindex $argv 1]]
set part  [expr {[llength $argv] > 2 ? [lindex $argv 2] : "xc7s50ftgb196-1"}]
set image [expr {[llength $argv] > 3 ? [lindex $argv 3] : "both"}]
set last  [expr {[llength $argv] > 4 ? [lindex $argv 4] : "bit"}]
regexp {xc7(s[0-9]+)} $part -> dev
set out   $root/out/${dev}_$image
file mkdir $out/reports
set t0 [clock seconds]
proc stamp {name} { global t0 out; set f [open $out/times.txt a]; puts $f [format "%-28s %5d s" $name [expr {[clock seconds] - $t0}]]; close $f }
file delete -force $out/times.txt

create_project acoustics $build -part $part -force
set_param general.maxThreads 4

# processor: MicroBlaze MCS with 32 KB and the I/O bus, nothing else
create_ip -name microblaze_mcs -vendor xilinx.com -library ip -module_name mcs
set_property -dict [list CONFIG.MEMSIZE {32768} CONFIG.USE_IO_BUS {1} CONFIG.FREQ {98.304} CONFIG.DEBUG_ENABLED {0}] [get_ips mcs]
generate_target all [get_ips mcs]

add_files [glob $root/rtl/*.sv] [glob $root/rtl/rom/*.mem]
set_property file_type SystemVerilog [get_files *.sv]
add_files -fileset constrs_1 [list $root/constraints/pins.xdc $root/constraints/timing.xdc]
add_files -norecurse $root/fw/fw.elf
set_property SCOPED_TO_REF mcs [get_files fw.elf]
set_property SCOPED_TO_CELLS {inst/microblaze_I} [get_files fw.elf]   ;# the processor inside the IP 'mcs'
set_property top acoustics_top [current_fileset]
set_property generic "PINGER=1'b[expr {$image ne {modem}}] MODEM=1'b[expr {$image ne {pinger}}]" [current_fileset]
update_compile_order -fileset sources_1
stamp "project"

launch_runs synth_1 -jobs 4
wait_on_run synth_1
if {[get_property PROGRESS [get_runs synth_1]] != "100%"} { error "synthesis failed" }
stamp "synthesis"
open_run synth_1
report_utilization -file $out/reports/utilization_synth.rpt
report_utilization -hierarchical -hierarchical_depth 3 -file $out/reports/utilization_synth_hier.rpt
close_design
if {$last eq "synth"} { exit }

launch_runs impl_1 -to_step write_bitstream -jobs 4
wait_on_run impl_1
if {[get_property PROGRESS [get_runs impl_1]] != "100%"} { error "implementation failed" }
# the processor memory must hold fw/fw.elf, not the IP's default boot loop
set f [open $build/acoustics.runs/impl_1/runme.log]; set log [read $f]; close $f
if {![regexp {populated the BRAM INIT strings from the following elf files: [^\n]*fw\.elf} $log]} { error "fw.elf is not in the bitstream" }
stamp "implementation + bitstream"

open_run impl_1
report_utilization -file $out/reports/utilization.rpt
report_utilization -hierarchical -hierarchical_depth 3 -file $out/reports/utilization_hier.rpt
report_timing_summary -max_paths 10 -file $out/reports/timing.rpt
report_power -file $out/reports/power.rpt
report_drc -file $out/reports/drc.rpt
foreach r {synth_1 impl_1} { set f [open $out/times.txt a]; puts $f "$r: [get_property STATS.ELAPSED [get_runs $r]]"; close $f }
file copy -force [glob $build/acoustics.runs/impl_1/*.bit] $out/acoustics.bit
set wns [get_property SLACK [get_timing_paths -max_paths 1 -setup]]
set whs [get_property SLACK [get_timing_paths -max_paths 1 -hold]]
set f [open $out/summary.txt w]; puts $f "$part, image $image: setup slack $wns ns, hold slack $whs ns"; close $f
stamp "reports"
