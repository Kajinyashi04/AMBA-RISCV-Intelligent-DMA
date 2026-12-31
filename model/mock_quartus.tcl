#!/usr/bin/env tclsh
# Gia lam quartus_stp de thu fpga/laptop_view.py khi khong co kit. Du lieu probe la that, lay tu
# mo phong RTL (sim/tb_jtag_view.v). Cach dung: python3 fpga/laptop_view.py --quartus model/mock_quartus.tcl
set root [file dirname [file dirname [file normalize [info script]]]]
set P [split [string trim [read [open $root/build/demo/jtag_probe.hex]]] "\n"]
set SRC 0
proc get_hardware_names {} { return {{DE-SoC [1-1]}} }
proc get_device_names {args} { return {{@1: SOCVHPS (0x4BA00477)} {@2: 5CSXFC6D6 (0x02D020DD)}} }
proc get_insystem_source_probe_instance_info {args} {
    if {[string match *SOCVHPS* $args]} { error "khong co" }
    return {{0 19 504 DEMO}}
}
proc start_insystem_source_probe {args} {}
proc end_insystem_source_probe {} {}
proc write_source_data {args} { global SRC; scan [lindex $args 3] %x SRC }
proc read_probe_data {args} { global SRC P; return [string toupper [lindex $P [expr {($SRC & 255) % 171}]]] }
set script [lindex $argv 1]
set argv [lrange $argv 2 end]
source $script
