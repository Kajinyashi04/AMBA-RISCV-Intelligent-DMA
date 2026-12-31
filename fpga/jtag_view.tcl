# Cau noi JTAG cho fpga/laptop_view.py (khong chay truc tiep): quartus_stp -t jtag_view.tcl <cong TCP>
# Moi dong nhan duoc la gia tri source (hex): ghi xuong FPGA, doc probe, tra "OK <hex>".
set s [socket 127.0.0.1 [lindex $argv end]]
fconfigure $s -buffering line -translation lf

proc fail {msg} { global s; catch { puts $s "ERR [string map {\n { }} $msg]"; close $s }; exit 1 }

if {[catch {
    set found ""
    set seen {}
    foreach hw [get_hardware_names] {
        foreach dev [get_device_names -hardware_name $hw] {
            lappend seen $dev
            if {[catch { get_insystem_source_probe_instance_info -device_name $dev -hardware_name $hw } insts]} continue
            foreach i $insts {
                if {[lindex $i 3] eq "DEMO"} { set found [list $hw $dev [lindex $i 0]] }
            }
        }
    }
} e]} { fail "JTAG: $e" }
if {$found eq ""} {
    if {[llength $seen] == 0} { fail "Khong thay kit. Kiem tra day USB-Blaster va nguon." }
    fail "Thay kit nhung chua co khoi xem hinh. Hay nap lai soc_demo.sof ban moi."
}
lassign $found hw dev idx
if {[catch { start_insystem_source_probe -device_name $dev -hardware_name $hw } e]} { fail "JTAG: $e" }
puts $s "HELLO $hw / $dev"
while {[gets $s line] >= 0} {
    if {[catch {
        write_source_data -instance_index $idx -value $line -value_in_hex
        set v [read_probe_data -instance_index $idx -value_in_hex]
    } e]} { catch end_insystem_source_probe; fail "JTAG: $e" }
    puts $s "OK $v"
}
# Laptop dong cua so: tra quyen chon anh ve cong tac tren kit
catch { write_source_data -instance_index $idx -value 0 -value_in_hex }
catch end_insystem_source_probe
