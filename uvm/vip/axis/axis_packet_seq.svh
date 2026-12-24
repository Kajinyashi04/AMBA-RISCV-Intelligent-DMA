// axis_packet_seq.svh : class axis_packet_seq (include trong axis_agent_pkg)
class axis_packet_seq extends uvm_sequence #(axis_item);
    bit [31:0] words[$];
    `uvm_object_utils(axis_packet_seq)
    function new(string name = "axis_packet_seq"); super.new(name); endfunction
    task body();
        axis_item t = axis_item::type_id::create("pkt");
        start_item(t);
        t.data = words;
        finish_item(t);
    endtask
endclass
