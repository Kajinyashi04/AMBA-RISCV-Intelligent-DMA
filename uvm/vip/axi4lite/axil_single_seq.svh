// axil_single_seq.svh : class axil_single_seq (include trong axil_agent_pkg)
// Sequence gui mot giao dich (dung cho test loi, khong qua RAL)
class axil_single_seq extends uvm_sequence #(axil_item);
    axil_kind_e kind;
    bit [31:0]  addr, data;
    bit [1:0]   resp;
    `uvm_object_utils(axil_single_seq)
    function new(string name = "axil_single_seq"); super.new(name); endfunction
    task body();
        axil_item t = axil_item::type_id::create("t");
        start_item(t);
        t.kind = kind; t.addr = addr; t.data = data; t.strb = 4'hF;
        finish_item(t);
        data = t.data; resp = t.resp;
    endtask
endclass
