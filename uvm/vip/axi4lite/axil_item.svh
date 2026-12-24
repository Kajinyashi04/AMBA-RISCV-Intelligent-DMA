// axil_item.svh : class axil_item (include trong axil_agent_pkg)
class axil_item extends uvm_sequence_item;
    axil_kind_e  kind;
    bit [31:0]   addr;
    bit [31:0]   data;           // wdata (ghi) hoac rdata (doc)
    bit [3:0]    strb = 4'hF;
    bit [1:0]    resp;           // driver / monitor dien vao
    time         t_req;          // monitor: luc slave nhan yeu cau (ghi: luc ca AW lan W
                                 // da bat tay; doc: luc AR bat tay)
    `uvm_object_utils(axil_item)
    function new(string name = "axil_item"); super.new(name); endfunction
    virtual function string convert2string();
        return $sformatf("%s @%08h data=%08h strb=%h resp=%0d",
                         kind == AXIL_WRITE ? "WR" : "RD", addr, data, strb, resp);
    endfunction
    virtual function void do_copy(uvm_object rhs);
        axil_item t;
        super.do_copy(rhs);
        $cast(t, rhs);
        kind = t.kind; addr = t.addr; data = t.data; strb = t.strb; resp = t.resp; t_req = t.t_req;
    endfunction
endclass
