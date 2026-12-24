// axi4_burst.svh : class axi4_burst (include trong axi4_slave_pkg)
class axi4_burst extends uvm_sequence_item;
    axi4_kind_e  kind;
    bit [31:0]   addr;
    bit [7:0]    len;               // so beat - 1
    bit [31:0]   data[$];
    bit [3:0]    strb[$];
    bit [1:0]    resp[$];           // doc: moi beat; ghi: 1 phan tu (bresp)
    int unsigned stall;             // cycle valid ma chua ready (master bi slave ep)
    `uvm_object_utils(axi4_burst)
    function new(string name = "axi4_burst"); super.new(name); endfunction
    function bit any_err();
        foreach (resp[i]) if (resp[i] != 2'b00) return 1;
        return 0;
    endfunction
    virtual function string convert2string();
        string k = (kind == AXI4_WRITE) ? "WR" : "RD";
        string e = any_err() ? " SLVERR" : "";
        return $sformatf("%s @%08h len=%0d beats=%0d%s", k, addr, len + 1, data.size(), e);
    endfunction
endclass
