// axi4_mem.svh : class axi4_mem (include trong axi4_slave_pkg)
class axi4_mem extends uvm_object;
    bit [31:0] m[bit [29:0]];
    `uvm_object_utils(axi4_mem)
    function new(string name = "axi4_mem"); super.new(name); endfunction
    static function bit [31:0] dflt(bit [31:0] a);
        return {a[15:0] ^ 16'h5A5A, ~a[15:2], 2'b01};
    endfunction
    function bit [31:0] read(bit [31:0] a);
        return m.exists(a[31:2]) ? m[a[31:2]] : dflt({a[31:2], 2'b00});
    endfunction
    function void write(bit [31:0] a, bit [31:0] d, bit [3:0] strb = 4'hF);
        bit [31:0] v = read(a);
        for (int b = 0; b < 4; b++) if (strb[b]) v[8*b +: 8] = d[8*b +: 8];
        m[a[31:2]] = v;
    endfunction
endclass
