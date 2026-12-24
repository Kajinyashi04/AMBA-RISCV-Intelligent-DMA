// =============================================================================
// dma_reg_block.svh : mo hinh thanh ghi (UVM RAL) cua DMA, slave S1 (0x4000_0000)
//   Lay theo chu thich dau rtl/dma/axi_dma.v.
//   0x0C co nghia khac nhau khi ghi va khi doc, nen mo ta bang HAI thanh ghi
//   cung dia chi: CTRL (chi ghi: START, MODE, PRIO) va CODE (chi doc: ma trang
//   thai kieu cu 0 ranh / 1 ban / 2 xong / 3 loi). RAL chon thanh ghi theo
//   chieu truy cap.
//   Loai khoi sequence RAL co san:
//     CTRL  : ghi bit0 = START -> NO_REG_TESTS
//     CODE  : bit-bash se ghi vao 0x0C (co the START) -> NO_REG_BIT_BASH_TEST
// =============================================================================

class dma_reg_block extends uvm_reg_block;
    `uvm_object_utils(dma_reg_block)
    dma_reg_word   SRC, DST, LEN, OUT_LEN, CYCLES;
    dma_reg_ctrl   CTRL;
    dma_reg_code   CODE;
    dma_reg_status STATUS;

    function new(string name = "dma_regs"); super.new(name, UVM_NO_COVERAGE); endfunction

    function dma_reg_word mk_word(string name, string acc, bit vol, bit [7:0] off);
        dma_reg_word r = dma_reg_word::type_id::create(name);
        r.acc = acc; r.vol = vol;
        r.configure(this);
        r.build();
        default_map.add_reg(r, off, acc);
        return r;
    endfunction

    function void no_tests(uvm_reg r, string what);
        uvm_resource_db #(bit)::set({"REG::", r.get_full_name()}, what, 1, this);
    endfunction

    virtual function void build();
        default_map = create_map("map", 'h4000_0000, 4, UVM_LITTLE_ENDIAN);
        SRC     = mk_word("SRC",     "RW", 0, 'h00);
        DST     = mk_word("DST",     "RW", 0, 'h04);
        LEN     = mk_word("LEN",     "RW", 0, 'h08);
        CTRL = dma_reg_ctrl::type_id::create("CTRL");
        CTRL.configure(this); CTRL.build();
        default_map.add_reg(CTRL, 'h0C, "WO");
        CODE = dma_reg_code::type_id::create("CODE");
        CODE.configure(this); CODE.build();
        default_map.add_reg(CODE, 'h0C, "RO");
        STATUS = dma_reg_status::type_id::create("STATUS");
        STATUS.configure(this); STATUS.build();
        default_map.add_reg(STATUS, 'h10, "RO");
        OUT_LEN = mk_word("OUT_LEN", "RW", 0, 'h14);
        CYCLES  = mk_word("CYCLES",  "RO", 1, 'h18);
        no_tests(CTRL, "NO_REG_TESTS");
        no_tests(CODE, "NO_REG_BIT_BASH_TEST");
        lock_model();
    endfunction
endclass
