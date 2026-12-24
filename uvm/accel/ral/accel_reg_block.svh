// =============================================================================
// accel_reg_block.svh : mo hinh thanh ghi (UVM RAL) cua accelerator, slave S3
//   Lay theo phan chu thich dau rtl/accel/axi_accel.v.
//   Thanh ghi co tac dung phu duoc loai khoi cac sequence RAL co san:
//     CTRL      : ghi bit0 = START mot job -> khong bit-bash
//     DATA_IN   : ghi khi ranh tra SLVERR    -> NO_REG_TESTS
//     DATA_OUT  : doc khi ranh tra SLVERR, doc la lay word khoi FIFO -> NO_REG_TESTS
//     STATUS, FIFO, CYC_* : volatile (gia tri do phan cung doi), khong so mirror
// =============================================================================

class accel_reg_block extends uvm_reg_block;
    `uvm_object_utils(accel_reg_block)
    rand accel_reg_ctrl   CTRL;
    accel_reg_status      STATUS;
    rand accel_reg_shape  SHAPE;
    accel_reg_word        DATA_IN, DATA_OUT;
    accel_reg_fifo        FIFO;
    accel_reg_word        CYC_COMPUTE, CYC_WAIT_IN, CYC_STALL_OUT, CYC_TOTAL;

    function new(string name = "accel_regs"); super.new(name, UVM_NO_COVERAGE); endfunction

    function accel_reg_word mk_word(string name, string acc, bit [7:0] off);
        accel_reg_word r = accel_reg_word::type_id::create(name);
        r.acc = acc;
        r.configure(this);
        r.build();
        default_map.add_reg(r, off, acc);
        return r;
    endfunction

    function void no_tests(uvm_reg r, string what);
        uvm_resource_db #(bit)::set({"REG::", r.get_full_name()}, what, 1, this);
    endfunction

    virtual function void build();
        default_map = create_map("map", 'h6000_0000, 4, UVM_LITTLE_ENDIAN);

        CTRL = accel_reg_ctrl::type_id::create("CTRL");
        CTRL.configure(this); CTRL.build();
        default_map.add_reg(CTRL, 'h00, "RW");

        STATUS = accel_reg_status::type_id::create("STATUS");
        STATUS.configure(this); STATUS.build();
        default_map.add_reg(STATUS, 'h04, "RO");

        SHAPE = accel_reg_shape::type_id::create("SHAPE");
        SHAPE.configure(this); SHAPE.build();
        default_map.add_reg(SHAPE, 'h08, "RW");

        DATA_IN  = mk_word("DATA_IN",  "WO", 'h10);
        DATA_OUT = mk_word("DATA_OUT", "RO", 'h14);

        FIFO = accel_reg_fifo::type_id::create("FIFO");
        FIFO.configure(this); FIFO.build();
        default_map.add_reg(FIFO, 'h18, "RO");

        CYC_COMPUTE   = mk_word("CYC_COMPUTE",   "RO", 'h20);
        CYC_WAIT_IN   = mk_word("CYC_WAIT_IN",   "RO", 'h24);
        CYC_STALL_OUT = mk_word("CYC_STALL_OUT", "RO", 'h28);
        CYC_TOTAL     = mk_word("CYC_TOTAL",     "RO", 'h2C);

        no_tests(CTRL, "NO_REG_BIT_BASH_TEST");
        no_tests(DATA_IN, "NO_REG_TESTS");
        no_tests(DATA_OUT, "NO_REG_TESTS");
        lock_model();
    endfunction
endclass
