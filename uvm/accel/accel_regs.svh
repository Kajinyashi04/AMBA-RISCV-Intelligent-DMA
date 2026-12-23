// =============================================================================
// accel_regs.svh : mo hinh thanh ghi (UVM RAL) cua accelerator, slave S3
//   Lay theo phan chu thich dau rtl/accel/axi_accel.v.
//   Thanh ghi co tac dung phu duoc loai khoi cac sequence RAL co san:
//     CTRL      : ghi bit0 = START mot job -> khong bit-bash
//     DATA_IN   : ghi khi ranh tra SLVERR    -> NO_REG_TESTS
//     DATA_OUT  : doc khi ranh tra SLVERR, doc la lay word khoi FIFO -> NO_REG_TESTS
//     STATUS, FIFO, CYC_* : volatile (gia tri do phan cung doi), khong so mirror
// =============================================================================

class accel_reg_ctrl extends uvm_reg;
    `uvm_object_utils(accel_reg_ctrl)
    rand uvm_reg_field START, SRC_PIO, PAD, RELU;
    function new(string name = "CTRL"); super.new(name, 32, UVM_NO_COVERAGE); endfunction
    virtual function void build();
        START   = uvm_reg_field::type_id::create("START");
        SRC_PIO = uvm_reg_field::type_id::create("SRC_PIO");
        PAD     = uvm_reg_field::type_id::create("PAD");
        RELU    = uvm_reg_field::type_id::create("RELU");
        //                 parent size lsb access volatile reset has_reset rand indiv
        START  .configure(this, 1, 0, "WO", 0, 0, 1, 0, 0);
        SRC_PIO.configure(this, 1, 1, "RW", 0, 0, 1, 1, 0);
        PAD    .configure(this, 1, 2, "RW", 0, 0, 1, 1, 0);
        RELU   .configure(this, 1, 3, "RW", 0, 0, 1, 1, 0);
        START.set_compare(UVM_NO_CHECK);       // doc luon ra 0
    endfunction
endclass

class accel_reg_status extends uvm_reg;
    `uvm_object_utils(accel_reg_status)
    uvm_reg_field BUSY, DONE, PHASE;
    function new(string name = "STATUS"); super.new(name, 32, UVM_NO_COVERAGE); endfunction
    virtual function void build();
        BUSY  = uvm_reg_field::type_id::create("BUSY");
        DONE  = uvm_reg_field::type_id::create("DONE");
        PHASE = uvm_reg_field::type_id::create("PHASE");
        BUSY .configure(this, 1, 0, "RO", 1, 0, 1, 0, 0);
        DONE .configure(this, 1, 1, "RO", 1, 0, 1, 0, 0);
        PHASE.configure(this, 4, 2, "RO", 1, 0, 1, 0, 0);
    endfunction
endclass

class accel_reg_shape extends uvm_reg;
    `uvm_object_utils(accel_reg_shape)
    rand uvm_reg_field H, W;
    function new(string name = "SHAPE"); super.new(name, 32, UVM_NO_COVERAGE); endfunction
    virtual function void build();
        H = uvm_reg_field::type_id::create("H");
        W = uvm_reg_field::type_id::create("W");
        H.configure(this, 7, 0, "RW", 0, 3, 1, 1, 0);
        W.configure(this, 7, 8, "RW", 0, 3, 1, 1, 0);
    endfunction
endclass

// Thanh ghi 32 bit mot field (DATA_IN, DATA_OUT, CYC_*)
class accel_reg_word extends uvm_reg;
    `uvm_object_utils(accel_reg_word)
    uvm_reg_field VAL;
    string acc = "RO";
    bit    vol = 1;
    function new(string name = "WORD"); super.new(name, 32, UVM_NO_COVERAGE); endfunction
    virtual function void build();
        VAL = uvm_reg_field::type_id::create("VAL");
        VAL.configure(this, 32, 0, acc, vol, 0, 1, 0, 0);
    endfunction
endclass

class accel_reg_fifo extends uvm_reg;
    `uvm_object_utils(accel_reg_fifo)
    uvm_reg_field IN_RDY, OUT_VLD;
    function new(string name = "FIFO"); super.new(name, 32, UVM_NO_COVERAGE); endfunction
    virtual function void build();
        IN_RDY  = uvm_reg_field::type_id::create("IN_RDY");
        OUT_VLD = uvm_reg_field::type_id::create("OUT_VLD");
        IN_RDY .configure(this, 1, 0, "RO", 1, 0, 1, 0, 0);
        OUT_VLD.configure(this, 1, 1, "RO", 1, 0, 1, 0, 0);
    endfunction
endclass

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
