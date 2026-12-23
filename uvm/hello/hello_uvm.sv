// =============================================================================
// hello_uvm : kiem tra nhanh xem trinh mo phong co chay duoc cac tinh nang
//   UVM ma luan van can hay khong. Khong can DUT.
//     1. uvm_pkg + run_test (factory, phase)
//     2. randomize() co constraint
//     3. covergroup + get_coverage()
//     4. uvm_reg (RAL): tao block, set / predict / mirror
//   Ket qua mong doi o cuoi log: "HELLO UVM: 4/4 PASS"
//   Bien dich voi +define+NO_SVVERIF thi bo muc 2, 3 (Questa Starter khong co
//   license randomize / covergroup) va mong "HELLO UVM: 2/2 PASS".
// =============================================================================
`include "uvm_macros.svh"

package hello_pkg;
    import uvm_pkg::*;

    class hello_item extends uvm_object;
        rand bit [6:0] h, w;
        rand bit       pad;
        constraint c_shape { h inside {[3:64]}; w inside {[3:64]}; h * w <= 4096; }
        `uvm_object_utils(hello_item)
        function new(string name = "hello_item"); super.new(name); endfunction
    endclass

`ifndef NO_SVVERIF
    class hello_cov;
        bit [6:0] h;
        bit       pad;
        covergroup cg;
            cp_h   : coverpoint h { bins h_lo = {[3:8]}; bins h_mid = {[9:32]}; bins h_hi = {[33:64]}; }
            cp_pad : coverpoint pad;
            x_h_pad: cross cp_h, cp_pad;
        endgroup
        function new(); cg = new(); endfunction
        function void sample(bit [6:0] hh, bit pp); h = hh; pad = pp; cg.sample(); endfunction
    endclass
`endif

    class shape_reg extends uvm_reg;
        rand uvm_reg_field H, W;
        `uvm_object_utils(shape_reg)
        function new(string name = "shape_reg"); super.new(name, 32, UVM_NO_COVERAGE); endfunction
        virtual function void build();
            H = uvm_reg_field::type_id::create("H");
            W = uvm_reg_field::type_id::create("W");
            H.configure(this, 7, 0, "RW", 0, 7'd3, 1, 1, 0);
            W.configure(this, 7, 8, "RW", 0, 7'd3, 1, 1, 0);
        endfunction
    endclass

    class hello_block extends uvm_reg_block;
        rand shape_reg SHAPE;
        `uvm_object_utils(hello_block)
        function new(string name = "hello_block"); super.new(name, UVM_NO_COVERAGE); endfunction
        virtual function void build();
            default_map = create_map("map", 'h6000_0000, 4, UVM_LITTLE_ENDIAN);
            SHAPE = shape_reg::type_id::create("SHAPE");
            SHAPE.configure(this);
            SHAPE.build();
            default_map.add_reg(SHAPE, 'h08, "RW");
            lock_model();
        endfunction
    endclass

    class hello_test extends uvm_test;
        `uvm_component_utils(hello_test)
        function new(string name, uvm_component parent); super.new(name, parent); endfunction

        task run_phase(uvm_phase phase);
            hello_item  it;
`ifndef NO_SVVERIF
            hello_cov   cov;
`endif
            hello_block blk;
            int npass = 0, nbad = 0, ntot = 4;
            real c;
            phase.raise_objection(this);

            // 1. factory
            it = hello_item::type_id::create("it");
            if (it != null) npass++;
            `uvm_info("HELLO", "1. factory + phase OK", UVM_NONE)

`ifndef NO_SVVERIF
            // 2. randomize
            cov = new();
            repeat (200) begin
                if (!it.randomize()) nbad++;
                if (it.h < 3 || it.h > 64 || it.w < 3 || it.w > 64 || it.h * it.w > 4096) nbad++;
                cov.sample(it.h, it.pad);
            end
            if (!it.randomize() with { h == 5; pad == 1; }) nbad++;
            if (it.h != 5 || it.pad != 1) nbad++;
            if (nbad == 0) npass++;
            `uvm_info("HELLO", $sformatf("2. randomize: 201 lan, %0d loi (vd h=%0d w=%0d)", nbad, it.h, it.w), UVM_NONE)

            // 3. coverage
            c = cov.cg.get_coverage();
            if (c > 0.0) npass++;
            `uvm_info("HELLO", $sformatf("3. covergroup: coverage = %0.1f%%", c), UVM_NONE)
`else
            ntot = 2;
            `uvm_info("HELLO", "2, 3. bo qua randomize / covergroup (NO_SVVERIF)", UVM_NONE)
`endif

            // 4. RAL
            blk = hello_block::type_id::create("blk");
            blk.build();
            void'(blk.SHAPE.predict(32'h0000_2010));
            if (blk.SHAPE.H.get_mirrored_value() == 'h10 && blk.SHAPE.W.get_mirrored_value() == 'h20 &&
                blk.SHAPE.get_address() == 'h6000_0008) npass++;
            `uvm_info("HELLO", $sformatf("4. uvm_reg: SHAPE @%h, H=%0d W=%0d", blk.SHAPE.get_address(),
                      blk.SHAPE.H.get_mirrored_value(), blk.SHAPE.W.get_mirrored_value()), UVM_NONE)

            `uvm_info("HELLO", $sformatf("HELLO UVM: %0d/%0d %s", npass, ntot, npass == ntot ? "PASS" : "FAIL"), UVM_NONE)
            phase.drop_objection(this);
        endtask
    endclass
endpackage

module hello_top;
    import uvm_pkg::*;
    import hello_pkg::*;
    initial run_test("hello_test");
endmodule
