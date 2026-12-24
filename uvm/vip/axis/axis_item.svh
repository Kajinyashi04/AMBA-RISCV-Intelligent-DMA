// axis_item.svh : class axis_item (include trong axis_agent_pkg)
class axis_item extends uvm_sequence_item;
    bit [31:0]   data[$];
    int unsigned stall;          // monitor: so cycle tvalid co ma chua bat tay (word dau)
    int unsigned gap;            // monitor: so cycle tready co ma tvalid chua co
    `uvm_object_utils(axis_item)
    function new(string name = "axis_item"); super.new(name); endfunction
    virtual function string convert2string();
        return $sformatf("%0d word, word0=%08h", data.size(), data.size() ? data[0] : 0);
    endfunction
endclass
