module my_riscv_core #(
    parameter PROGADDR_RESET = 32'h0000_0000
)(
    input  wire        clk,
    input  wire        resetn,
    
    // Bus interface
    output reg         mem_valid,
    input  wire        mem_ready,
    output reg  [31:0] mem_addr,
    output reg  [31:0] mem_wdata,
    output reg  [3:0]  mem_wstrb,
    input  wire [31:0] mem_rdata
);

    reg [31:0] pc;
    reg [31:0] instruction;
    
    wire [6:0]  opcode;
    wire [2:0]  funct3;
    wire [6:0]  funct7;
    wire [4:0]  rs1_addr, rs2_addr, rd_addr;
    wire [31:0] imm;
    
    wire        reg_write, alu_src, mem_write, mem_read, branch, jump;
    wire	jalr;
    wire [1:0]  alu_a_sel;
    wire [1:0]  result_src;
    wire [3:0]  alu_ctrl;
    
    wire [31:0] rs1_data, rs2_data;
    wire[31:0] alu_result;
    wire        zero;

    decoder u_decoder (
        .instr(instruction),
        .opcode(opcode), .funct3(funct3), .funct7(funct7),
        .rs1_addr(rs1_addr), .rs2_addr(rs2_addr), .rd_addr(rd_addr),
        .imm(imm)
    );

    control_unit u_control (
        .opcode(opcode), .funct3(funct3), .funct7_5(funct7[5]),
        .reg_write(reg_write), .alu_src(alu_src),
        .mem_write(mem_write), .mem_read(mem_read),
	.jalr(jalr), .alu_a_sel(alu_a_sel),
        .result_src(result_src), .branch(branch), .jump(jump),
        .alu_ctrl(alu_ctrl)
    );

    reg        rf_we; // Cầu dao bật/tắt ghi thanh ghi
    reg [31:0] rf_wdata; // Dữ liệu ghi vào thanh ghi

    reg_file u_reg_file (
        .clk(clk),
        .we(rf_we),
        .rs1_addr(rs1_addr), .rs2_addr(rs2_addr), .rd_addr(rd_addr),
        .rd_data(rf_wdata),
        .rs1_data(rs1_data), .rs2_data(rs2_data)
    );

    // MUX chọn đầu vào B cho ALU
    wire [31:0] alu_b = alu_src ? imm : rs2_data;
  
    wire [31:0] alu_a = (alu_a_sel == 2'b01) ? pc :
	    		(alu_a_sel == 2'b10) ? 32'd0 : rs1_data;
    alu u_alu (
        .a(alu_a), .b(alu_b), .alu_ctrl(alu_ctrl),
        .result(alu_result), .zero(zero)
    );


    reg take_branch;
    always @(*) begin
        case(funct3)
            3'b000: take_branch = (rs1_data == rs2_data);           // BEQ (Bằng nhau)
            3'b001: take_branch = (rs1_data != rs2_data);          // BNE (Khác nhau)
            3'b100: take_branch = ($signed(rs1_data) < $signed(rs2_data));  // BLT (Nhỏ hơn)
            3'b101: take_branch = ($signed(rs1_data) >= $signed(rs2_data));  // BGE
            3'b110: take_branch = (rs1_data < rs2_data);  // BLTU
            3'b111: take_branch = (rs1_data >= rs2_data);  // BLTU
            default: take_branch = 0;
        endcase
    end

    reg [3:0] st_wstrb;
    reg [31:0] st_wdata;
    always @(*) begin
	    case (funct3[1:0])
		    2'b00: begin st_wstrb = 4'b0001 << alu_result[1:0];
		    		 st_wdata = {4{rs2_data[7:0]}};
			 end
		    2'b01: begin st_wstrb = 4'b0011 << alu_result[1:0];
		    		 st_wdata = {2{rs2_data[15:0]}};
			 end
		    default: begin st_wstrb = 4'b1111;
		    		 st_wdata = rs2_data;
			 end
	    endcase
    end

    wire [31:0] ld_shifted = mem_rdata >> {mem_addr[1:0], 3'b000};
    reg [31:0]  ld_data;
    always @(*) begin
	case (funct3)
	    3'b000: ld_data = {{24{ld_shifted[7]}}, ld_shifted[7:0]};	
	    3'b001: ld_data = {{16{ld_shifted[15]}}, ld_shifted[15:0]};	
	    3'b100: ld_data = {24'b0, ld_shifted[7:0]};
	    3'b101: ld_data = {16'b0, ld_shifted[15:0]};
	    default:ld_data = mem_rdata;
    endcase
    end




    localparam S_FETCH    = 2'd0; // Đi lấy lệnh
    localparam S_EXECUTE  = 2'd1; // Giải mã và tính toán
    localparam S_MEM_WAIT = 2'd2; // Chờ RAM trả lời (nếu có lệnh Load/Store)

    reg [1:0] state;

    always @(posedge clk or negedge resetn) begin
        if (!resetn) begin
            pc <= PROGADDR_RESET;
            state <= S_FETCH;
            mem_valid <= 0;
            mem_wstrb <= 0;
            rf_we <= 0;
        end else begin
            rf_we <= 0; // Mặc định tắt ghi thanh ghi để an toàn

            case (state)
                S_FETCH: begin
                    mem_addr  <= pc;
                    mem_valid <= 1;
                    mem_wstrb <= 4'b0000; // 0 = Đọc
                    
                    if (mem_ready && mem_valid) begin
                        instruction <= mem_rdata; // Bắt lấy lệnh từ RAM
                        mem_valid   <= 0;         // Cắt yêu cầu Bus
                        state       <= S_EXECUTE; // Chuyển sang xử lý
                    end
                end

                S_EXECUTE: begin
                    // Nếu là lệnh truy cập RAM (LW, SW)
                    if (mem_read || mem_write) begin
                        mem_addr  <= alu_result; // ALU tính ra địa chỉ RAM
                        mem_valid <= 1;
                        mem_wdata <= st_wdata;  
                        mem_wstrb <= mem_write ? st_wstrb : 4'b0000;
                        state     <= S_MEM_WAIT;
                    end 
                    // Nếu là các lệnh khác (Tính toán, Nhảy...)
                    else begin
                        // 1. Cập nhật Register File
                        if (reg_write) begin
                            rf_we <= 1;
                            // Chọn kết quả từ ALU hoặc PC+4 (cho lệnh JAL)
                            rf_wdata <= (result_src == 2'b10) ? (pc + 4) : alu_result;
                        end
                        
                        // 2. Cập nhật Bộ đếm PC
                        if (jalr) begin
			    pc <= alu_result & ~32'd1;
		    end else if ((branch && take_branch) || jump) begin
                            pc <= pc + imm; // Nhảy
                        end else begin
                            pc <= pc + 4;   // Đi tiếp
                        end
                        
                        state <= S_FETCH; // Quay lại đọc lệnh mới
                    end
                end

                S_MEM_WAIT: begin
                    if (mem_ready && mem_valid) begin
                        mem_valid <= 0;
                        
                        // Nếu là lệnh LW (Load), phải ghi dữ liệu lấy từ RAM vào thanh ghi
                        if (mem_read && reg_write) begin
                            rf_we <= 1;
                            rf_wdata <= ld_data; 
                        end
                        
                        pc <= pc + 4; // Lệnh Load/Store không bao giờ rẽ nhánh
                        state <= S_FETCH;
                    end
                end
            endcase
        end
    end

endmodule
