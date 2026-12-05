`timescale 1ns/1ps

//============================================================
// AMBA APB BASED FIFO CONTROLLER IP
// Address map:
// 0x00 : FIFO write
// 0x04 : FIFO read
// 0x08 : FIFO status
//
// Status bits:
// [0]     Full
// [1]     Empty
// [2]     Almost full
// [3]     Almost empty
// [4]     Overflow (sticky until reset)
// [5]     Underflow (sticky until reset)
// [10:6]  FIFO count
// [31:11] Reserved
//============================================================

module amba_apb_fifo_controller_ip #(
    parameter DATA_WIDTH  = 32,
    parameter DEPTH       = 16,
    parameter ADDR_WIDTH  = 4,
    parameter COUNT_WIDTH = 5
)(
    input  wire        PCLK,
    input  wire        PRESETn,
    input  wire        PSEL,
    input  wire        PENABLE,
    input  wire        PWRITE,
    input  wire [7:0]  PADDR,
    input  wire [31:0] PWDATA,
    output wire [31:0] PRDATA,
    output wire        PREADY,
    output wire        PSLVERR
);

    wire                   wr_en;
    wire                   rd_en;
    wire [DATA_WIDTH-1:0]  wdata;
    wire [DATA_WIDTH-1:0]  fifo_rdata;
    wire [ADDR_WIDTH-1:0]  wr_addr;
    wire [ADDR_WIDTH-1:0]  rd_addr;
    wire [COUNT_WIDTH-1:0] fifo_count;

    wire full;
    wire empty;
    wire almost_full;
    wire almost_empty;
    wire overflow;
    wire underflow;

    wire mem_wr_en;
    wire mem_rd_en;
    wire [DATA_WIDTH-1:0] mem_rdata;
    wire [31:0] status_reg;

    // APB slave interface
    apb_slave_interface #(
        .DATA_WIDTH(DATA_WIDTH)
    ) u_apb_slave (
        .PCLK(PCLK),
        .PRESETn(PRESETn),
        .PSEL(PSEL),
        .PENABLE(PENABLE),
        .PWRITE(PWRITE),
        .PADDR(PADDR),
        .PWDATA(PWDATA),
        .fifo_rdata(fifo_rdata),
        .status_reg(status_reg),
        .empty(empty),
        .wr_en(wr_en),
        .rd_en(rd_en),
        .wdata(wdata),
        .PRDATA(PRDATA),
        .PREADY(PREADY),
        .PSLVERR(PSLVERR)
    );

    // FIFO controller
    fifo_controller #(
        .DATA_WIDTH(DATA_WIDTH),
        .DEPTH(DEPTH),
        .ADDR_WIDTH(ADDR_WIDTH),
        .COUNT_WIDTH(COUNT_WIDTH)
    ) u_fifo_controller (
        .clk(PCLK),
        .rst_n(PRESETn),
        .wr_en(wr_en),
        .rd_en(rd_en),
        .wr_addr(wr_addr),
        .rd_addr(rd_addr),
        .fifo_count(fifo_count),
        .full(full),
        .empty(empty),
        .almost_full(almost_full),
        .almost_empty(almost_empty),
        .overflow(overflow),
        .underflow(underflow),
        .mem_we(mem_wr_en),
        .mem_re(mem_rd_en),
        .mem_rdata(mem_rdata),
        .rd_data(fifo_rdata)
    );

    // FIFO memory
    fifo_memory #(
        .DATA_WIDTH(DATA_WIDTH),
        .DEPTH(DEPTH),
        .ADDR_WIDTH(ADDR_WIDTH)
    ) u_fifo_memory (
        .clk(PCLK),
        .rst_n(PRESETn),
        .wr_en(mem_wr_en),
        .rd_en(mem_rd_en),
        .wr_addr(wr_addr),
        .rd_addr(rd_addr),
        .wdata(wdata),
        .rdata(mem_rdata)
    );

    // Status register
    status_register #(
        .COUNT_WIDTH(COUNT_WIDTH)
    ) u_status_register (
        .full(full),
        .empty(empty),
        .almost_full(almost_full),
        .almost_empty(almost_empty),
        .overflow(overflow),
        .underflow(underflow),
        .fifo_count(fifo_count),
        .status_reg(status_reg)
    );

endmodule

//============================================================
// APB SLAVE INTERFACE
//============================================================

module apb_slave_interface #(
    parameter DATA_WIDTH = 32
)(
    input  wire                  PCLK,
    input  wire                  PRESETn,
    input  wire                  PSEL,
    input  wire                  PENABLE,
    input  wire                  PWRITE,
    input  wire [7:0]            PADDR,
    input  wire [31:0]           PWDATA,
    input  wire [DATA_WIDTH-1:0] fifo_rdata,
    input  wire [31:0]           status_reg,
    input  wire                  empty,

    output reg                   wr_en,
    output reg                   rd_en,
    output reg [DATA_WIDTH-1:0]  wdata,
    output reg [31:0]            PRDATA,
    output reg                   PREADY,
    output reg                   PSLVERR
);

    localparam [7:0] FIFO_WRITE_ADDR = 8'h00;
    localparam [7:0] FIFO_READ_ADDR  = 8'h04;
    localparam [7:0] STATUS_ADDR     = 8'h08;

    wire access_phase;
    wire fifo_read_access;

    assign access_phase = PSEL && PENABLE;
    assign fifo_read_access =
        access_phase && !PWRITE && (PADDR == FIFO_READ_ADDR);

    // FIFO read handshake:
    // read_started issues exactly one FIFO read request.
    // read_done asserts after the synchronous read has had time to complete.
    // Both flags clear after the APB access phase ends.
    reg read_started;
    reg read_done;
    reg read_was_empty;

    always @(posedge PCLK or negedge PRESETn) begin
        if (!PRESETn) begin
            read_started  <= 1'b0;
            read_done     <= 1'b0;
            read_was_empty <= 1'b0;
        end else if (!fifo_read_access) begin
            read_started  <= 1'b0;
            read_done     <= 1'b0;
            read_was_empty <= 1'b0;
        end else begin
            if (!read_started) begin
                read_started   <= 1'b1;
                read_was_empty <= empty;
            end else if (!read_done) begin
                read_done <= 1'b1;
            end
        end
    end

    // APB combinational response logic
    always @(*) begin
        wr_en   = 1'b0;
        rd_en   = 1'b0;
        wdata   = {DATA_WIDTH{1'b0}};
        PRDATA  = 32'b0;
        PREADY  = 1'b0;
        PSLVERR = 1'b0;

        if (access_phase) begin

            if (PWRITE) begin
                // Write access completes immediately.
                PREADY = 1'b1;

                if (PADDR == FIFO_WRITE_ADDR) begin
                    wr_en = 1'b1;
                    wdata = PWDATA[DATA_WIDTH-1:0];
                end else begin
                    PSLVERR = 1'b1;
                end

            end else begin

                case (PADDR)

                    FIFO_READ_ADDR: begin
                        // Issue one read request only.
                        // Hold PREADY low while memory data is fetched.
                        rd_en  = !read_started;
                        PREADY = read_done;

                        // Return zero for a read requested while empty.
                        if (read_was_empty) begin
                            PRDATA = 32'b0;
                        end else begin
                            PRDATA = {
                                {(32-DATA_WIDTH){1'b0}},
                                fifo_rdata
                            };
                        end
                    end

                    STATUS_ADDR: begin
                        PREADY = 1'b1;
                        PRDATA = status_reg;
                    end

                    default: begin
                        PREADY  = 1'b1;
                        PSLVERR = 1'b1;
                    end

                endcase
            end
        end
    end

endmodule

//============================================================
// FIFO CONTROLLER
//============================================================

module fifo_controller #(
    parameter DATA_WIDTH  = 32,
    parameter DEPTH       = 16,
    parameter ADDR_WIDTH  = 4,
    parameter COUNT_WIDTH = 5
)(
    input  wire                   clk,
    input  wire                   rst_n,
    input  wire                   wr_en,
    input  wire                   rd_en,

    output reg [ADDR_WIDTH-1:0]   wr_addr,
    output reg [ADDR_WIDTH-1:0]   rd_addr,
    output reg [COUNT_WIDTH-1:0]  fifo_count,

    output wire                  full,
    output wire                  empty,
    output wire                  almost_full,
    output wire                  almost_empty,

    output reg                   overflow,
    output reg                   underflow,

    output wire                  mem_we,
    output wire                  mem_re,

    input  wire [DATA_WIDTH-1:0] mem_rdata,
    output wire [DATA_WIDTH-1:0] rd_data
);

    wire write_valid;
    wire read_valid;

    assign full         = (fifo_count == DEPTH);
    assign empty        = (fifo_count == 0);
    assign almost_full  = (fifo_count >= DEPTH-1);
    assign almost_empty = (fifo_count <= 1);

    // Valid requests change memory, pointers, and count.
    // Rejected requests set sticky overflow/underflow flags.
    assign write_valid = wr_en && !full;
    assign read_valid  = rd_en && !empty;

    assign mem_we  = write_valid;
    assign mem_re  = read_valid;
    assign rd_data = mem_rdata;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wr_addr    <= {ADDR_WIDTH{1'b0}};
            rd_addr    <= {ADDR_WIDTH{1'b0}};
            fifo_count <= {COUNT_WIDTH{1'b0}};
            overflow   <= 1'b0;
            underflow  <= 1'b0;
        end else begin

            if (wr_en && full)
                overflow <= 1'b1;

            if (rd_en && empty)
                underflow <= 1'b1;

            if (write_valid) begin
                if (wr_addr == DEPTH-1)
                    wr_addr <= {ADDR_WIDTH{1'b0}};
                else
                    wr_addr <= wr_addr + 1'b1;
            end

            if (read_valid) begin
                if (rd_addr == DEPTH-1)
                    rd_addr <= {ADDR_WIDTH{1'b0}};
                else
                    rd_addr <= rd_addr + 1'b1;
            end

            case ({write_valid, read_valid})
                2'b10: fifo_count <= fifo_count + 1'b1;
                2'b01: fifo_count <= fifo_count - 1'b1;
                default: fifo_count <= fifo_count;
            endcase

        end
    end

endmodule

//============================================================
// SYNCHRONOUS FIFO MEMORY
//============================================================

module fifo_memory #(
    parameter DATA_WIDTH = 32,
    parameter DEPTH      = 16,
    parameter ADDR_WIDTH = 4
)(
    input  wire                  clk,
    input  wire                  rst_n,
    input  wire                  wr_en,
    input  wire                  rd_en,
    input  wire [ADDR_WIDTH-1:0] wr_addr,
    input  wire [ADDR_WIDTH-1:0] rd_addr,
    input  wire [DATA_WIDTH-1:0] wdata,
    output reg [DATA_WIDTH-1:0]  rdata
);

    reg [DATA_WIDTH-1:0] mem [0:DEPTH-1];

    // Synchronous write port
    always @(posedge clk) begin
        if (wr_en)
            mem[wr_addr] <= wdata;
    end

    // Synchronous read port
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            rdata <= {DATA_WIDTH{1'b0}};
        else if (rd_en)
            rdata <= mem[rd_addr];
    end

endmodule

//============================================================
// COMBINATIONAL STATUS REGISTER
//============================================================

module status_register #(
    parameter COUNT_WIDTH = 5
)(
    input  wire                  full,
    input  wire                  empty,
    input  wire                  almost_full,
    input  wire                  almost_empty,
    input  wire                  overflow,
    input  wire                  underflow,
    input  wire [COUNT_WIDTH-1:0] fifo_count,
    output wire [31:0]           status_reg
);

    assign status_reg = {
        21'b0,
        fifo_count,
        underflow,
        overflow,
        almost_empty,
        almost_full,
        empty,
        full
    };

endmodule

 