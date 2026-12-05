
`timescale 1ns/1ps

module amba_apb_fifo_controller_ip_tb;

    //========================================================
    // DUT PARAMETERS
    //========================================================
    localparam DATA_WIDTH = 32;
    localparam DEPTH      = 16;
    localparam ADDR_WIDTH = 4;

    localparam FIFO_WRITE_ADDR = 8'h00;
    localparam FIFO_READ_ADDR  = 8'h04;
    localparam STATUS_ADDR     = 8'h08;

    //========================================================
    // APB SIGNALS
    //========================================================
    reg         PCLK;
    reg         PRESETn;
    reg         PSEL;
    reg         PENABLE;
    reg         PWRITE;
    reg  [7:0]  PADDR;
    reg  [31:0] PWDATA;

    wire [31:0] PRDATA;
    wire        PREADY;
    wire        PSLVERR;

    //========================================================
    // TESTBENCH VARIABLES
    //========================================================
    integer errors;
    integer i;
    reg [31:0] got;
    reg tests_done;

    //========================================================
    // DEVICE UNDER TEST
    //========================================================
    amba_apb_fifo_controller_ip #(
        .DATA_WIDTH(DATA_WIDTH),
        .DEPTH(DEPTH),
        .ADDR_WIDTH(ADDR_WIDTH)
    ) DUT (
        .PCLK(PCLK),
        .PRESETn(PRESETn),
        .PSEL(PSEL),
        .PENABLE(PENABLE),
        .PWRITE(PWRITE),
        .PADDR(PADDR),
        .PWDATA(PWDATA),
        .PRDATA(PRDATA),
        .PREADY(PREADY),
        .PSLVERR(PSLVERR)
    );

    //========================================================
    // 100 MHz CLOCK
    //========================================================
    initial begin
        PCLK = 1'b0;
        forever #5 PCLK = ~PCLK;
    end

    //========================================================
    // APB WRITE TASK
    //========================================================
    task apb_write;
        input [7:0] addr;
        input [31:0] data;

        integer wait_count;
        reg completed;

        begin
            completed  = 1'b0;
            wait_count = 0;

            // Setup phase
            @(negedge PCLK);
            PSEL    = 1'b1;
            PENABLE = 1'b0;
            PWRITE  = 1'b1;
            PADDR   = addr;
            PWDATA  = data;

            // Access phase
            @(negedge PCLK);
            PENABLE = 1'b1;

            // Wait for transfer completion
            while (!completed && wait_count < 10) begin
                @(posedge PCLK);
                #1;

                if (PREADY === 1'b1)
                    completed = 1'b1;
                else
                    wait_count = wait_count + 1;
            end

            if (!completed) begin
                $display("FAIL: Write timeout addr=%h", addr);
                errors = errors + 1;
            end
            else if (PSLVERR !== 1'b0) begin
                $display("FAIL: Write PSLVERR addr=%h", addr);
                errors = errors + 1;
            end

            // Return to idle
            @(negedge PCLK);
            PSEL    = 1'b0;
            PENABLE = 1'b0;
            PWRITE  = 1'b0;
            PADDR   = 8'h00;
            PWDATA  = 32'h00000000;
        end
    endtask

    //========================================================
    // APB READ TASK
    //========================================================
    task apb_read;
        input  [7:0] addr;
        output [31:0] data;

        integer wait_count;
        reg completed;

        begin
            completed  = 1'b0;
            wait_count = 0;
            data       = 32'hxxxxxxxx;

            // Setup phase
            @(negedge PCLK);
            PSEL    = 1'b1;
            PENABLE = 1'b0;
            PWRITE  = 1'b0;
            PADDR   = addr;
            PWDATA  = 32'h00000000;

            // Access phase
            @(negedge PCLK);
            PENABLE = 1'b1;

            // Wait for transfer completion
            while (!completed && wait_count < 10) begin
                @(posedge PCLK);
                #1;

                if (PREADY === 1'b1) begin
                    completed = 1'b1;
                    data = PRDATA;
                end
                else begin
                    wait_count = wait_count + 1;
                end
            end

            if (!completed) begin
                $display("FAIL: Read timeout addr=%h", addr);
                errors = errors + 1;
            end

            // End transfer
            @(negedge PCLK);
            PSEL    = 1'b0;
            PENABLE = 1'b0;
            PWRITE  = 1'b0;
            PADDR   = 8'h00;
        end
    endtask

    //========================================================
    // CHECK FIFO DATA
    //========================================================
    task check_fifo_read;
        input [31:0] expected_data;

        begin
            apb_read(FIFO_READ_ADDR, got);

            if (got !== expected_data) begin
                $display(
                    "FAIL: Expected=%h Actual=%h Time=%0t",
                    expected_data, got, $time
                );
                errors = errors + 1;
            end
            else begin
                $display("PASS: FIFO data=%h", got);
            end
        end
    endtask

    //========================================================
    // MAIN TEST SEQUENCE
    //========================================================
    initial begin
        errors     = 0;
        tests_done = 1'b0;

        // Initialize APB signals
        PRESETn = 1'b0;
        PSEL    = 1'b0;
        PENABLE = 1'b0;
        PWRITE  = 1'b0;
        PADDR   = 8'h00;
        PWDATA  = 32'h00000000;
        got     = 32'h00000000;

        // Initial reset
        repeat (3) @(negedge PCLK);
        PRESETn = 1'b1;
        repeat (2) @(negedge PCLK);

        //====================================================
        // TEST 1: BASIC FIFO READ/WRITE ORDERING
        //====================================================
        $display("\nTEST 1: FIFO read/write ordering");

        apb_write(FIFO_WRITE_ADDR, 32'h11111111);
        apb_write(FIFO_WRITE_ADDR, 32'h22222222);
        apb_write(FIFO_WRITE_ADDR, 32'h33333333);

        check_fifo_read(32'h11111111);
        check_fifo_read(32'h22222222);
        check_fifo_read(32'h33333333);

        //====================================================
        // TEST 2: EMPTY STATUS
        //====================================================
        $display("\nTEST 2: Empty status");

        apb_read(STATUS_ADDR, got);

        if (got[1] !== 1'b1 || got[10:6] !== 5'd0) begin
            $display("FAIL: Empty status=%h", got);
            errors = errors + 1;
        end
        else begin
            $display("PASS: Empty status=%h", got);
        end

        //====================================================
        // TEST 3: FILL FIFO
        //====================================================
        $display("\nTEST 3: Fill FIFO");

        for (i = 0; i < DEPTH; i = i + 1)
            apb_write(FIFO_WRITE_ADDR, 32'hA5000000 + i);

        apb_read(STATUS_ADDR, got);

        if (got[0] !== 1'b1 || got[10:6] !== 5'd16) begin
            $display("FAIL: Full status=%h", got);
            errors = errors + 1;
        end
        else begin
            $display("PASS: FIFO full; count=%0d", got[10:6]);
        end

        //====================================================
        // TEST 4: OVERFLOW PROTECTION
        //====================================================
        $display("\nTEST 4: Overflow protection");

        // Attempt one extra write when full
        apb_write(FIFO_WRITE_ADDR, 32'hDEADBEEF);
        apb_read(STATUS_ADDR, got);

        if (got[4] !== 1'b1 || got[10:6] !== 5'd16) begin
            $display("FAIL: Overflow status=%h", got);
            errors = errors + 1;
        end
        else begin
            $display("PASS: Overflow detected; count remains 16");
        end

        //====================================================
        // TEST 5: FIFO DATA ORDERING AFTER FILLING
        //====================================================
        $display("\nTEST 5: FIFO data ordering");

        for (i = 0; i < DEPTH; i = i + 1)
            check_fifo_read(32'hA5000000 + i);

        apb_read(STATUS_ADDR, got);

        if (got[1] !== 1'b1 || got[10:6] !== 5'd0) begin
            $display("FAIL: Empty after draining status=%h", got);
            errors = errors + 1;
        end
        else begin
            $display("PASS: FIFO empty after draining");
        end

        //====================================================
        // TEST 6: EMPTY FIFO AND UNDERFLOW
        //====================================================
        $display("\nTEST 6: FIFO empty and underflow");

        // Confirm FIFO is empty before extra read
        apb_read(STATUS_ADDR, got);

        if (got[1] !== 1'b1 || got[10:6] !== 5'd0) begin
            $display("FAIL: FIFO not empty before underflow test");
            $display("       Status=%h", got);
            errors = errors + 1;
        end
        else begin
            $display("PASS: FIFO is empty before extra read");
        end

        // Attempt to read from an empty FIFO
        apb_read(FIFO_READ_ADDR, got);

        // Check empty-read response
        if (got !== 32'h00000000) begin
            $display(
                "FAIL: Empty read expected=00000000 actual=%h",
                got
            );
            errors = errors + 1;
        end
        else begin
            $display("PASS: Empty read returned zero");
        end

        // Check underflow flag and count
        apb_read(STATUS_ADDR, got);

        if (got[5] !== 1'b1 ||
            got[1] !== 1'b1 ||
            got[10:6] !== 5'd0) begin

            $display("FAIL: Underflow status=%h", got);
            errors = errors + 1;
        end
        else begin
            $display("PASS: Underflow detected; count remains zero");
        end

        //====================================================
        // TEST 7: INVALID APB ADDRESS
        //====================================================
        $display("\nTEST 7: Invalid APB address");

        @(negedge PCLK);
        PSEL    = 1'b1;
        PENABLE = 1'b0;
        PWRITE  = 1'b0;
        PADDR   = 8'h0C;

        @(negedge PCLK);
        PENABLE = 1'b1;
        #1;

        if (PREADY !== 1'b1 || PSLVERR !== 1'b1) begin
            $display("FAIL: Invalid address response");
            errors = errors + 1;
        end
        else begin
            $display("PASS: Invalid address PSLVERR");
        end

        @(negedge PCLK);
        PSEL    = 1'b0;
        PENABLE = 1'b0;
        PADDR   = 8'h00;

        //====================================================
        // TEST 8: ALMOST-FULL AT 15 ENTRIES
        //====================================================
        $display("\nTEST 8: Almost-full");

        // Reset before this independent test
        PRESETn = 1'b0;
        repeat (2) @(negedge PCLK);
        PRESETn = 1'b1;
        repeat (2) @(negedge PCLK);

        for (i = 0; i < 15; i = i + 1)
            apb_write(FIFO_WRITE_ADDR, 32'h55000000 + i);

        apb_read(STATUS_ADDR, got);

        if (got[2] !== 1'b1 ||
            got[0] !== 1'b0 ||
            got[10:6] !== 5'd15) begin

            $display("FAIL: Almost-full status=%h", got);
            errors = errors + 1;
        end
        else begin
            $display("PASS: Almost-full; count=%0d", got[10:6]);
        end

        //====================================================
        // FINAL SUMMARY
        //====================================================
        $display("\n==============================================");

        if (errors == 0)
            $display("ALL TESTS PASSED");
        else
            $display("TESTS FAILED: %0d error(s)", errors);

        $display("==============================================");

        tests_done = 1'b1;
        #10;
        $finish;
    end

    //========================================================
    // WATCHDOG
    //========================================================
    initial begin
        #50000;
        if (!tests_done) begin
            $display("ERROR: Simulation watchdog timeout at %0t", $time);
            $finish;
        end
    end

    //========================================================
    // OPTIONAL VCD WAVEFORM DUMP
    //========================================================
    initial begin
        $dumpfile("amba_apb_fifo_controller_ip.vcd");
        $dumpvars(0, amba_apb_fifo_controller_ip_tb);
    end

endmodule