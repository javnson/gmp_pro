/**
 * @file gmp_tpu_matvec_tb.sv
 * @brief Compare every result, fault path and completion cycle against a serial reference.
 * @details Drive requests on falling edges. Results are inspected after the
 * rising-edge nonblocking assignments, including the cycle carrying done.
 */
`timescale 1ns/1ps
`default_nettype none

module gmp_tpu_matvec_tb #(
    parameter integer ROWS = 8,
    parameter integer COLS = 14,
    parameter integer BANKS = 2,
    parameter integer LANES = 4,
    parameter integer WIDTH = 32,
    parameter integer FRAC = 26
);
    localparam integer SIZE = ROWS * COLS;
    localparam integer REF_W = 2 * WIDTH + $clog2(COLS) + 2;
    localparam integer LATENCY = ROWS * ((COLS + LANES-1)/LANES) + 9 + $clog2(LANES);
    localparam signed [WIDTH-1:0] LO = {1'b1, {(WIDTH-1){1'b0}}};
    localparam signed [WIDTH-1:0] HI = {1'b0, {(WIDTH-1){1'b1}}};
    localparam signed [REF_W-1:0] SCALE = {{(REF_W-1){1'b0}}, 1'b1} << FRAC;
    reg clk = 0;
    always #2 clk = !clk;

    reg rst = 1;
    reg cfg_we = 0, cfg_vector = 0;
    reg [31:0] cfg_bank = 0, cfg_index = 0;
    reg signed [WIDTH-1:0] cfg_data = 0;
    reg start = 0, feedback = 0;
    reg [31:0] bank = 0;
    wire busy, done, saturated, fault;
    wire [31:0] cycles;
    reg [31:0] result_index = 0;
    wire signed [WIDTH-1:0] result_data;

    gmp_tpu_matvec
`ifndef GMP_TPU_POST_SYNTH
        #(.ROWS(ROWS), .COLS(COLS), .BANKS(BANKS), .LANES(LANES), .WIDTH(WIDTH), .FRAC(FRAC))
`endif
        dut (.*);

    reg signed [WIDTH-1:0] matrix [0:BANKS*SIZE-1];
    reg signed [WIDTH-1:0] vector_in [0:COLS-1];
    reg signed [WIDTH-1:0] expected [0:ROWS-1];
    reg expect_sat;
    integer checked = 0;

    task automatic tick;
        begin
            @(posedge clk);
            #0.1;
        end
    endtask

    task automatic reset;
        begin
            @(negedge clk);
            rst = 1;
            start = 0;
            cfg_we = 0;
            tick();
            if ({busy, done, fault, saturated, cycles} !== 0)
                $fatal(1, "reset did not clear status");
            rst = 0;
        end
    endtask

    task automatic write_config(input reg is_vector, input integer b, input integer i,
                                input reg signed [WIDTH-1:0] value);
        begin
            @(negedge clk);
            cfg_vector = is_vector;
            cfg_we = 1;
            cfg_bank = b;
            cfg_index = i;
            cfg_data = value;
            tick();
            cfg_we = 0;
            if (busy || done)
                $fatal(1, "write caused a spurious operation");
        end
    endtask

    task automatic load;
        integer i;
        begin
            for (i = 0; i < COLS; i = i+1)
                write_config(1, -1, i, vector_in[i]);
            for (i = 0; i < BANKS * SIZE; i = i+1)
                write_config(0, i/SIZE, i%SIZE, matrix[i]);
            if (fault !== 0)
                $fatal(1, "valid write rejected");
        end
    endtask

    // Use magnitude division and remainder as an independent tie rule.
    task automatic reference(input integer b);
        reg signed [REF_W-1:0] total, magnitude, rounded;
        integer i, j;
        begin
            expect_sat = 0;
            for (i = 0; i < ROWS; i = i+1) begin
                total = 0;
                for (j = 0; j < COLS; j = j+1)
                    total = total + matrix[b*SIZE+i*COLS+j] * vector_in[j];
                magnitude = total < 0 ? -total : total;
                rounded = magnitude / SCALE;
                if (2 * (magnitude % SCALE) >= SCALE)
                    rounded = rounded + 1;
                if (total < 0)
                    rounded = -rounded;
                if (rounded > HI) begin
                    expected[i] = HI;
                    expect_sat = 1;
                end else if (rounded < LO) begin
                    expected[i] = LO;
                    expect_sat = 1;
                end else
                    expected[i] = rounded[WIDTH-1:0];
            end
        end
    endtask

    task automatic run(input integer b, input reg fb, input reg collide);
        integer i, c;
        begin
            reference(b);
            @(negedge clk);
            start = 1;
            bank = b;
            feedback = fb;
            tick();
            if ({busy, done, saturated} !== 3'b100 || cycles !== 0)
                $fatal(1, "bad launch at operation %0d", checked);
            start = 0;
            feedback = !fb;
            bank = (b+1) % BANKS;
            for (c = 1; c <= LATENCY; c = c+1) begin
                if (collide) begin
                    start = (c == 1);
                    cfg_we = (c == 2);
                    cfg_vector = 1;
                    cfg_index = COLS-1;
                    cfg_data = ~vector_in[COLS-1];
                end
                tick();
                if ({busy, done} !== (c == LATENCY ? 2'b01 : 2'b10) || cycles !== c)
                    $fatal(1, "unexpected handshake cycle=%0d busy=%b done=%b count=%0d", c, busy, done, cycles);
                if (fault !== collide)
                    $fatal(1, "unexpected fault value");
            end
            if (saturated !== expect_sat)
                $fatal(1, "bad saturation flag at operation %0d", checked);
            // Asynchronous read check in the done cycle, allowing up to 512 rows.
            for (i = 0; i < ROWS; i = i+1) begin
                result_index = i;
                #0.002;
                if (result_data !== expected[i])
                    $fatal(1, "op=%0d bank=%0d row=%0d got=%0d expected=%0d",
                           checked, b, i, $signed(result_data), $signed(expected[i]));
                if (fb && i < COLS)
                    vector_in[i] = expected[i];
            end
            result_index = ROWS;
            #0.002;
            if (result_data !== 0)
                $fatal(1, "out-of-range result read");
            checked = checked + 1;
        end
    endtask

    integer i, j, pass_id;
    integer seed = 32'h44332211;
    initial begin
        // The optional Vivado functional netlist has an initial global reset.
        repeat (32) tick();
        reset();
        write_config(0, BANKS, 0, 0);
        if (fault !== 1) $fatal(1, "bank address accepted");
        reset();
        write_config(0, 0, SIZE, 0);
        if (fault !== 1) $fatal(1, "coefficient address accepted");
        reset();
        write_config(1, 0, COLS, 0);
        if (fault !== 1) $fatal(1, "vector address accepted");
        reset();
        bank = BANKS;
        start = 1;
        tick();
        if ({fault, busy} !== 2'b10) $fatal(1, "invalid start accepted");
        reset();
        bank = 0;
        cfg_index = 0;
        cfg_we = 1;
        start = 1;
        tick();
        if ({fault, busy} !== 2'b10) $fatal(1, "simultaneous start and write accepted");
        reset();

        for (i = 0; i < BANKS * SIZE; i = i+1) matrix[i] = LO;
        for (i = 0; i < COLS; i = i+1) vector_in[i] = LO;
        load();
        run(BANKS-1, 0, 0);
        for (i = 0; i < COLS; i = i+1) begin
            vector_in[i] = HI;
            write_config(1, 0, i, HI);
        end
        run(0, 0, 0);
        // Opposite extremes cancel before the row is rounded.
        for (i = 0; i < BANKS * SIZE; i = i+1)
            matrix[i] = (i % COLS) % 2 ? HI : LO;
        if (COLS % 2)
            for (i = COLS-1; i < BANKS * SIZE; i = i+COLS) matrix[i] = 1;
        load();
        run(0, 0, 0);

        for (i = 0; i < BANKS * SIZE; i = i+1) matrix[i] = 0;
        for (i = 0; i < COLS; i = i+1) vector_in[i] = 1;
        if (FRAC > 0) begin
            for (j = 0; j < 6; j = j+1) begin
                // One LSB below, on and above each signed half tie.
                matrix[0] = (j < 3 ? 1 : -1) * ((SCALE / 2) + (j % 3) - 1);
                load();
                run(0, 0, 0);
            end
        end

        // Reset an active transaction late enough to leave valid data in flight.
        load();
        start = 1;
        tick();
        start = 0;
        repeat (LATENCY-3) tick();
        reset();
        repeat (LATENCY) begin
            tick();
            if ({busy, done, fault} !== 0)
                $fatal(1, "aborted transaction escaped reset");
        end

        for (pass_id = 0; pass_id < 8; pass_id = pass_id+1) begin
            for (i = 0; i < BANKS * SIZE; i = i+1)
                matrix[i] = $signed($random(seed)) >>> (32-WIDTH + pass_id % 5);
            for (i = 0; i < COLS; i = i+1)
                vector_in[i] = $signed($random(seed)) >>> (32-WIDTH + pass_id % 4);
            load();
            for (j = 0; j < 8; j = j+1)
                run(j % BANKS, (j % 3 != 0), 0);
        end
        run(0, 1, 1);
        tick();
        if ({fault, done, busy} !== 3'b100 || cycles !== LATENCY)
            $fatal(1, "fault must persist and done must deassert");
        reset();
        $display("PASS rows=%0d cols=%0d banks=%0d lanes=%0d width=%0d frac=%0d ops=%0d latency=%0d",
                 ROWS, COLS, BANKS, LANES, WIDTH, FRAC, checked, LATENCY);
        $finish;
    end

    initial begin
        repeat (1000 + 64 * (SIZE * BANKS + COLS) + 128 * LATENCY) @(posedge clk);
        $fatal(1, "watchdog expired");
    end
endmodule

`default_nettype wire
