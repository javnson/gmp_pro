/**
 * @file gmp_tpu_matvec.sv
 * @brief Banked, signed fixed-point matrix-vector engine for discrete plant updates.
 * @details One operation evaluates Y = round_sat(A[bank] X). Coefficients, X
 * and Y have WIDTH signed bits and FRAC fractional bits. Each dot product uses
 * full precision through the reduction tree and across all column groups.
 * No implicit clock crossings. Each input must meet clk setup and hold.
 */
`timescale 1ns/1ps
`default_nettype none

module gmp_tpu_matvec #(
    parameter integer ROWS  = 8,   ///< Number of output words.
    parameter integer COLS  = 12,  ///< Number of state and input words.
    parameter integer BANKS = 1,   ///< Number of resident coefficient matrices.
    parameter integer LANES = 4,   ///< Products issued per cycle.
    parameter integer WIDTH = 32,  ///< Signed word width, including sign.
    parameter integer FRAC  = 26   ///< Binary point, 0 through WIDTH-1.
) (
    input  wire                    clk,
    input  wire                    rst,          ///< Synchronous active high. Reload coefficients after reset.
    input  wire                    cfg_we,       ///< One write per idle clock, exclusive with start.
    input  wire                    cfg_vector,   ///< High for X, low for A.
    input  wire [31:0]             cfg_bank,     ///< A destination. Ignored for X.
    input  wire [31:0]             cfg_index,    ///< A row-major scalar offset or X column.
    input  wire signed [WIDTH-1:0] cfg_data,     ///< Signed, unshifted two's complement word.
    input  wire                    start,        ///< Assert for one idle cycle to launch.
    input  wire [31:0]             bank,         ///< Source matrix, sampled at launch.
    input  wire                    feedback,     ///< Copy Y to the leading entries of X at completion.
    output reg                     busy,         ///< High from accepted start through the last result write.
    output reg                     done,         ///< One cycle, all results committed and idle.
    output reg                     saturated,    ///< At least one clamped result. Clears on accepted start.
    output reg                     fault,        ///< Sticky command error, clear with rst.
    output reg [31:0]              cycles,       ///< Elapsed clocks. Held at completion count while idle.
    input  wire [31:0]             result_index, ///< Combinational result selector, sampled after done.
    output wire signed [WIDTH-1:0] result_data   ///< Y[result_index] or zero for an invalid selector.
);
    localparam integer GROUPS = (COLS + LANES - 1) / LANES;
    localparam integer WORDS = ROWS * GROUPS;
    localparam integer DEPTH = BANKS * WORDS;
    localparam integer LEVELS = $clog2(LANES);
    localparam integer PAD = 1 << LEVELS;
    localparam integer DOT_W = 2 * WIDTH + $clog2(COLS);
    localparam integer ADDR_W = DEPTH > 1 ? $clog2(DEPTH) : 1;
    localparam integer GROUP_W = GROUPS > 1 ? $clog2(GROUPS) : 1;
    localparam integer ROW_W = ROWS > 1 ? $clog2(ROWS) : 1;
    localparam integer BANK_W = BANKS > 1 ? $clog2(BANKS) : 1;
    localparam integer CFG_W = ROWS * COLS > 1 ? $clog2(ROWS * COLS) : 1;
    localparam integer COL_W = COLS > 1 ? $clog2(COLS) : 1;
    localparam integer STATES = ROWS < COLS ? ROWS : COLS;
    // Synchronous bank read, operand register, four multiplier stages, reduction tree.
    localparam integer STAGES = 6 + LEVELS;

    if (ROWS < 1 || COLS < 1 || BANKS < 1 || LANES < 1 ||
        WIDTH < 2 || FRAC < 0 || FRAC >= WIDTH) begin : g_bad_params
        initial $fatal(1, "Invalid gmp_tpu_matvec dimensions or fixed-point format");
    end

    reg signed [WIDTH-1:0] x [0:COLS-1];
    reg signed [WIDTH-1:0] y [0:ROWS-1];
    assign result_data = result_index < ROWS ? y[result_index[ROW_W-1:0]] : {WIDTH{1'b0}};

    wire command_error = (busy && (start || cfg_we)) || (start && cfg_we) ||
                         (start && bank >= BANKS) ||
                         (cfg_we && (cfg_vector ? cfg_index >= COLS :
                                      (cfg_bank >= BANKS || cfg_index >= ROWS * COLS)));
    wire launch = start && !command_error;
    wire write_word = cfg_we && !command_error;

    // Strip padding from the host interface. Each lane has an independent
    // synchronous coefficient RAM. A registered write can overlap launch.
    wire [CFG_W-1:0] linear = cfg_index[CFG_W-1:0];
    wire [ROW_W-1:0] wr_row = linear / COLS;
    wire [COL_W-1:0] wr_col = linear % COLS;
    reg [ADDR_W-1:0] wr_addr;
    reg signed [WIDTH-1:0] wr_word;
    reg [LANES-1:0] wr_enable;

    reg [ADDR_W-1:0] rd_addr;
    reg [GROUP_W-1:0] rd_group;
    reg [ROW_W-1:0] rd_row;
    reg issuing;
    reg do_feedback;
    reg finish;
    reg [STAGES-1:0] valid_pipe, last_pipe;
    reg [ROW_W-1:0] row_pipe [0:STAGES-1];

    // The read address advances exactly once per group. The datapath has no
    // stalls and a last marker, so no previous-row partial sum leaks forward.
    integer v;
    always @(posedge clk) begin
        if (rst) begin
            busy <= 0;
            done <= 0;
            cycles <= 0;
            fault <= 0;
            issuing <= 0;
            do_feedback <= 0;
            valid_pipe <= 0;
            last_pipe <= 0;
            rd_addr <= 0;
            rd_group <= 0;
            rd_row <= 0;
        end else begin
            done <= finish;
            if (command_error)
                fault <= 1;
            if (launch) begin
                busy <= 1;
                cycles <= 0;
                do_feedback <= feedback;
                issuing <= 1;
                rd_addr <= bank[BANK_W-1:0] * WORDS;
                rd_group <= 0;
                rd_row <= 0;
            end else if (busy) begin
                cycles <= cycles + 1'b1;
                if (finish)
                    busy <= 0;
            end
            valid_pipe[0] <= issuing;
            last_pipe[0] <= rd_group == GROUPS-1;
            row_pipe[0] <= rd_row;
            for (v = 1; v < STAGES; v = v+1) begin
                valid_pipe[v] <= valid_pipe[v-1];
                last_pipe[v] <= last_pipe[v-1];
                row_pipe[v] <= row_pipe[v-1];
            end
            if (issuing) begin
                if (rd_group == GROUPS-1) begin
                    rd_group <= 0;
                    if (rd_row == ROWS-1)
                        issuing <= 0;
                    else
                        rd_row <= rd_row + 1'b1;
                end else
                    rd_group <= rd_group + 1'b1;
                if (rd_group != GROUPS-1 || rd_row != ROWS-1)
                    rd_addr <= rd_addr + 1'b1;
            end
        end
    end

    integer col;
    always @(posedge clk) begin
        wr_addr <= cfg_bank[BANK_W-1:0] * WORDS + wr_row * GROUPS + wr_col / LANES;
        wr_word <= cfg_data;
        if (rst) begin
            wr_enable <= 0;
            for (col = 0; col < COLS; col = col+1)
                x[col] <= 0;
        end else begin
            for (col = 0; col < LANES; col = col+1)
                wr_enable[col] <= write_word && !cfg_vector && (wr_col % LANES == col);
            if (write_word && cfg_vector)
                x[cfg_index[COL_W-1:0]] <= cfg_data;
            else if (finish && do_feedback)
                for (col = 0; col < STATES; col = col+1)
                    x[col] <= y[col];
        end
    end

    // Unused lanes and tail coefficients are forced to exact zero. This
    // prevents a read of an unwritten RAM word from producing X in simulation.
    wire signed [DOT_W-1:0] tree [0:LEVELS][0:PAD-1];
    genvar lane, group_id, level, node;
    generate
        for (lane = 0; lane < PAD; lane = lane+1) begin : g_lane
            if (lane < LANES && lane < COLS) begin : g_active
                reg signed [WIDTH-1:0] coeff [0:DEPTH-1];
                wire signed [WIDTH-1:0] grouped_x [0:GROUPS-1];
                for (group_id = 0; group_id < GROUPS; group_id = group_id+1) begin : g_slice
                    if (group_id * LANES + lane < COLS)
                        assign grouped_x[group_id] = x[group_id * LANES + lane];
                    else
                        assign grouped_x[group_id] = 0;
                end

                reg signed [WIDTH-1:0] a_read, x_read, a_op, x_op;
                (* use_dsp = "yes" *) reg signed [2*WIDTH-1:0] p0;
                reg signed [2*WIDTH-1:0] p1, p2, p3;
                always @(posedge clk) begin
                    if (wr_enable[lane])
                        coeff[wr_addr] <= wr_word;
                    if (issuing) begin
                        a_read <= (rd_group == GROUPS-1 && (GROUPS-1)*LANES + lane >= COLS)
                                  ? {WIDTH{1'b0}} : coeff[rd_addr];
                        x_read <= grouped_x[rd_group];
                    end
                    a_op <= a_read;
                    x_op <= x_read;
                    p0 <= a_op * x_op;
                    p1 <= p0;
                    p2 <= p1;
                    p3 <= p2;
                end
                assign tree[0][lane] = $signed(p3);
            end else begin : g_padding
                assign tree[0][lane] = 0;
            end
        end
        for (level = 0; level < LEVELS; level = level+1) begin : g_level
            for (node = 0; node < (PAD >> (level+1)); node = node+1) begin : g_node
                reg signed [DOT_W-1:0] pair_sum;
                always @(posedge clk)
                    pair_sum <= $signed(tree[level][2*node]) + $signed(tree[level][2*node+1]);
                assign tree[level+1][node] = pair_sum;
            end
        end
    endgenerate

    reg signed [DOT_W-1:0] accumulator, row_sum, rounded_sum;
    reg [ROW_W-1:0] sum_row, rounded_row;
    reg sum_valid, rounded_valid;
    wire signed [DOT_W-1:0] full_sum = accumulator + $signed(tree[LEVELS][0]);
    // For negative inputs the arithmetic shift floors. Add half minus one
    // to round negative exact ties down, keeping the operation sign symmetric.
    localparam signed [DOT_W-1:0] HALF = ({{(DOT_W-1){1'b0}},1'b1} << FRAC) >> 1;
    wire signed [DOT_W-1:0] bias = (FRAC == 0) ? 0 :
                                    (row_sum[DOT_W-1] ? HALF - 1'b1 : HALF);
    localparam signed [WIDTH-1:0] MAX_WORD = {1'b0, {(WIDTH-1){1'b1}}};
    localparam signed [WIDTH-1:0] MIN_WORD = {1'b1, {(WIDTH-1){1'b0}}};
    wire upper = rounded_sum > MAX_WORD;
    wire lower = rounded_sum < MIN_WORD;

    integer row;
    always @(posedge clk) begin
        if (rst) begin
            accumulator <= 0;
            sum_valid <= 0;
            rounded_valid <= 0;
            finish <= 0;
            saturated <= 0;
            for (row = 0; row < ROWS; row = row+1)
                y[row] <= 0;
        end else begin
            sum_valid <= valid_pipe[STAGES-1] && last_pipe[STAGES-1];
            if (valid_pipe[STAGES-1]) begin
                if (last_pipe[STAGES-1]) begin
                    accumulator <= 0;
                    row_sum <= full_sum;
                    sum_row <= row_pipe[STAGES-1];
                end else
                    accumulator <= full_sum;
            end

            rounded_valid <= sum_valid;
            rounded_sum <= (row_sum + bias) >>> FRAC;
            rounded_row <= sum_row;
            finish <= 0;
            if (launch)
                saturated <= 0;
            if (rounded_valid) begin
                if (upper || lower)
                    saturated <= 1;
                y[rounded_row] <= upper ? MAX_WORD : lower ? MIN_WORD : rounded_sum[WIDTH-1:0];
                if (rounded_row == ROWS-1)
                    finish <= 1;
            end
        end
    end
endmodule

`default_nettype wire
