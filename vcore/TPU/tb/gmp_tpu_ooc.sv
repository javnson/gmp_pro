/**
 * @file gmp_tpu_ooc.sv
 * @brief Registered boundary for out-of-context timing of the isolated arithmetic core.
 * @details The fixture clocks every pin of the DUT including status outputs.
 * No package, board, clock crossing or bus performance can be inferred from
 * the timing of this isolated, fully synchronous register-to-register path.
 */
`timescale 1ns/1ps
`default_nettype none

module gmp_tpu_ooc #(
    parameter integer ROWS = 8, COLS = 14, BANKS = 2, LANES = 4, WIDTH = 32, FRAC = 26
) (
    input  wire clk, rst_in,
    input  wire cfg_we_in, cfg_vector_in, start_in, feedback_in,
    input  wire [31:0] cfg_bank_in, cfg_index_in, bank_in, result_index_in,
    input  wire signed [WIDTH-1:0] cfg_data_in,
    output reg busy_out, done_out, saturated_out, fault_out,
    output reg [31:0] cycles_out,
    output reg signed [WIDTH-1:0] result_data_out
);
    reg rst, cfg_we, cfg_vector, start, feedback;
    reg [31:0] cfg_bank, cfg_index, bank, result_index;
    reg signed [WIDTH-1:0] cfg_data;
    wire busy, done, saturated, fault;
    wire [31:0] cycles;
    wire signed [WIDTH-1:0] result_data;

    always @(posedge clk) begin
        rst <= rst_in;
        cfg_we <= cfg_we_in;
        cfg_vector <= cfg_vector_in;
        cfg_bank <= cfg_bank_in;
        cfg_index <= cfg_index_in;
        cfg_data <= cfg_data_in;
        start <= start_in;
        bank <= bank_in;
        feedback <= feedback_in;
        result_index <= result_index_in;
        busy_out <= busy;
        done_out <= done;
        saturated_out <= saturated;
        fault_out <= fault;
        cycles_out <= cycles;
        result_data_out <= result_data;
    end

    gmp_tpu_matvec #(
        .ROWS(ROWS), .COLS(COLS), .BANKS(BANKS), .LANES(LANES), .WIDTH(WIDTH), .FRAC(FRAC)
    ) core (.*);
endmodule

`default_nettype wire
