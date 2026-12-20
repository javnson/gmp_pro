/**
 * @file finc_ku5p_hil.sv
 * @brief FINC_KU5P PCIe/DDR shell for the GMP matrix replay engine.
 * The XDMA memory path and the local reader share the MIG through SmartConnect.
 * All application handshakes use axi_clk. Only the calibration indication crosses
 * here; the memory data crosses in the interconnect's clock converter.
 */
`timescale 1ns/1ps
`default_nettype none

module finc_ku5p_hil (
    input  wire        ref_p, ref_n, perst_n,
    input  wire [7:0]  rx_p, rx_n,
    output wire [7:0]  tx_p, tx_n,
    input  wire        memclk_p, memclk_n,
    output wire [16:0] ddr_adr,
    output wire [1:0]  ddr_ba,
    output wire [0:0]  ddr_bg, ddr_ck_t, ddr_ck_c, ddr_cs_n, ddr_cke, ddr_odt,
    output wire        ddr_act_n, ddr_reset_n,
    inout  wire [7:0]  ddr_dm_n, ddr_dqs_t, ddr_dqs_c,
    inout  wire [63:0] ddr_dq
);
    wire pcie_ref, fabric_ref;
    IBUFDS_GTE4 #(.REFCLK_HROW_CK_SEL(2'b00)) pcie_input (
        .I(ref_p), .IB(ref_n), .CEB(1'b0), .O(pcie_ref), .ODIV2(fabric_ref)
    );

    wire axi_clk, axi_reset_n, calibrated, ready;
    xpm_cdc_single #(.DEST_SYNC_FF(3), .SRC_INPUT_REG(0)) calibration_sync (
        .src_clk(1'b0), .src_in(calibrated), .dest_clk(axi_clk), .dest_out(ready)
    );

    wire [31:0] wa, wd, ra, rd, dma_addr, dma_data;
    wire [3:0] ws;
    wire [1:0] bresp, rresp, dma_resp;
    wire wav, war, wv, wr, bv, br, rav, rar, rv, rr;
    wire dma_av, dma_ar, dma_rv, dma_rr;

    ku_bus platform (
        .sys_clk(fabric_ref), .sys_clk_gt(pcie_ref), .sys_rst_n(perst_n),
        .pcie_rxp(rx_p), .pcie_rxn(rx_n), .pcie_txp(tx_p), .pcie_txn(tx_n),
        .osc_clk_p(memclk_p), .osc_clk_n(memclk_n), .ddr_rst(~perst_n),
        .ddr_adr(ddr_adr), .ddr_ba(ddr_ba), .ddr_bg(ddr_bg),
        .ddr_ck_t(ddr_ck_t), .ddr_ck_c(ddr_ck_c), .ddr_act_n(ddr_act_n),
        .ddr_cs_n(ddr_cs_n), .ddr_cke(ddr_cke), .ddr_odt(ddr_odt),
        .ddr_reset_n(ddr_reset_n), .ddr_dm_n(ddr_dm_n), .ddr_dq(ddr_dq),
        .ddr_dqs_t(ddr_dqs_t), .ddr_dqs_c(ddr_dqs_c),
        .axi_clk(axi_clk), .axi_reset_n(axi_reset_n), .calibrated(calibrated),
        .ctl_awaddr(wa), .ctl_awprot(), .ctl_awvalid(wav), .ctl_awready(war),
        .ctl_wdata(wd), .ctl_wstrb(ws), .ctl_wvalid(wv), .ctl_wready(wr),
        .ctl_bresp(bresp), .ctl_bvalid(bv), .ctl_bready(br),
        .ctl_araddr(ra), .ctl_arprot(), .ctl_arvalid(rav), .ctl_arready(rar),
        .ctl_rdata(rd), .ctl_rresp(rresp), .ctl_rvalid(rv), .ctl_rready(rr),
        .acc_araddr(dma_addr), .acc_arprot(3'b000), .acc_arvalid(dma_av), .acc_arready(dma_ar),
        .acc_rdata(dma_data), .acc_rresp(dma_resp), .acc_rvalid(dma_rv), .acc_rready(dma_rr)
    );

    gmp_hil_axi engine (
        .aclk(axi_clk), .aresetn(axi_reset_n), .ddr_ready(ready),
        .s_axi_awaddr(wa), .s_axi_awvalid(wav), .s_axi_awready(war),
        .s_axi_wdata(wd), .s_axi_wstrb(ws), .s_axi_wvalid(wv), .s_axi_wready(wr),
        .s_axi_bresp(bresp), .s_axi_bvalid(bv), .s_axi_bready(br),
        .s_axi_araddr(ra), .s_axi_arvalid(rav), .s_axi_arready(rar),
        .s_axi_rdata(rd), .s_axi_rresp(rresp), .s_axi_rvalid(rv), .s_axi_rready(rr),
        .m_axi_araddr(dma_addr), .m_axi_arvalid(dma_av), .m_axi_arready(dma_ar),
        .m_axi_rdata(dma_data), .m_axi_rresp(dma_resp), .m_axi_rvalid(dma_rv), .m_axi_rready(dma_rr)
    );
endmodule
`default_nettype wire
