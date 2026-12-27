// Resource probe: 4 x OpenLA132 with configurable L1 cache geometry.
// This module is only used for synthesis sizing, not for implementation.
module cache_probe_top #(
    parameter ICC_SET_ASSOC = 1,
    parameter ICC_WAYSIZE   = 1024,
    parameter DCC_SET_ASSOC = 1,
    parameter DCC_WAYSIZE   = 1024,
    parameter HAS_ICC       = 1,
    parameter HAS_DCC       = 1
) (
    input  wire        clk,
    input  wire        rstn,
    input  wire [3:0]  ext_int,
    input  wire [31:0] boot_pc,
    output wire [127:0] dbg_addr,
    output wire [31:0]  dbg_busy
);
wire [3:0] sleeping;

genvar g;
generate
for (g = 0; g < 4; g = g + 1) begin : core
    wire [3:0]  arid, arlen, arcache, awid, awlen, awcache, wid, rid, bid;
    wire [31:0] araddr, rdata, awaddr, wdata;
    wire [2:0]  arsize, arprot, awsize, awprot;
    wire [1:0]  arburst, arlock, awburst, awlock, rresp, bresp;
    wire [3:0]  wstrb;
    wire        arvalid, arready, rlast, rvalid, rready;
    wire        awvalid, awready, wlast, wvalid, wready, bvalid, bready;

    assign arready = 1'b1;
    assign awready = 1'b1;
    assign wready  = 1'b1;
    assign rvalid  = arvalid;
    assign rlast   = 1'b1;
    assign rresp   = 2'b00;
    assign rid     = arid;
    assign rdata   = araddr ^ wdata;
    assign bvalid  = awvalid & wvalid;
    assign bresp   = 2'b00;
    assign bid     = awid;
    assign dbg_addr[g*32 +: 32] = araddr ^ awaddr ^ wdata ^ rdata ^ {arid, arlen, arcache, awid, awlen, awcache, wid, wstrb};
    assign dbg_busy[g*8 +: 8] = {sleeping[g], arvalid, awvalid, wvalid, rvalid, bvalid, arlen[0], awlen[0]};

    openla132_ip_top #(
        .HAS_ICC       (HAS_ICC),
        .ICC_SET_ASSOC (ICC_SET_ASSOC),
        .ICC_WAYSIZE   (ICC_WAYSIZE),
        .ICC_ECC_BITS  (1),
        .HAS_DCC       (HAS_DCC),
        .DCC_SET_ASSOC (DCC_SET_ASSOC),
        .DCC_WAYSIZE   (DCC_WAYSIZE),
        .DCC_ECC_BITS  (1)
    ) u_cpu (
        .clk          (clk),
        .hard_resetn  (rstn),
        .sleeping     (sleeping[g]),
        .ext_int      ({7'd0, ext_int[g]}),
        .ipi_pending  (1'b0),
        .ipi_clear    (),
        .snoop_req    (1'b0),
        .snoop_addr   (32'd0),
        .snoop_ack    (),
        .snoop_ll_clr (1'b0),
        .ll_reserved  (),
        .cpunum       (g[9:0]),
        .boot_pc      (boot_pc),
        .arid(arid), .araddr(araddr), .arlen(arlen), .arsize(arsize),
        .arburst(arburst), .arlock(arlock), .arcache(arcache), .arprot(arprot),
        .arvalid(arvalid), .arready(arready),
        .rid(rid), .rdata(rdata), .rresp(rresp), .rlast(rlast), .rvalid(rvalid), .rready(rready),
        .awid(awid), .awaddr(awaddr), .awlen(awlen), .awsize(awsize),
        .awburst(awburst), .awlock(awlock), .awcache(awcache), .awprot(awprot),
        .awvalid(awvalid), .awready(awready),
        .wid(wid), .wdata(wdata), .wstrb(wstrb), .wlast(wlast), .wvalid(wvalid), .wready(wready),
        .bid(bid), .bresp(bresp), .bvalid(bvalid), .bready(bready),
        .inst_sram_en(), .inst_sram_strb(), .inst_sram_wr(), .inst_sram_fetch(),
        .inst_sram_addr(), .inst_sram_wdata(), .inst_sram_rdata(32'd0),
        .data_sram_en(), .data_sram_strb(), .data_sram_wr(), .data_sram_fetch(),
        .data_sram_addr(), .data_sram_wdata(), .data_sram_rdata(32'd0),
        .inst_sram_ack(1'b0), .inst_sram_rrdy(1'b0), .inst_sram_resp(1'b0),
        .data_sram_ack(1'b0), .data_sram_rrdy(1'b0), .data_sram_resp(1'b0),
        .ibus0_valid(1'b0), .ibus0_base(32'd0), .ibus0_mask(32'd0),
        .ibus1_valid(1'b0), .ibus1_base(32'd0), .ibus1_mask(32'd0),
        .ibus2_valid(1'b0), .ibus2_base(32'd0), .ibus2_mask(32'd0),
        .ibus3_valid(1'b0), .ibus3_base(32'd0), .ibus3_mask(32'd0),
        .dbus0_valid(1'b0), .dbus0_base(32'd0), .dbus0_mask(32'd0),
        .dbus1_valid(1'b0), .dbus1_base(32'd0), .dbus1_mask(32'd0),
        .dbus2_valid(1'b0), .dbus2_base(32'd0), .dbus2_mask(32'd0),
        .dbus3_valid(1'b0), .dbus3_base(32'd0), .dbus3_mask(32'd0),
        .cjtag_sel(1'b0), .cjtag_trstn(rstn), .cjtag_clk(clk), .cjtag_tckc(1'b0),
        .cjtag_tmsc_i(1'b0), .cjtag_tmsc_o(), .cjtag_tmsc_oe(),
        .jtag_trstn(rstn), .jtag_tck(1'b0), .jtag_tms(1'b0), .jtag_tdi(1'b0), .jtag_tdo(),
        .test_mode(1'b0)
    );
end
endgenerate
endmodule
