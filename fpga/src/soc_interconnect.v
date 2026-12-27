// 4-master AXI3 interconnect for the ACG720 4-core SoC.
//
// Each read and write channel has an independent round-robin arbiter which
// locks onto one master for the complete AXI transaction.  Four cores can
// therefore have one read and one write transaction in flight at the same
// time; a burst to DDR3 is never interleaved with another master's burst.
//
// Address map:
//   0x0000_0000 - 0x0FFF_FFFF : DDR3 (via AXI CDC bridge / DDR3 native bridge)
//   0x1C00_0000 - 0x1C00_1FFF : BootROM (8KB)
//   0x1FE0_0000 - 0x1FE0_0FFF : 16550A UART
//   0x1FE0_1000 - 0x1FE0_1FFF : microSD SPI master
//   0x1FE0_2000 - 0x1FE0_2FFF : SOC_CTRL / IPIC
module soc_interconnect(
    input  wire        clk,
    input  wire        rst,

    // ---------------- 4 master AXI3 slave ports (flattened per-core) -------
    input  wire [15:0]  m_arid,
    input  wire [127:0] m_araddr,
    input  wire [15:0]  m_arlen,
    input  wire [11:0]  m_arsize,
    input  wire [3:0]   m_arvalid,
    output wire [3:0]   m_arready,
    output wire [15:0]  m_rid,
    output wire [127:0] m_rdata,
    output wire [7:0]   m_rresp,
    output wire [3:0]   m_rlast,
    output wire [3:0]   m_rvalid,
    input  wire [3:0]   m_rready,
    input  wire [15:0]  m_awid,
    input  wire [127:0] m_awaddr,
    input  wire [15:0]  m_awlen,
    input  wire [11:0]  m_awsize,
    input  wire [3:0]   m_awvalid,
    output wire [3:0]   m_awready,
    input  wire [15:0]  m_wid,
    input  wire [127:0] m_wdata,
    input  wire [15:0]  m_wstrb,
    input  wire [3:0]   m_wlast,
    input  wire [3:0]   m_wvalid,
    output wire [3:0]   m_wready,
    output wire [15:0]  m_bid,
    output wire [7:0]   m_bresp,
    output wire [3:0]   m_bvalid,
    input  wire [3:0]   m_bready,

    // DDR3 bridge master-side AXI slave (via CDC in core_clk domain)
    output wire        br_arvalid,
    input  wire        br_arready,
    output wire [3:0]  br_arid,
    output wire [31:0] br_araddr,
    output wire [3:0]  br_arlen,
    output wire [2:0]  br_arsize,
    input  wire        br_rvalid,
    output wire        br_rready,
    input  wire [3:0]  br_rid,
    input  wire [31:0] br_rdata,
    input  wire [1:0]  br_rresp,
    input  wire        br_rlast,
    output wire        br_awvalid,
    input  wire        br_awready,
    output wire [3:0]  br_awid,
    output wire [31:0] br_awaddr,
    output wire [3:0]  br_awlen,
    output wire [2:0]  br_awsize,
    output wire        br_wvalid,
    input  wire        br_wready,
    output wire [3:0]  br_wid,
    output wire [31:0] br_wdata,
    output wire [3:0]  br_wstrb,
    output wire        br_wlast,
    input  wire        br_bvalid,
    output wire        br_bready,
    input  wire [3:0]  br_bid,
    input  wire [1:0]  br_bresp,

    // BootROM
    output wire        boot_ce,
    output wire [10:0] boot_addr,
    input  wire [31:0] boot_rdata,

    // UART simple bus
    output wire        uart_req,
    output wire        uart_we,
    output wire [2:0]  uart_addr,
    output wire [31:0] uart_wdata,
    output wire [3:0]  uart_wstrb,
    input  wire [31:0] uart_rdata,

    // microSD SPI master simple bus
    output wire        sd_req,
    output wire        sd_we,
    output wire [2:0]  sd_addr,
    output wire [31:0] sd_wdata,
    output wire [3:0]  sd_wstrb,
    input  wire [31:0] sd_rdata,

    // SOC_CTRL / IPIC simple bus
    output wire        soc_req,
    output wire        soc_we,
    output wire [11:0] soc_addr,
    output wire [31:0] soc_wdata,
    output wire [3:0]  soc_wstrb,
    input  wire [31:0] soc_rdata
);
    localparam TGT_DDR  = 3'd0;
    localparam TGT_BOOT = 3'd1;
    localparam TGT_UART = 3'd2;
    localparam TGT_SD   = 3'd3;
    localparam TGT_SOC  = 3'd4;
    localparam TGT_ERR  = 3'd5;

    localparam RD_IDLE     = 4'd0;
    localparam RD_DDR      = 4'd1;
    localparam RD_BOOT     = 4'd2;
    localparam RD_UART_REQ = 4'd3;
    localparam RD_UART_DAT = 4'd4;
    localparam RD_SD_REQ   = 4'd5;
    localparam RD_SD_DAT   = 4'd6;
    localparam RD_SOC_REQ  = 4'd7;
    localparam RD_SOC_DAT  = 4'd8;
    localparam RD_ERR      = 4'd9;

    localparam WR_IDLE       = 3'd0;
    localparam WR_DDR_W      = 3'd1;
    localparam WR_DDR_B      = 3'd2;
    localparam WR_SIMPLE_W   = 3'd3;
    localparam WR_SIMPLE_EX  = 3'd4;
    localparam WR_SIMPLE_RSP = 3'd5;
    localparam WR_ERR_W      = 3'd6;
    localparam WR_ERR_RSP    = 3'd7;

    function [2:0] dec_tgt;
        input [31:0] a;
        begin
            if (a[31:28] == 4'h0)
                dec_tgt = TGT_DDR;
            else if (a[31:13] == 19'hE000)
                dec_tgt = TGT_BOOT;
            else if (a[31:12] == 20'h1FE00)
                dec_tgt = TGT_UART;
            else if (a[31:12] == 20'h1FE01)
                dec_tgt = TGT_SD;
            else if (a[31:12] == 20'h1FE02)
                dec_tgt = TGT_SOC;
            else
                dec_tgt = TGT_ERR;
        end
    endfunction

    wire [2:0] ar_tgt [0:3];
    wire [2:0] aw_tgt [0:3];
    genvar gg;
    generate
        for (gg = 0; gg < 4; gg = gg + 1) begin : gen_dec
            assign ar_tgt[gg] = dec_tgt(m_araddr[gg*32 +: 32]);
            assign aw_tgt[gg] = dec_tgt(m_awaddr[gg*32 +: 32]);
        end
    endgenerate

    // ---------------- round-robin selection ----------------
    reg [1:0] rd_rr;
    reg [1:0] wr_rr;
    reg       rd_sel_v;
    reg [1:0] rd_sel;
    reg       wr_sel_v;
    reg [1:0] wr_sel;

    always @(*) begin
        rd_sel_v = 1'b0;
        rd_sel   = 2'd0;
        case (rd_rr)
            2'd0: begin
                if (m_arvalid[1]) begin rd_sel_v = 1'b1; rd_sel = 2'd1; end
                else if (m_arvalid[2]) begin rd_sel_v = 1'b1; rd_sel = 2'd2; end
                else if (m_arvalid[3]) begin rd_sel_v = 1'b1; rd_sel = 2'd3; end
                else if (m_arvalid[0]) begin rd_sel_v = 1'b1; rd_sel = 2'd0; end
            end
            2'd1: begin
                if (m_arvalid[2]) begin rd_sel_v = 1'b1; rd_sel = 2'd2; end
                else if (m_arvalid[3]) begin rd_sel_v = 1'b1; rd_sel = 2'd3; end
                else if (m_arvalid[0]) begin rd_sel_v = 1'b1; rd_sel = 2'd0; end
                else if (m_arvalid[1]) begin rd_sel_v = 1'b1; rd_sel = 2'd1; end
            end
            2'd2: begin
                if (m_arvalid[3]) begin rd_sel_v = 1'b1; rd_sel = 2'd3; end
                else if (m_arvalid[0]) begin rd_sel_v = 1'b1; rd_sel = 2'd0; end
                else if (m_arvalid[1]) begin rd_sel_v = 1'b1; rd_sel = 2'd1; end
                else if (m_arvalid[2]) begin rd_sel_v = 1'b1; rd_sel = 2'd2; end
            end
            default: begin
                if (m_arvalid[0]) begin rd_sel_v = 1'b1; rd_sel = 2'd0; end
                else if (m_arvalid[1]) begin rd_sel_v = 1'b1; rd_sel = 2'd1; end
                else if (m_arvalid[2]) begin rd_sel_v = 1'b1; rd_sel = 2'd2; end
                else if (m_arvalid[3]) begin rd_sel_v = 1'b1; rd_sel = 2'd3; end
            end
        endcase
    end

    always @(*) begin
        wr_sel_v = 1'b0;
        wr_sel   = 2'd0;
        case (wr_rr)
            2'd0: begin
                if (m_awvalid[1]) begin wr_sel_v = 1'b1; wr_sel = 2'd1; end
                else if (m_awvalid[2]) begin wr_sel_v = 1'b1; wr_sel = 2'd2; end
                else if (m_awvalid[3]) begin wr_sel_v = 1'b1; wr_sel = 2'd3; end
                else if (m_awvalid[0]) begin wr_sel_v = 1'b1; wr_sel = 2'd0; end
            end
            2'd1: begin
                if (m_awvalid[2]) begin wr_sel_v = 1'b1; wr_sel = 2'd2; end
                else if (m_awvalid[3]) begin wr_sel_v = 1'b1; wr_sel = 2'd3; end
                else if (m_awvalid[0]) begin wr_sel_v = 1'b1; wr_sel = 2'd0; end
                else if (m_awvalid[1]) begin wr_sel_v = 1'b1; wr_sel = 2'd1; end
            end
            2'd2: begin
                if (m_awvalid[3]) begin wr_sel_v = 1'b1; wr_sel = 2'd3; end
                else if (m_awvalid[0]) begin wr_sel_v = 1'b1; wr_sel = 2'd0; end
                else if (m_awvalid[1]) begin wr_sel_v = 1'b1; wr_sel = 2'd1; end
                else if (m_awvalid[2]) begin wr_sel_v = 1'b1; wr_sel = 2'd2; end
            end
            default: begin
                if (m_awvalid[0]) begin wr_sel_v = 1'b1; wr_sel = 2'd0; end
                else if (m_awvalid[1]) begin wr_sel_v = 1'b1; wr_sel = 2'd1; end
                else if (m_awvalid[2]) begin wr_sel_v = 1'b1; wr_sel = 2'd2; end
                else if (m_awvalid[3]) begin wr_sel_v = 1'b1; wr_sel = 2'd3; end
            end
        endcase
    end

    // ---------------- read path ----------------
    reg [3:0]  rd_st;
    reg [1:0]  rd_own;
    reg [3:0]  rd_id_r;
    reg [11:0] rd_off_r;
    reg [2:0]  rd_tgt_r;

    wire ar_sel_ddr = (ar_tgt[rd_sel] == TGT_DDR);
    wire rd_ddr_go  = (rd_st == RD_IDLE) && rd_sel_v && ar_sel_ddr && br_arready;
    wire rd_smp_go  = (rd_st == RD_IDLE) && rd_sel_v && !ar_sel_ddr;

    assign br_arvalid = (rd_st == RD_IDLE) && rd_sel_v && ar_sel_ddr;
    assign br_arid    = m_arid[rd_sel*4 +: 4];
    assign br_araddr  = m_araddr[rd_sel*32 +: 32];
    assign br_arlen   = m_arlen[rd_sel*4 +: 4];
    assign br_arsize  = m_arsize[rd_sel*3 +: 3];

    assign m_arready[0] = (rd_st == RD_IDLE) && rd_sel_v && (rd_sel == 2'd0) &&
                          (ar_sel_ddr ? br_arready : 1'b1);
    assign m_arready[1] = (rd_st == RD_IDLE) && rd_sel_v && (rd_sel == 2'd1) &&
                          (ar_sel_ddr ? br_arready : 1'b1);
    assign m_arready[2] = (rd_st == RD_IDLE) && rd_sel_v && (rd_sel == 2'd2) &&
                          (ar_sel_ddr ? br_arready : 1'b1);
    assign m_arready[3] = (rd_st == RD_IDLE) && rd_sel_v && (rd_sel == 2'd3) &&
                          (ar_sel_ddr ? br_arready : 1'b1);

    assign boot_ce   = rd_smp_go && (ar_tgt[rd_sel] == TGT_BOOT);
    assign boot_addr = m_araddr[rd_sel*32 + 2 +: 11];

    // Read response mux (broadcast to all masters, rvalid steered to owner)
    reg        rsp_valid;
    reg [31:0] rsp_rdata;
    reg [1:0]  rsp_rresp;
    reg        rsp_rlast;
    reg [3:0]  rsp_rid;
    always @(*) begin
        rsp_valid = 1'b0;
        rsp_rdata = 32'd0;
        rsp_rresp = 2'b00;
        rsp_rlast = 1'b1;
        rsp_rid   = rd_id_r;
        case (rd_st)
            RD_DDR: begin
                rsp_valid = br_rvalid;
                rsp_rdata = br_rdata;
                rsp_rresp = br_rresp;
                rsp_rlast = br_rlast;
                rsp_rid   = br_rid;
            end
            RD_BOOT: begin
                rsp_valid = 1'b1;
                rsp_rdata = boot_rdata;
            end
            RD_UART_DAT: begin
                rsp_valid = 1'b1;
                rsp_rdata = uart_rdata;
            end
            RD_SD_DAT: begin
                rsp_valid = 1'b1;
                rsp_rdata = sd_rdata;
            end
            RD_SOC_DAT: begin
                rsp_valid = 1'b1;
                rsp_rdata = soc_rdata;
            end
            RD_ERR: begin
                rsp_valid = 1'b1;
                rsp_rdata = 32'd0;
                rsp_rresp = 2'b10;
            end
            default: ;
        endcase
    end

    assign m_rvalid = rsp_valid ? (4'b0001 << rd_own) : 4'b0000;
    assign m_rid    = {4{rsp_rid}};
    assign m_rdata  = {4{rsp_rdata}};
    assign m_rresp  = {4{rsp_rresp}};
    assign m_rlast  = {4{rsp_rlast}};
    assign br_rready = (rd_st == RD_DDR) && m_rready[rd_own];

    // ---------------- write path ----------------
    reg [2:0]  wr_st;
    reg [1:0]  wr_own;
    reg [3:0]  wr_id_r;
    reg [11:0] wr_off_r;
    reg [2:0]  wr_tgt_r;
    reg [31:0] wr_wdata_r;
    reg [3:0]  wr_wstrb_r;

    wire aw_sel_ddr = (aw_tgt[wr_sel] == TGT_DDR);
    wire aw_sel_err = (aw_tgt[wr_sel] == TGT_ERR) || (aw_tgt[wr_sel] == TGT_BOOT);
    wire wr_ddr_go  = (wr_st == WR_IDLE) && wr_sel_v && aw_sel_ddr && br_awready;
    wire wr_smp_go  = (wr_st == WR_IDLE) && wr_sel_v && !aw_sel_ddr;

    assign br_awvalid = (wr_st == WR_IDLE) && wr_sel_v && aw_sel_ddr;
    assign br_awid    = m_awid[wr_sel*4 +: 4];
    assign br_awaddr  = m_awaddr[wr_sel*32 +: 32];
    assign br_awlen   = m_awlen[wr_sel*4 +: 4];
    assign br_awsize  = m_awsize[wr_sel*3 +: 3];

    assign m_awready[0] = (wr_st == WR_IDLE) && wr_sel_v && (wr_sel == 2'd0) &&
                          (aw_sel_ddr ? br_awready : 1'b1);
    assign m_awready[1] = (wr_st == WR_IDLE) && wr_sel_v && (wr_sel == 2'd1) &&
                          (aw_sel_ddr ? br_awready : 1'b1);
    assign m_awready[2] = (wr_st == WR_IDLE) && wr_sel_v && (wr_sel == 2'd2) &&
                          (aw_sel_ddr ? br_awready : 1'b1);
    assign m_awready[3] = (wr_st == WR_IDLE) && wr_sel_v && (wr_sel == 2'd3) &&
                          (aw_sel_ddr ? br_awready : 1'b1);

    // Write data channel
    wire wr_ddr_w = (wr_st == WR_DDR_W);
    assign br_wvalid = wr_ddr_w && m_wvalid[wr_own];
    assign br_wid    = m_wid[wr_own*4 +: 4];
    assign br_wdata  = m_wdata[wr_own*32 +: 32];
    assign br_wstrb  = m_wstrb[wr_own*4 +: 4];
    assign br_wlast  = m_wlast[wr_own];

    assign m_wready[0] = (wr_ddr_w && (wr_own == 2'd0)) ? br_wready :
                         ((wr_st == WR_SIMPLE_W || wr_st == WR_ERR_W) && (wr_own == 2'd0));
    assign m_wready[1] = (wr_ddr_w && (wr_own == 2'd1)) ? br_wready :
                         ((wr_st == WR_SIMPLE_W || wr_st == WR_ERR_W) && (wr_own == 2'd1));
    assign m_wready[2] = (wr_ddr_w && (wr_own == 2'd2)) ? br_wready :
                         ((wr_st == WR_SIMPLE_W || wr_st == WR_ERR_W) && (wr_own == 2'd2));
    assign m_wready[3] = (wr_ddr_w && (wr_own == 2'd3)) ? br_wready :
                         ((wr_st == WR_SIMPLE_W || wr_st == WR_ERR_W) && (wr_own == 2'd3));

    // Write response channel
    reg        bsp_valid;
    reg [1:0]  bsp_resp;
    reg [3:0]  bsp_id;
    always @(*) begin
        bsp_valid = 1'b0;
        bsp_resp  = 2'b00;
        bsp_id    = wr_id_r;
        case (wr_st)
            WR_DDR_B: begin
                bsp_valid = br_bvalid;
                bsp_resp  = br_bresp;
                bsp_id    = br_bid;
            end
            WR_SIMPLE_RSP: begin
                bsp_valid = 1'b1;
            end
            WR_ERR_RSP: begin
                bsp_valid = 1'b1;
                bsp_resp  = 2'b10;
            end
            default: ;
        endcase
    end
    assign m_bvalid = bsp_valid ? (4'b0001 << wr_own) : 4'b0000;
    assign m_bid    = {4{bsp_id}};
    assign m_bresp  = {4{bsp_resp}};
    assign br_bready = (wr_st == WR_DDR_B) && m_bready[wr_own];

    // ---------------- simple slave buses ----------------
    wire uart_rd_req  = (rd_st == RD_UART_REQ);
    wire uart_rd_busy = (rd_st == RD_UART_REQ) || (rd_st == RD_UART_DAT);
    wire sd_rd_req    = (rd_st == RD_SD_REQ);
    wire sd_rd_busy   = (rd_st == RD_SD_REQ) || (rd_st == RD_SD_DAT);
    wire soc_rd_req   = (rd_st == RD_SOC_REQ);
    wire soc_rd_busy  = (rd_st == RD_SOC_REQ) || (rd_st == RD_SOC_DAT);

    wire uart_wr_req  = (wr_st == WR_SIMPLE_EX) && (wr_tgt_r == TGT_UART) && !uart_rd_busy;
    wire sd_wr_req    = (wr_st == WR_SIMPLE_EX) && (wr_tgt_r == TGT_SD)   && !sd_rd_busy;
    wire soc_wr_req   = (wr_st == WR_SIMPLE_EX) && (wr_tgt_r == TGT_SOC)  && !soc_rd_busy;

    assign uart_req   = uart_rd_req || uart_wr_req;
    assign uart_we    = uart_wr_req;
    assign uart_addr  = uart_rd_req ? rd_off_r[4:2] : wr_off_r[4:2];
    assign uart_wdata = wr_wdata_r;
    assign uart_wstrb = wr_wstrb_r;

    assign sd_req     = sd_rd_req || sd_wr_req;
    assign sd_we      = sd_wr_req;
    assign sd_addr    = sd_rd_req ? rd_off_r[4:2] : wr_off_r[4:2];
    assign sd_wdata   = wr_wdata_r;
    assign sd_wstrb   = wr_wstrb_r;

    assign soc_req    = soc_rd_req || soc_wr_req;
    assign soc_we     = soc_wr_req;
    assign soc_addr   = soc_rd_req ? rd_off_r : wr_off_r;
    assign soc_wdata  = wr_wdata_r;
    assign soc_wstrb  = wr_wstrb_r;

    // ---------------- state machines ----------------
    always @(posedge clk) begin
        if (rst) begin
            rd_rr     <= 2'd0;
            rd_st     <= RD_IDLE;
            rd_own    <= 2'd0;
            rd_id_r   <= 4'd0;
            rd_off_r  <= 12'd0;
            rd_tgt_r  <= TGT_ERR;
            wr_rr     <= 2'd0;
            wr_st     <= WR_IDLE;
            wr_own    <= 2'd0;
            wr_id_r   <= 4'd0;
            wr_off_r  <= 12'd0;
            wr_tgt_r  <= TGT_ERR;
            wr_wdata_r <= 32'd0;
            wr_wstrb_r <= 4'd0;
        end else begin
            // ---------------- read FSM ----------------
            case (rd_st)
                RD_IDLE: begin
                    if (rd_ddr_go) begin
                        rd_rr    <= rd_sel;
                        rd_own   <= rd_sel;
                        rd_tgt_r <= TGT_DDR;
                        rd_st    <= RD_DDR;
                    end else if (rd_smp_go) begin
                        rd_rr    <= rd_sel;
                        rd_own   <= rd_sel;
                        rd_id_r  <= m_arid[rd_sel*4 +: 4];
                        rd_off_r <= m_araddr[rd_sel*32 +: 12];
                        rd_tgt_r <= ar_tgt[rd_sel];
                        case (ar_tgt[rd_sel])
                            TGT_BOOT: rd_st <= RD_BOOT;
                            TGT_UART: rd_st <= RD_UART_REQ;
                            TGT_SD:   rd_st <= RD_SD_REQ;
                            TGT_SOC:  rd_st <= RD_SOC_REQ;
                            default:  rd_st <= RD_ERR;
                        endcase
                    end
                end
                RD_DDR: begin
                    if (br_rvalid && br_rready && br_rlast)
                        rd_st <= RD_IDLE;
                end
                RD_BOOT: begin
                    if (rsp_valid && m_rready[rd_own])
                        rd_st <= RD_IDLE;
                end
                RD_UART_REQ: rd_st <= RD_UART_DAT;
                RD_UART_DAT: if (rsp_valid && m_rready[rd_own]) rd_st <= RD_IDLE;
                RD_SD_REQ:   rd_st <= RD_SD_DAT;
                RD_SD_DAT:   if (rsp_valid && m_rready[rd_own]) rd_st <= RD_IDLE;
                RD_SOC_REQ:  rd_st <= RD_SOC_DAT;
                RD_SOC_DAT:  if (rsp_valid && m_rready[rd_own]) rd_st <= RD_IDLE;
                RD_ERR:      if (rsp_valid && m_rready[rd_own]) rd_st <= RD_IDLE;
                default:     rd_st <= RD_IDLE;
            endcase

            // ---------------- write FSM ----------------
            case (wr_st)
                WR_IDLE: begin
                    if (wr_ddr_go) begin
                        wr_rr    <= wr_sel;
                        wr_own   <= wr_sel;
                        wr_tgt_r <= TGT_DDR;
                        wr_st    <= WR_DDR_W;
                    end else if (wr_smp_go) begin
                        wr_rr    <= wr_sel;
                        wr_own   <= wr_sel;
                        wr_id_r  <= m_awid[wr_sel*4 +: 4];
                        wr_off_r <= m_awaddr[wr_sel*32 +: 12];
                        wr_tgt_r <= aw_tgt[wr_sel];
                        if (aw_sel_err)
                            wr_st <= WR_ERR_W;
                        else
                            wr_st <= WR_SIMPLE_W;
                    end
                end
                WR_DDR_W: begin
                    if (br_wvalid && br_wready && br_wlast)
                        wr_st <= WR_DDR_B;
                end
                WR_DDR_B: begin
                    if (br_bvalid && br_bready)
                        wr_st <= WR_IDLE;
                end
                WR_SIMPLE_W: begin
                    if (m_wvalid[wr_own] && m_wready[wr_own]) begin
                        wr_wdata_r <= m_wdata[wr_own*32 +: 32];
                        wr_wstrb_r <= m_wstrb[wr_own*4 +: 4];
                        if (m_wlast[wr_own])
                            wr_st <= WR_SIMPLE_EX;
                    end
                end
                WR_SIMPLE_EX: begin
                    if (wr_tgt_r == TGT_UART) begin
                        if (!uart_rd_busy) wr_st <= WR_SIMPLE_RSP;
                    end else if (wr_tgt_r == TGT_SD) begin
                        if (!sd_rd_busy) wr_st <= WR_SIMPLE_RSP;
                    end else if (wr_tgt_r == TGT_SOC) begin
                        if (!soc_rd_busy) wr_st <= WR_SIMPLE_RSP;
                    end else begin
                        wr_st <= WR_SIMPLE_RSP;
                    end
                end
                WR_SIMPLE_RSP: begin
                    if (bsp_valid && m_bready[wr_own])
                        wr_st <= WR_IDLE;
                end
                WR_ERR_W: begin
                    if (m_wvalid[wr_own] && m_wready[wr_own] && m_wlast[wr_own])
                        wr_st <= WR_ERR_RSP;
                end
                WR_ERR_RSP: begin
                    if (bsp_valid && m_bready[wr_own])
                        wr_st <= WR_IDLE;
                end
                default: wr_st <= WR_IDLE;
            endcase
        end
    end
endmodule
