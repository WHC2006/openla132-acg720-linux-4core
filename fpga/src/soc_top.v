// LA32 Linux SoC for CoreCourse ACG720 (GW5AT-138B)
// - 4 x OpenLA132 cores (MMU + 1KB direct-mapped L1 I/D caches each)
// - 256MB DDR3 via Gowin native controller
// - 16550A UART at 0x1fe00000
// - BootROM at 0x1c000000 (8KB: SD card boot loader + UART flasher)
// - microSD card in SPI mode at 0x1fe01000
// - SOC_CTRL / IPIC at 0x1fe02000
// - shared 16KB coherent L2 + hardware L1 snoop invalidation
// - HDMI 640x480 text terminal mirroring UART TX
module soc_top(
    input  wire        clk50M,

    output wire        uart_tx,
    input  wire        uart_rx,

    // microSD socket (SPI mode: DAT3=CS, CMD=MOSI, DAT0=MISO, CLK=SCLK)
    output wire        sd_clk,
    output wire        sd_cmd,
    input  wire        sd_dat0,
    output wire        sd_dat1,
    output wire        sd_dat2,
    output wire        sd_dat3,

    // DDR3
    output wire [13:0] ddr_addr,
    output wire [2:0]  ddr_ba,
    output wire        ddr_cs_n,
    output wire        ddr_ras_n,
    output wire        ddr_cas_n,
    output wire        ddr_we_n,
    output wire        ddr_clk_p,
    output wire        ddr_clk_n,
    output wire        ddr_cke,
    output wire        ddr_odt,
    output wire        ddr_reset_n,
    output wire [1:0]  ddr_dm,
    inout  wire [15:0] ddr_dq,
    inout  wire [1:0]  ddr_dqs_p,
    inout  wire [1:0]  ddr_dqs_n,

    // HDMI
    output wire        hdmi1_clk_p,
    output wire        hdmi1_clk_n,
    output wire [2:0]  hdmi1_dat_p,
    output wire [2:0]  hdmi1_dat_n,
    output wire        hdmi1_oe,
    output wire        hdmi2_clk_p,
    output wire        hdmi2_clk_n,
    output wire [2:0]  hdmi2_dat_p,
    output wire [2:0]  hdmi2_dat_n,
    output wire        hdmi2_oe,

    output wire [1:0]  led
);
    // ===================== Clocks and reset =====================
    wire clk200, clk125, clk25, clk24, pll_lock;

    soc_pll u_pll(
        .clkin (clk50M),
        .reset (1'b0),
        .clk200(clk200),
        .clk125(clk125),
        .clk25 (clk25),
        .clk24 (clk24),
        .lock  (pll_lock)
    );

    reg [15:0] por_cnt;
    initial por_cnt = 16'd0;
    always @(posedge clk50M)
        if (!por_cnt[15]) por_cnt <= por_cnt + 16'd1;
    wire por_done = por_cnt[15];

    wire ddr_rst_n = por_done & pll_lock;
    wire soc_clk;
    wire ddr_rst;
    wire ddr_calib_done;

    // SoC reset: held while POR, PLL or DDR calibration is not ready.
    wire soc_arst = ~por_done | ~ddr_calib_done | ddr_rst;
    reg [2:0] soc_rst_sr;
    always @(posedge soc_clk or posedge soc_arst) begin
        if (soc_arst)
            soc_rst_sr <= 3'b111;
        else
            soc_rst_sr <= {soc_rst_sr[1:0], 1'b0};
    end
    wire soc_rst = soc_rst_sr[2];

    // Core clock (24MHz, meets CPU timing) and its synchronized reset.
    wire core_clk = clk24;
    reg [2:0] core_rst_sr;
    always @(posedge core_clk or posedge soc_arst) begin
        if (soc_arst)
            core_rst_sr <= 3'b111;
        else
            core_rst_sr <= {core_rst_sr[1:0], 1'b0};
    end
    wire core_rst = core_rst_sr[2];

    // ===================== DDR3 controller =====================
    wire [2:0]   ddr_cmd;
    wire         ddr_cmd_en;
    wire [27:0]  ddr_addr_w;
    wire         ddr_cmd_ready;
    wire [127:0] ddr_wr_data;
    wire         ddr_wr_data_en;
    wire         ddr_wr_data_end;
    wire [15:0]  ddr_wr_data_mask;
    wire         ddr_wr_data_rdy;
    wire [127:0] ddr_rd_data;
    wire         ddr_rd_data_valid;
    wire         ddr_rd_data_end;
    wire         ddr_pll_stop;
    wire         ddr_sr_ack, ddr_ref_ack;

    DDR3_IP u_ddr3(
        .clk                (clk50M),
        .pll_stop           (ddr_pll_stop),
        .memory_clk         (clk200),
        .pll_lock           (pll_lock),
        .rst_n              (ddr_rst_n),
        .clk_out            (soc_clk),
        .ddr_rst            (ddr_rst),
        .init_calib_complete(ddr_calib_done),
        .cmd_ready          (ddr_cmd_ready),
        .cmd                (ddr_cmd),
        .cmd_en             (ddr_cmd_en),
        .addr               (ddr_addr_w),
        .wr_data_rdy        (ddr_wr_data_rdy),
        .wr_data            (ddr_wr_data),
        .wr_data_en         (ddr_wr_data_en),
        .wr_data_end        (ddr_wr_data_end),
        .wr_data_mask       (ddr_wr_data_mask),
        .rd_data            (ddr_rd_data),
        .rd_data_valid      (ddr_rd_data_valid),
        .rd_data_end        (ddr_rd_data_end),
        .sr_req             (1'b0),
        .ref_req            (1'b0),
        .sr_ack             (ddr_sr_ack),
        .ref_ack            (ddr_ref_ack),
        .burst              (1'b1),
        .O_ddr_addr         (ddr_addr),
        .O_ddr_ba           (ddr_ba),
        .O_ddr_cs_n         (ddr_cs_n),
        .O_ddr_ras_n        (ddr_ras_n),
        .O_ddr_cas_n        (ddr_cas_n),
        .O_ddr_we_n         (ddr_we_n),
        .O_ddr_clk          (ddr_clk_p),
        .O_ddr_clk_n        (ddr_clk_n),
        .O_ddr_cke          (ddr_cke),
        .O_ddr_odt          (ddr_odt),
        .O_ddr_reset_n      (ddr_reset_n),
        .O_ddr_dqm          (ddr_dm),
        .IO_ddr_dq          (ddr_dq),
        .IO_ddr_dqs         (ddr_dqs_p),
        .IO_ddr_dqs_n       (ddr_dqs_n)
    );

    // ===================== 4-core AXI master buses =====================
    wire [15:0]  m_arid, m_arlen;
    wire [127:0] m_araddr;
    wire [11:0]  m_arsize;
    wire [3:0]   m_arvalid, m_arready;
    wire [15:0]  m_rid;
    wire [127:0] m_rdata;
    wire [7:0]   m_rresp;
    wire [3:0]   m_rlast, m_rvalid, m_rready;
    wire [15:0]  m_awid, m_awlen;
    wire [127:0] m_awaddr;
    wire [11:0]  m_awsize;
    wire [3:0]   m_awvalid, m_awready;
    wire [15:0]  m_wid, m_wstrb;
    wire [127:0] m_wdata;
    wire [3:0]   m_wlast, m_wvalid, m_wready;
    wire [15:0]  m_bid;
    wire [7:0]   m_bresp;
    wire [3:0]   m_bvalid, m_bready;

    // core control / IPI
    wire [3:0]   core_sleeping;
    wire [3:0]   core_release;
    wire [31:0]  core_boot_pc1, core_boot_pc2, core_boot_pc3;
    wire [3:0]   ipi_pending, ipi_clear;

    // ===================== Interconnect wires =====================
    wire        br_arvalid, br_arready;
    wire [3:0]  br_arid, br_arlen;
    wire [31:0] br_araddr;
    wire [2:0]  br_arsize;
    wire        br_rvalid, br_rready;
    wire [3:0]  br_rid;
    wire [31:0] br_rdata;
    wire [1:0]  br_rresp;
    wire        br_rlast;
    wire        br_awvalid, br_awready;
    wire [3:0]  br_awid, br_awlen;
    wire [31:0] br_awaddr;
    wire [2:0]  br_awsize;
    wire        br_wvalid, br_wready;
    wire [3:0]  br_wid;
    wire [31:0] br_wdata;
    wire [3:0]  br_wstrb;
    wire        br_wlast;
    wire        br_bvalid, br_bready;
    wire [3:0]  br_bid;
    wire [1:0]  br_bresp;

    // CDC bridge fast-side AXI3 signals (soc_clk domain)
    wire        bd_arvalid, bd_arready;
    wire [3:0]  bd_arid, bd_arlen;
    wire [31:0] bd_araddr;
    wire [2:0]  bd_arsize;
    wire        bd_rvalid, bd_rready;
    wire [3:0]  bd_rid;
    wire [31:0] bd_rdata;
    wire [1:0]  bd_rresp;
    wire        bd_rlast;
    wire        bd_awvalid, bd_awready;
    wire [3:0]  bd_awid, bd_awlen;
    wire [31:0] bd_awaddr;
    wire [2:0]  bd_awsize;
    wire        bd_wvalid, bd_wready;
    wire [3:0]  bd_wid;
    wire [31:0] bd_wdata;
    wire [3:0]  bd_wstrb;
    wire        bd_wlast;
    wire        bd_bvalid, bd_bready;
    wire [3:0]  bd_bid;
    wire [1:0]  bd_bresp;

    wire        boot_ce;
    wire [10:0] boot_addr;
    wire [31:0] boot_rdata;

    wire        uart_req, uart_we;
    wire [2:0]  uart_addr;
    wire [31:0] uart_wdata;
    wire [3:0]  uart_wstrb;
    wire [31:0] uart_rdata;
    wire        uart_irq;
    wire        uart_tx_start_valid;
    wire [7:0]  uart_tx_start_data;

    wire        sd_req, sd_we;
    wire [2:0]  sd_addr;
    wire [31:0] sd_wdata;
    wire [3:0]  sd_wstrb;
    wire [31:0] sd_rdata;
    wire        sd_cs_n;

    wire        soc_req, soc_we;
    wire [11:0] soc_addr;
    wire [31:0] soc_wdata;
    wire [3:0]  soc_wstrb;
    wire [31:0] soc_rdata;

    // ===================== Shared coherent L2 + snoop broadcast =====================
    wire [3:0]  core_active = {core_release[3:1], 1'b1};
    wire [3:0]  l1_snoop_req;
    wire [31:0] l1_snoop_addr;
    wire [3:0]  l1_snoop_ack;
    wire [3:0]  l1_snoop_ll_clr;
    wire [3:0]  l1_ll_reserved;
    wire [7:0]  m_awlock;

    // L2 master port toward the existing target interconnect (master 0)
    wire        l_arvalid, l_arready;
    wire [3:0]  l_arid, l_arlen;
    wire [31:0] l_araddr;
    wire [2:0]  l_arsize;
    wire        l_rvalid, l_rready;
    wire [3:0]  l_rid;
    wire [31:0] l_rdata;
    wire [1:0]  l_rresp;
    wire        l_rlast;
    wire        l_awvalid, l_awready;
    wire [3:0]  l_awid, l_awlen;
    wire [31:0] l_awaddr;
    wire [2:0]  l_awsize;
    wire        l_wvalid, l_wready;
    wire [3:0]  l_wid;
    wire [31:0] l_wdata;
    wire [3:0]  l_wstrb;
    wire        l_wlast;
    wire        l_bvalid, l_bready;
    wire [3:0]  l_bid;
    wire [1:0]  l_bresp;

    // Interconnect slave-side outputs for master 0
    wire [3:0]   ic_arready, ic_awready, ic_wready;
    wire [15:0]  ic_rid, ic_bid;
    wire [127:0] ic_rdata;
    wire [7:0]   ic_rresp, ic_bresp;
    wire [3:0]   ic_rlast, ic_rvalid, ic_bvalid;

    assign l_arready = ic_arready[0];
    assign l_rid     = ic_rid[3:0];
    assign l_rdata   = ic_rdata[31:0];
    assign l_rresp   = ic_rresp[1:0];
    assign l_rlast   = ic_rlast[0];
    assign l_rvalid  = ic_rvalid[0];
    assign l_awready = ic_awready[0];
    assign l_wready  = ic_wready[0];
    assign l_bid     = ic_bid[3:0];
    assign l_bresp   = ic_bresp[1:0];
    assign l_bvalid  = ic_bvalid[0];

    soc_l2_cache u_l2 (
        .clk         (core_clk),
        .rst         (core_rst),
        .core_active (core_active),
        .m_arid      (m_arid),
        .m_araddr    (m_araddr),
        .m_arlen     (m_arlen),
        .m_arsize    (m_arsize),
        .m_arvalid   (m_arvalid),
        .m_arready   (m_arready),
        .m_rid       (m_rid),
        .m_rdata     (m_rdata),
        .m_rresp     (m_rresp),
        .m_rlast     (m_rlast),
        .m_rvalid    (m_rvalid),
        .m_rready    (m_rready),
        .m_awid      (m_awid),
        .m_awaddr    (m_awaddr),
        .m_awlen     (m_awlen),
        .m_awsize    (m_awsize),
        .m_awlock    (m_awlock),
        .m_awvalid   (m_awvalid),
        .m_awready   (m_awready),
        .m_wid       (m_wid),
        .m_wdata     (m_wdata),
        .m_wstrb     (m_wstrb),
        .m_wlast     (m_wlast),
        .m_wvalid    (m_wvalid),
        .m_wready    (m_wready),
        .m_bid       (m_bid),
        .m_bresp     (m_bresp),
        .m_bvalid    (m_bvalid),
        .m_bready    (m_bready),
        .p_arvalid   (l_arvalid),
        .p_arready   (l_arready),
        .p_arid      (l_arid),
        .p_araddr    (l_araddr),
        .p_arlen     (l_arlen),
        .p_arsize    (l_arsize),
        .p_rvalid    (l_rvalid),
        .p_rid       (l_rid),
        .p_rdata     (l_rdata),
        .p_rresp     (l_rresp),
        .p_rlast     (l_rlast),
        .p_rready    (l_rready),
        .p_awvalid   (l_awvalid),
        .p_awready   (l_awready),
        .p_awid      (l_awid),
        .p_awaddr    (l_awaddr),
        .p_awlen     (l_awlen),
        .p_awsize    (l_awsize),
        .p_wvalid    (l_wvalid),
        .p_wready    (l_wready),
        .p_wid       (l_wid),
        .p_wdata     (l_wdata),
        .p_wstrb     (l_wstrb),
        .p_wlast     (l_wlast),
        .p_bvalid    (l_bvalid),
        .p_bready    (l_bready),
        .p_bid       (l_bid),
        .p_bresp     (l_bresp),
        .snoop_req   (l1_snoop_req),
        .snoop_addr  (l1_snoop_addr),
        .snoop_ll_clr(l1_snoop_ll_clr),
        .snoop_ack   (l1_snoop_ack),
        .core_ll_reserved (l1_ll_reserved)
    );

    soc_interconnect u_ic(
        .clk        (core_clk),
        .rst        (core_rst),
        .m_arid     ({12'd0, l_arid}),
        .m_araddr   ({96'd0, l_araddr}),
        .m_arlen    ({12'd0, l_arlen}),
        .m_arsize   ({9'd0, l_arsize}),
        .m_arvalid  ({3'b000, l_arvalid}),
        .m_arready  (ic_arready),
        .m_rid      (ic_rid),
        .m_rdata    (ic_rdata),
        .m_rresp    (ic_rresp),
        .m_rlast    (ic_rlast),
        .m_rvalid   (ic_rvalid),
        .m_rready   ({3'b000, l_rready}),
        .m_awid     ({12'd0, l_awid}),
        .m_awaddr   ({96'd0, l_awaddr}),
        .m_awlen    ({12'd0, l_awlen}),
        .m_awsize   ({9'd0, l_awsize}),
        .m_awvalid  ({3'b000, l_awvalid}),
        .m_awready  (ic_awready),
        .m_wid      ({12'd0, l_wid}),
        .m_wdata    ({96'd0, l_wdata}),
        .m_wstrb    ({12'd0, l_wstrb}),
        .m_wlast    ({3'b000, l_wlast}),
        .m_wvalid   ({3'b000, l_wvalid}),
        .m_wready   (ic_wready),
        .m_bid      (ic_bid),
        .m_bresp    (ic_bresp),
        .m_bvalid   (ic_bvalid),
        .m_bready   ({3'b000, l_bready}),
        .br_arvalid (br_arvalid),
        .br_arready (br_arready),
        .br_arid    (br_arid),
        .br_araddr  (br_araddr),
        .br_arlen   (br_arlen),
        .br_arsize  (br_arsize),
        .br_rvalid  (br_rvalid),
        .br_rready  (br_rready),
        .br_rid     (br_rid),
        .br_rdata   (br_rdata),
        .br_rresp   (br_rresp),
        .br_rlast   (br_rlast),
        .br_awvalid (br_awvalid),
        .br_awready (br_awready),
        .br_awid    (br_awid),
        .br_awaddr  (br_awaddr),
        .br_awlen   (br_awlen),
        .br_awsize  (br_awsize),
        .br_wvalid  (br_wvalid),
        .br_wready  (br_wready),
        .br_wid     (br_wid),
        .br_wdata   (br_wdata),
        .br_wstrb   (br_wstrb),
        .br_wlast   (br_wlast),
        .br_bvalid  (br_bvalid),
        .br_bready  (br_bready),
        .br_bid     (br_bid),
        .br_bresp   (br_bresp),
        .boot_ce    (boot_ce),
        .boot_addr  (boot_addr),
        .boot_rdata (boot_rdata),
        .uart_req   (uart_req),
        .uart_we    (uart_we),
        .uart_addr  (uart_addr),
        .uart_wdata (uart_wdata),
        .uart_wstrb (uart_wstrb),
        .uart_rdata (uart_rdata),
        .sd_req     (sd_req),
        .sd_we      (sd_we),
        .sd_addr    (sd_addr),
        .sd_wdata   (sd_wdata),
        .sd_wstrb   (sd_wstrb),
        .sd_rdata   (sd_rdata),
        .soc_req    (soc_req),
        .soc_we     (soc_we),
        .soc_addr   (soc_addr),
        .soc_wdata  (soc_wdata),
        .soc_wstrb  (soc_wstrb),
        .soc_rdata  (soc_rdata)
    );

    bootrom u_bootrom(
        .clk  (core_clk),
        .ce   (boot_ce),
        .addr (boot_addr),
        .rdata(boot_rdata)
    );

    uart_16550_bus #(
        .CLK_FREQ  (24_000_000),
        .BAUD_RATE (115200)
    ) u_uart (
        .clk           (core_clk),
        .rst           (core_rst),
        .bus_req       (uart_req),
        .bus_we        (uart_we),
        .bus_addr      (uart_addr),
        .bus_wdata     (uart_wdata),
        .bus_wstrb     (uart_wstrb),
        .bus_rdata     (uart_rdata),
        .tx_o          (uart_tx),
        .rx_i          (uart_rx),
        .irq_o         (uart_irq),
        .tx_start_valid(uart_tx_start_valid),
        .tx_start_data (uart_tx_start_data)
    );

    // ===================== microSD SPI master =====================
    sd_spi_master u_sd_spi(
        .clk      (core_clk),
        .rst      (core_rst),
        .bus_req  (sd_req),
        .bus_we   (sd_we),
        .bus_addr (sd_addr),
        .bus_wdata(sd_wdata),
        .bus_wstrb(sd_wstrb),
        .bus_rdata(sd_rdata),
        .sd_clk   (sd_clk),
        .sd_mosi  (sd_cmd),
        .sd_miso  (sd_dat0),
        .sd_cs_n  (sd_cs_n)
    );
    assign sd_dat3 = sd_cs_n;
    assign sd_dat1 = 1'b1;
    assign sd_dat2 = 1'b1;

    // ===================== AXI CDC (24MHz core <-> 50MHz DDR) =====================
    axi_cdc_bridge u_cdc(
        .clk_s    (core_clk),
        .rst_s    (core_rst),
        .s_arid   (br_arid),
        .s_araddr (br_araddr),
        .s_arlen  (br_arlen),
        .s_arsize (br_arsize),
        .s_arvalid(br_arvalid),
        .s_arready(br_arready),
        .s_rid    (br_rid),
        .s_rdata  (br_rdata),
        .s_rresp  (br_rresp),
        .s_rlast  (br_rlast),
        .s_rvalid (br_rvalid),
        .s_rready (br_rready),
        .s_awid   (br_awid),
        .s_awaddr (br_awaddr),
        .s_awlen  (br_awlen),
        .s_awsize (br_awsize),
        .s_awvalid(br_awvalid),
        .s_awready(br_awready),
        .s_wid    (br_wid),
        .s_wdata  (br_wdata),
        .s_wstrb  (br_wstrb),
        .s_wlast  (br_wlast),
        .s_wvalid (br_wvalid),
        .s_wready (br_wready),
        .s_bid    (br_bid),
        .s_bresp  (br_bresp),
        .s_bvalid (br_bvalid),
        .s_bready (br_bready),

        .clk_f    (soc_clk),
        .rst_f    (soc_rst),
        .m_arid   (bd_arid),
        .m_araddr (bd_araddr),
        .m_arlen  (bd_arlen),
        .m_arsize (bd_arsize),
        .m_arvalid(bd_arvalid),
        .m_arready(bd_arready),
        .m_rid    (bd_rid),
        .m_rdata  (bd_rdata),
        .m_rresp  (bd_rresp),
        .m_rlast  (bd_rlast),
        .m_rvalid (bd_rvalid),
        .m_rready (bd_rready),
        .m_awid   (bd_awid),
        .m_awaddr (bd_awaddr),
        .m_awlen  (bd_awlen),
        .m_awsize (bd_awsize),
        .m_awvalid(bd_awvalid),
        .m_awready(bd_awready),
        .m_wid    (bd_wid),
        .m_wdata  (bd_wdata),
        .m_wstrb  (bd_wstrb),
        .m_wlast  (bd_wlast),
        .m_wvalid (bd_wvalid),
        .m_wready (bd_wready),
        .m_bid    (bd_bid),
        .m_bresp  (bd_bresp),
        .m_bvalid (bd_bvalid),
        .m_bready (bd_bready)
    );

    // ===================== DDR3 AXI bridge =====================
    axi_ddr3_bridge u_bridge(
        .clk              (soc_clk),
        .rst              (soc_rst),
        .s_arid           (bd_arid),
        .s_araddr         (bd_araddr),
        .s_arlen          (bd_arlen),
        .s_arsize         (bd_arsize),
        .s_arvalid        (bd_arvalid),
        .s_arready        (bd_arready),
        .s_rid            (bd_rid),
        .s_rdata          (bd_rdata),
        .s_rresp          (bd_rresp),
        .s_rlast          (bd_rlast),
        .s_rvalid         (bd_rvalid),
        .s_rready         (bd_rready),
        .s_awid           (bd_awid),
        .s_awaddr         (bd_awaddr),
        .s_awlen          (bd_awlen),
        .s_awsize         (bd_awsize),
        .s_awvalid        (bd_awvalid),
        .s_awready        (bd_awready),
        .s_wid            (bd_wid),
        .s_wdata          (bd_wdata),
        .s_wstrb          (bd_wstrb),
        .s_wlast          (bd_wlast),
        .s_wvalid         (bd_wvalid),
        .s_wready         (bd_wready),
        .s_bid            (bd_bid),
        .s_bresp          (bd_bresp),
        .s_bvalid         (bd_bvalid),
        .s_bready         (bd_bready),
        .ddr_cmd          (ddr_cmd),
        .ddr_cmd_en       (ddr_cmd_en),
        .ddr_addr         (ddr_addr_w),
        .ddr_cmd_ready    (ddr_cmd_ready),
        .ddr_wr_data      (ddr_wr_data),
        .ddr_wr_data_en   (ddr_wr_data_en),
        .ddr_wr_data_end  (ddr_wr_data_end),
        .ddr_wr_data_mask (ddr_wr_data_mask),
        .ddr_wr_data_rdy  (ddr_wr_data_rdy),
        .ddr_rd_data      (ddr_rd_data),
        .ddr_rd_data_valid(ddr_rd_data_valid)
    );

    // ===================== 4 x OpenLA132 cores =====================
    // Downscaled 1KB direct-mapped L1 I/D caches keep BSRAM usage within
    // GW5AT-138B limits while sharing DDR3 through the 4-master interconnect.
    wire [31:0] zero32 = 32'd0;

    genvar gi;
    generate
        for (gi = 0; gi < 4; gi = gi + 1) begin : gen_core
            wire [31:0] boot_pc_i;
            wire [7:0]  ext_int_i;
            wire        resetn_i;

            if (gi == 0) begin : gen_pc0
                assign boot_pc_i = 32'h1C00_0000;
                assign ext_int_i = {7'd0, uart_irq};
            end else if (gi == 1) begin : gen_pc1
                assign boot_pc_i = core_boot_pc1;
                assign ext_int_i = 8'd0;
            end else if (gi == 2) begin : gen_pc2
                assign boot_pc_i = core_boot_pc2;
                assign ext_int_i = 8'd0;
            end else begin : gen_pc3
                assign boot_pc_i = core_boot_pc3;
                assign ext_int_i = 8'd0;
            end

            // Core 0 is always out of reset; cores 1..3 are gated by CORE_RELEASE.
            assign resetn_i = ~(core_rst | ~core_release[gi]);

            openla132_ip_top #(
                .HAS_ICC       (1),
                .ICC_SET_ASSOC (1),
                .ICC_WAYSIZE   (1024),
                .ICC_ECC_BITS  (1),
                .HAS_DCC       (1),
                .DCC_SET_ASSOC (1),
                .DCC_WAYSIZE   (1024),
                .DCC_ECC_BITS  (1)
            ) u_cpu (
                .clk          (core_clk),
                .hard_resetn  (resetn_i),
                .sleeping     (core_sleeping[gi]),
                .ext_int      (ext_int_i),
                .ipi_pending  (ipi_pending[gi]),
                .ipi_clear    (ipi_clear[gi]),
                .snoop_req    (l1_snoop_req[gi]),
                .snoop_addr   (l1_snoop_addr),
                .snoop_ack    (l1_snoop_ack[gi]),
                .snoop_ll_clr (l1_snoop_ll_clr[gi]),
                .ll_reserved  (l1_ll_reserved[gi]),
                .cpunum       (gi),
                .boot_pc      (boot_pc_i),
                .arid         (m_arid[gi*4 +: 4]),
                .araddr       (m_araddr[gi*32 +: 32]),
                .arlen        (m_arlen[gi*4 +: 4]),
                .arsize       (m_arsize[gi*3 +: 3]),
                .arburst      (),
                .arlock       (),
                .arcache      (),
                .arprot       (),
                .arvalid      (m_arvalid[gi]),
                .arready      (m_arready[gi]),
                .rid          (m_rid[gi*4 +: 4]),
                .rdata        (m_rdata[gi*32 +: 32]),
                .rresp        (m_rresp[gi*2 +: 2]),
                .rlast        (m_rlast[gi]),
                .rvalid       (m_rvalid[gi]),
                .rready       (m_rready[gi]),
                .awid         (m_awid[gi*4 +: 4]),
                .awaddr       (m_awaddr[gi*32 +: 32]),
                .awlen        (m_awlen[gi*4 +: 4]),
                .awsize       (m_awsize[gi*3 +: 3]),
                .awlock       (m_awlock[gi*2 +: 2]),
                .awburst      (),
                .awcache      (),
                .awprot       (),
                .awvalid      (m_awvalid[gi]),
                .awready      (m_awready[gi]),
                .wid          (m_wid[gi*4 +: 4]),
                .wdata        (m_wdata[gi*32 +: 32]),
                .wstrb        (m_wstrb[gi*4 +: 4]),
                .wlast        (m_wlast[gi]),
                .wvalid       (m_wvalid[gi]),
                .wready       (m_wready[gi]),
                .bid          (m_bid[gi*4 +: 4]),
                .bresp        (m_bresp[gi*2 +: 2]),
                .bvalid       (m_bvalid[gi]),
                .bready       (m_bready[gi]),
                // SRAM ports unused (AXI only)
                .inst_sram_en    (),
                .inst_sram_strb  (),
                .inst_sram_wr    (),
                .inst_sram_fetch (),
                .inst_sram_addr  (),
                .inst_sram_wdata (),
                .inst_sram_rdata (zero32),
                .data_sram_en    (),
                .data_sram_strb  (),
                .data_sram_wr    (),
                .data_sram_fetch (),
                .data_sram_addr  (),
                .data_sram_wdata (),
                .data_sram_rdata (zero32),
                .inst_sram_ack   (1'b0),
                .inst_sram_rrdy  (1'b0),
                .inst_sram_resp  (1'b0),
                .data_sram_ack   (1'b0),
                .data_sram_rrdy  (1'b0),
                .data_sram_resp  (1'b0),
                // bus config all disabled
                .ibus0_valid(1'b0), .ibus0_base(32'd0), .ibus0_mask(32'd0),
                .ibus1_valid(1'b0), .ibus1_base(32'd0), .ibus1_mask(32'd0),
                .ibus2_valid(1'b0), .ibus2_base(32'd0), .ibus2_mask(32'd0),
                .ibus3_valid(1'b0), .ibus3_base(32'd0), .ibus3_mask(32'd0),
                .dbus0_valid(1'b0), .dbus0_base(32'd0), .dbus0_mask(32'd0),
                .dbus1_valid(1'b0), .dbus1_base(32'd0), .dbus1_mask(32'd0),
                .dbus2_valid(1'b0), .dbus2_base(32'd0), .dbus2_mask(32'd0),
                .dbus3_valid(1'b0), .dbus3_base(32'd0), .dbus3_mask(32'd0),
                .cjtag_sel   (1'b0),
                .cjtag_trstn (~soc_rst),
                .cjtag_clk   (soc_clk),
                .cjtag_tckc  (1'b0),
                .cjtag_tmsc_i(1'b0),
                .cjtag_tmsc_o(),
                .cjtag_tmsc_oe(),
                .jtag_trstn  (~soc_rst),
                .jtag_tck    (1'b0),
                .jtag_tms    (1'b0),
                .jtag_tdi    (1'b0),
                .jtag_tdo    (),
                .test_mode   (1'b0)
            );
        end
    endgenerate

    // ===================== SOC_CTRL / IPIC =====================
    soc_ctrl u_soc_ctrl (
        .clk           (core_clk),
        .rst           (core_rst),
        .bus_req       (soc_req),
        .bus_we        (soc_we),
        .bus_addr      (soc_addr),
        .bus_wdata     (soc_wdata),
        .bus_wstrb     (soc_wstrb),
        .bus_rdata     (soc_rdata),
        .core_sleeping (core_sleeping),
        .core_release  (core_release),
        .core_boot_pc1 (core_boot_pc1),
        .core_boot_pc2 (core_boot_pc2),
        .core_boot_pc3 (core_boot_pc3),
        .ipi_pending   (ipi_pending),
        .ipi_clear     (ipi_clear)
    );

    // ===================== HDMI terminal =====================
    wire hdmi_pwr_en, link_en;
    reg [24:0] pwr_cnt;
    always @(posedge clk50M) begin
        if (!pll_lock)
            pwr_cnt <= 25'd0;
        else if (!pwr_cnt[24])
            pwr_cnt <= pwr_cnt + 1'b1;
    end
    assign hdmi_pwr_en = pwr_cnt[24];

    reg [19:0] link_cnt;
    always @(posedge clk50M) begin
        if (!hdmi_pwr_en)
            link_cnt <= 20'd0;
        else if (!link_cnt[19])
            link_cnt <= link_cnt + 1'b1;
    end
    assign link_en = link_cnt[19];

    reg [15:0] rst_sr;
    always @(posedge clk50M)
        rst_sr <= {rst_sr[14:0], 1'b1};
    wire hdmi_rst_n = rst_sr[15] & pll_lock & link_en;

    assign hdmi1_oe = hdmi_pwr_en;
    assign hdmi2_oe = hdmi_pwr_en;

    wire [23:0] vid_rgb;
    wire vid_hs, vid_vs, vid_de;

    hdmi_text_terminal u_term(
        .clk_sys   (core_clk),
        .rst_sys   (core_rst),
        .char_valid(uart_tx_start_valid),
        .char_data (uart_tx_start_data),
        .pclk      (clk25),
        .rst_pclk  (hdmi_rst_n),
        .rgb       (vid_rgb),
        .hs        (vid_hs),
        .vs        (vid_vs),
        .de        (vid_de)
    );

    dvi_encoder u_dvi1(
        .pixelclk   (clk25),
        .pixelclk5x (clk125),
        .rst_n      (hdmi_rst_n),
        .blue_din   (vid_rgb[7:0]),
        .green_din  (vid_rgb[15:8]),
        .red_din    (vid_rgb[23:16]),
        .hsync      (vid_hs),
        .vsync      (vid_vs),
        .de         (vid_de),
        .tmds_clk_p (hdmi1_clk_p),
        .tmds_clk_n (hdmi1_clk_n),
        .tmds_data_p(hdmi1_dat_p),
        .tmds_data_n(hdmi1_dat_n)
    );

    dvi_encoder u_dvi2(
        .pixelclk   (clk25),
        .pixelclk5x (clk125),
        .rst_n      (hdmi_rst_n),
        .blue_din   (vid_rgb[7:0]),
        .green_din  (vid_rgb[15:8]),
        .red_din    (vid_rgb[23:16]),
        .hsync      (vid_hs),
        .vsync      (vid_vs),
        .de         (vid_de),
        .tmds_clk_p (hdmi2_clk_p),
        .tmds_clk_n (hdmi2_clk_n),
        .tmds_data_p(hdmi2_dat_p),
        .tmds_data_n(hdmi2_dat_n)
    );

    // ===================== LEDs =====================
    reg [24:0] hb_cnt;
    always @(posedge soc_clk)
        if (soc_rst)
            hb_cnt <= 25'd0;
        else
            hb_cnt <= hb_cnt + 25'd1;
    assign led = {ddr_calib_done, hb_cnt[24]};
endmodule
