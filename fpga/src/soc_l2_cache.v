// Shared coherent L2 cache controller for the 4-core OpenLA132 ACG720 SoC.
//
// Geometry (defaults):
//   16 KB, 4-way set associative, 32-byte lines, 128 sets.
//   Read-allocate / write-through in the shared L2 (L1 is also write-through
//   with non-allocating stores, so no dirty cache line ever exists in L1 or L2).
//
// Coherence protocol:
//   * Every RAM write from any core broadcasts a hardware snoop invalidate
//     (32-byte line address) to all active L1 I/D caches and waits for their
//     acknowledgements before invalidating the matching L2 line and issuing
//     the write to DDR3.  The B response is returned only after all snoops
//     and the DDR3 write complete.
//   * Reads from the four cores are serialized by a read FSM which checks the
//     shared L2, fills whole 32-byte lines from DDR3 on a miss, and returns the
//     requested AXI burst to the requesting core.
//   * The read and write channels are independent.  This is important for
//     forward progress: while a write is waiting for snoop acknowledgements,
//     another core's read request can still be served (which lets that core's
//     L1 become idle and acknowledge the snoop).  Once all snoops are
//     complete, the write channel asserts wr_commit, waits for the in-flight
//     read to finish, invalidates the L2 line, and performs the DDR3 write.
module soc_l2_cache(
    input  wire        clk,
    input  wire        rst,
    input  wire [3:0]  core_active,   // bit0 always 1; bits1..3 = core released

    // ---------------- 4 core AXI3 slave ports (flattened) ----------------
    input  wire [15:0]  m_arid,
    input  wire [127:0] m_araddr,
    input  wire [15:0]  m_arlen,
    input  wire [11:0]  m_arsize,
    input  wire [3:0]   m_arvalid,
    output reg  [3:0]   m_arready,
    output reg  [15:0]  m_rid,
    output reg  [127:0] m_rdata,
    output reg  [7:0]   m_rresp,
    output reg  [3:0]   m_rlast,
    output reg  [3:0]   m_rvalid,
    input  wire [3:0]   m_rready,

    input  wire [15:0]  m_awid,
    input  wire [127:0] m_awaddr,
    input  wire [15:0]  m_awlen,
    input  wire [11:0]  m_awsize,
    input  wire [7:0]   m_awlock,
    input  wire [3:0]   m_awvalid,
    output reg  [3:0]   m_awready,
    input  wire [15:0]  m_wid,
    input  wire [127:0] m_wdata,
    input  wire [15:0]  m_wstrb,
    input  wire [3:0]   m_wlast,
    input  wire [3:0]   m_wvalid,
    output reg  [3:0]   m_wready,
    output reg  [15:0]  m_bid,
    output reg  [7:0]   m_bresp,
    output reg  [3:0]   m_bvalid,
    input  wire [3:0]   m_bready,

    // ---------------- single master AXI3 port to interconnect ----------------
    output reg         p_arvalid,
    input  wire        p_arready,
    output reg  [3:0]  p_arid,
    output reg  [31:0] p_araddr,
    output reg  [3:0]  p_arlen,
    output reg  [2:0]  p_arsize,
    input  wire        p_rvalid,
    input  wire [3:0]  p_rid,
    input  wire [31:0] p_rdata,
    input  wire [1:0]  p_rresp,
    input  wire        p_rlast,
    output reg         p_rready,

    output reg         p_awvalid,
    input  wire        p_awready,
    output reg  [3:0]  p_awid,
    output reg  [31:0] p_awaddr,
    output reg  [3:0]  p_awlen,
    output reg  [2:0]  p_awsize,
    output reg         p_wvalid,
    input  wire        p_wready,
    output reg  [3:0]  p_wid,
    output reg  [31:0] p_wdata,
    output reg  [3:0]  p_wstrb,
    output reg         p_wlast,
    input  wire        p_bvalid,
    output reg         p_bready,
    input  wire [3:0]  p_bid,
    input  wire [1:0]  p_bresp,

    // ---------------- snoop broadcast to 4 L1 I/D caches ----------------
    output wire [3:0]  snoop_req,
    output wire [31:0] snoop_addr,
    output wire [3:0]  snoop_ll_clr,
    input  wire [3:0]  snoop_ack,
    // LL/SC reservation state exported by each core
    input  wire [3:0]  core_ll_reserved
);
    localparam CACHE_SETS = 128;   // 16KB / 32B / 4-way
    localparam WAYS       = 4;

    localparam RD_IDLE       = 4'd0;
    localparam RD_LOOKUP     = 4'd1;
    localparam RD_MISS_AR    = 4'd2;
    localparam RD_MISS_R     = 4'd3;
    localparam RD_FILL_WR    = 4'd4;
    localparam RD_FILL_TAG   = 4'd5;
    localparam RD_CACHE_RD   = 4'd6;
    localparam RD_CACHE_SEND = 4'd7;
    localparam RD_DOWN_AR    = 4'd8;
    localparam RD_DOWN_R     = 4'd9;

    localparam WR_IDLE    = 4'd0;
    localparam WR_SNOOP   = 4'd1;
    localparam WR_WAIT_RD = 4'd2;
    localparam WR_INV     = 4'd3;
    localparam WR_DOWN_AW = 4'd4;
    localparam WR_DOWN_W  = 4'd5;
    localparam WR_DOWN_B  = 4'd6;
    localparam WR_CORE_B  = 4'd7;

    // ---------------- storage ----------------
    reg [19:0] tag_mem    [0:511];
    reg [3:0]  valid_mem  [0:127];
    reg [1:0]  repl_ptr   [0:127];
    reg [31:0] data_mem   [0:4095];
    reg [31:0] data_rdata;

    // ---------------- read channel state ----------------
    reg [3:0]  rd_state;
    reg [1:0]  rd_rr;
    reg [1:0]  rd_sel;
    reg [3:0]  rd_id_r;
    reg [31:0] rd_addr_r;
    reg [3:0]  rd_len_r;
    reg [2:0]  rd_size_r;
    reg [6:0]  rd_set_r;
    reg [1:0]  rd_way_r;
    reg [3:0]  rd_beat_r;
    reg [2:0]  rd_word_r;
    reg [2:0]  miss_beat_r;
    reg [2:0]  fbeat_r;
    reg [31:0] fill_buf [0:7];

    reg        rd_pick_v;
    reg [1:0]  rd_pick;

    // ---------------- write channel state ----------------
    reg [3:0]  wr_state;
    reg [1:0]  wr_rr;
    reg [1:0]  wr_sel;
    reg [31:0] wr_addr_r;
    reg [3:0]  wr_id_r;
    reg [3:0]  wr_len_r;
    reg [2:0]  wr_size_r;
    reg [31:0] wr_data_r;
    reg [3:0]  wr_strb_r;
    reg [3:0]  snoop_pending;
    reg        wr_commit;
    // Set when an exclusive store (SC) arrives with its LL reservation
    // already broken.  The memory write is suppressed, but the originating
    // core's L1 may have stored the SC value into its own write-through
    // line; self-snoop that core to invalidate it before returning B.
    reg        wr_exc_fail;

    // Per-core write capture buffers.  Only one core owns the write channel
    // at a time: wr_lock_v/wr_lock_core are held from the first AW/W handshake
    // until that write's B response is accepted.  This serializes all writes
    // in arrival order, so an exclusive (SC) write is snooped against every
    // older pending write before it can be accepted by L2.
    reg [3:0]  w_aw_v;
    reg [31:0] w_awaddr [0:3];
    reg [3:0]  w_awid   [0:3];
    reg [3:0]  w_awlen  [0:3];
    reg [2:0]  w_awsize [0:3];
    reg [3:0]  w_awlock_b [0:3];
    reg [3:0]  w_w_v;
    reg [31:0] w_wdata  [0:3];
    reg [3:0]  w_wstrb  [0:3];
    reg        wr_exc_r;
    wire [3:0] wr_pending = w_aw_v & w_w_v;
    reg        wr_lock_v;
    reg [1:0]  wr_lock_core;
    reg [1:0]  wr_lock_rr;
    wire [3:0] wr_req_vec = m_awvalid | m_wvalid;
    wire       wr_done = (wr_state == WR_CORE_B) && m_bready[wr_sel];

    wire       wr_pick_v = wr_lock_v && w_aw_v[wr_lock_core] && w_w_v[wr_lock_core];
    wire [1:0] wr_pick   = wr_lock_core;

    // ---------------- data/tag RAM control wires ----------------
    reg        data_we;
    reg [11:0] data_waddr;
    reg [31:0] data_wdata;
    reg        data_re;
    reg [11:0] data_raddr;
    reg        fill_tag_we;
    reg [6:0]  fill_set;
    reg [1:0]  fill_way;
    reg [19:0] fill_tag;
    reg        inv_we;
    reg [6:0]  inv_set;
    reg [19:0] inv_tag;

    // ---------------- tag lookup combinational logic ----------------
    reg [19:0] t0, t1, t2, t3;
    reg [3:0]  vset;
    always @(*) begin
        t0   = tag_mem[{rd_set_r, 2'd0}];
        t1   = tag_mem[{rd_set_r, 2'd1}];
        t2   = tag_mem[{rd_set_r, 2'd2}];
        t3   = tag_mem[{rd_set_r, 2'd3}];
        vset = valid_mem[rd_set_r];
    end
    wire hit0 = vset[0] && (t0 == rd_addr_r[31:12]);
    wire hit1 = vset[1] && (t1 == rd_addr_r[31:12]);
    wire hit2 = vset[2] && (t2 == rd_addr_r[31:12]);
    wire hit3 = vset[3] && (t3 == rd_addr_r[31:12]);
    wire rd_hit_any = hit0 | hit1 | hit2 | hit3;
    wire [1:0] rd_hit_way = hit0 ? 2'd0 : hit1 ? 2'd1 : hit2 ? 2'd2 : 2'd3;
    wire [1:0] rd_victim  = !vset[0] ? 2'd0 :
                            !vset[1] ? 2'd1 :
                            !vset[2] ? 2'd2 :
                            !vset[3] ? 2'd3 : repl_ptr[rd_set_r];

    // ---------------- read/write arbitration among 4 masters ----------------
    always @(*) begin
        rd_pick_v = 1'b0;
        rd_pick   = 2'd0;
        case (rd_rr)
            2'd0: begin
                if (m_arvalid[0]) begin rd_pick_v=1; rd_pick=0; end
                else if (m_arvalid[1]) begin rd_pick_v=1; rd_pick=1; end
                else if (m_arvalid[2]) begin rd_pick_v=1; rd_pick=2; end
                else if (m_arvalid[3]) begin rd_pick_v=1; rd_pick=3; end
            end
            2'd1: begin
                if (m_arvalid[1]) begin rd_pick_v=1; rd_pick=1; end
                else if (m_arvalid[2]) begin rd_pick_v=1; rd_pick=2; end
                else if (m_arvalid[3]) begin rd_pick_v=1; rd_pick=3; end
                else if (m_arvalid[0]) begin rd_pick_v=1; rd_pick=0; end
            end
            2'd2: begin
                if (m_arvalid[2]) begin rd_pick_v=1; rd_pick=2; end
                else if (m_arvalid[3]) begin rd_pick_v=1; rd_pick=3; end
                else if (m_arvalid[0]) begin rd_pick_v=1; rd_pick=0; end
                else if (m_arvalid[1]) begin rd_pick_v=1; rd_pick=1; end
            end
            default: begin
                if (m_arvalid[3]) begin rd_pick_v=1; rd_pick=3; end
                else if (m_arvalid[0]) begin rd_pick_v=1; rd_pick=0; end
                else if (m_arvalid[1]) begin rd_pick_v=1; rd_pick=1; end
                else if (m_arvalid[2]) begin rd_pick_v=1; rd_pick=2; end
            end
        endcase
    end

    // Pick the next write-channel owner from the cores currently presenting
    // AW or W, starting at wr_lock_rr for fairness.
    reg        wr_grant_v;
    reg [1:0]  wr_grant_core;
    always @(*) begin
        wr_grant_v    = 1'b0;
        wr_grant_core = 2'd0;
        case (wr_lock_rr)
            2'd0: begin
                if (wr_req_vec[0]) begin wr_grant_v=1; wr_grant_core=0; end
                else if (wr_req_vec[1]) begin wr_grant_v=1; wr_grant_core=1; end
                else if (wr_req_vec[2]) begin wr_grant_v=1; wr_grant_core=2; end
                else if (wr_req_vec[3]) begin wr_grant_v=1; wr_grant_core=3; end
            end
            2'd1: begin
                if (wr_req_vec[1]) begin wr_grant_v=1; wr_grant_core=1; end
                else if (wr_req_vec[2]) begin wr_grant_v=1; wr_grant_core=2; end
                else if (wr_req_vec[3]) begin wr_grant_v=1; wr_grant_core=3; end
                else if (wr_req_vec[0]) begin wr_grant_v=1; wr_grant_core=0; end
            end
            2'd2: begin
                if (wr_req_vec[2]) begin wr_grant_v=1; wr_grant_core=2; end
                else if (wr_req_vec[3]) begin wr_grant_v=1; wr_grant_core=3; end
                else if (wr_req_vec[0]) begin wr_grant_v=1; wr_grant_core=0; end
                else if (wr_req_vec[1]) begin wr_grant_v=1; wr_grant_core=1; end
            end
            default: begin
                if (wr_req_vec[3]) begin wr_grant_v=1; wr_grant_core=3; end
                else if (wr_req_vec[0]) begin wr_grant_v=1; wr_grant_core=0; end
                else if (wr_req_vec[1]) begin wr_grant_v=1; wr_grant_core=1; end
                else if (wr_req_vec[2]) begin wr_grant_v=1; wr_grant_core=2; end
            end
        endcase
    end

    always @(posedge clk) begin
        if (rst) begin
            wr_lock_v    <= 1'b0;
            wr_lock_core <= 2'd0;
            wr_lock_rr   <= 2'd0;
        end else if (wr_done) begin
            wr_lock_v  <= 1'b0;
            wr_lock_rr <= wr_lock_core + 2'd1;
        end else if (!wr_lock_v && (wr_state == WR_IDLE) && !wr_commit &&
                     wr_grant_v) begin
            wr_lock_v    <= 1'b1;
            wr_lock_core <= wr_grant_core;
        end
    end

    // ---------------- snoop broadcast ----------------
    // Assert snoop_req only while in WR_SNOOP, until every active core has
    // acknowledged.  Each L1 keeps snoop_busy asserted after acking until its
    // queued invalidation has been injected, and the L2 blocks new reads until
    // the write commits, so a core cannot refill a stale line during the
    // snoop-complete -> write-commit window even though snoop_req is released
    // early (which lets L1 hits continue while the DDR write is in flight).
    wire snoop_active = (wr_state == WR_SNOOP);
    genvar gs;
    generate
        for (gs = 0; gs < 4; gs = gs + 1) begin : gen_snoop_req
            localparam [1:0] GSEL = gs;
            // Normal stores skip the originating core: its write-through L1
            // already reflects (or does not allocate) the line.  Exclusive
            // stores (SC) also snoop the originating core so its local line
            // is invalidated: on success this avoids retaining a line that
            // may be written by another core right after commit, and on a
            // failed reservation it removes the value L1 tentatively stored
            // before L2 suppressed the write.  A failed SC snoops only its
            // originating core (no other cache saw a memory update).
            assign snoop_req[gs] = snoop_active && core_active[gs] &&
                                    (wr_exc_fail ? (wr_sel == GSEL)
                                                 : ((wr_sel != GSEL) || wr_exc_r));
            // For a successful exclusive write (SC), keep the originating
            // core's LL reservation alive until its B response retires SC;
            // all other cores lose their reservation on the snoop.
            assign snoop_ll_clr[gs] = snoop_req[gs] &&
                                      !(wr_exc_r && (wr_sel == GSEL));
        end
    endgenerate
    assign snoop_addr = {wr_addr_r[31:5], 5'd0};

    // No read may bypass a pending/active write or an older own-core write.
    // Once a write channel owner is locked (or a write is active), reads wait
    // until its B response retires.  This keeps store-to-load ordering and
    // prevents an LL from reading a value from before a store that is already
    // ahead of its SC in the serialized write stream.  A pending write may
    // lock the write channel while an already-started read drains; wr_start
    // waits for RD_IDLE before the write begins its snoop phase.
    wire       wr_active = wr_commit || (wr_state != WR_IDLE) ||
                           wr_lock_v || (|w_aw_v) || (|w_w_v);
    wire       rd_own_wr = rd_pick_v && (m_awvalid[rd_pick] ||
                           m_wvalid[rd_pick] || w_aw_v[rd_pick] ||
                           w_w_v[rd_pick] ||
                           (wr_lock_v && (wr_lock_core == rd_pick)));
    wire       wr_start  = (wr_state == WR_IDLE) && wr_pick_v &&
                           !wr_commit && (rd_state == RD_IDLE);
    wire       rd_start  = (rd_state == RD_IDLE) && rd_pick_v &&
                           !wr_active && !rd_own_wr;

    // ---------------- read channel combinational outputs ----------------
    always @(*) begin
        m_arready    = 4'b0;
        m_rvalid     = 4'b0;
        m_rid        = 16'd0;
        m_rdata      = 128'd0;
        m_rresp      = 8'd0;
        m_rlast      = 4'b0;
        p_arvalid    = 1'b0;
        p_arid       = 4'd0;
        p_araddr     = 32'd0;
        p_arlen      = 4'd0;
        p_arsize     = 3'd0;
        p_rready     = 1'b0;
        data_we      = 1'b0;
        data_waddr   = 12'd0;
        data_wdata   = 32'd0;
        data_re      = 1'b0;
        data_raddr   = 12'd0;
        fill_tag_we  = 1'b0;
        fill_set     = 7'd0;
        fill_way     = 2'd0;
        fill_tag     = 20'd0;
        inv_we       = 1'b0;
        inv_set      = 7'd0;
        inv_tag      = 20'd0;

        case (rd_state)
            RD_IDLE: begin
                if (rd_start)
                    m_arready[rd_pick] = 1'b1;
            end
            RD_MISS_AR: begin
                p_arvalid = 1'b1;
                p_arid    = rd_id_r;
                p_araddr  = {rd_addr_r[31:5], 5'd0};
                p_arlen   = 4'd7;
                p_arsize  = 3'b010;
            end
            RD_MISS_R: begin
                p_rready = 1'b1;
            end
            RD_FILL_WR: begin
                data_we    = 1'b1;
                data_waddr = {rd_set_r, rd_way_r, fbeat_r};
                data_wdata = fill_buf[fbeat_r];
            end
            RD_FILL_TAG: begin
                fill_tag_we = 1'b1;
                fill_set    = rd_set_r;
                fill_way    = rd_way_r;
                fill_tag    = rd_addr_r[31:12];
            end
            RD_CACHE_RD: begin
                data_re    = 1'b1;
                data_raddr = {rd_set_r, rd_way_r, rd_word_r};
            end
            RD_CACHE_SEND: begin
                m_rvalid[rd_sel] = 1'b1;
                m_rid[rd_sel*4 +: 4] = rd_id_r;
                m_rdata[rd_sel*32 +: 32] = data_rdata;
                m_rresp[rd_sel*2 +: 2] = 2'b00;
                m_rlast[rd_sel] = (rd_beat_r == rd_len_r);
            end
            RD_DOWN_AR: begin
                p_arvalid = 1'b1;
                p_arid    = rd_id_r;
                p_araddr  = rd_addr_r;
                p_arlen   = rd_len_r;
                p_arsize  = rd_size_r;
            end
            RD_DOWN_R: begin
                m_rvalid[rd_sel] = p_rvalid;
                m_rid[rd_sel*4 +: 4] = p_rid;
                m_rdata[rd_sel*32 +: 32] = p_rdata;
                m_rresp[rd_sel*2 +: 2] = p_rresp;
                m_rlast[rd_sel] = p_rlast;
                p_rready = m_rready[rd_sel];
            end
            default: ;
        endcase

        if (wr_state == WR_INV) begin
            inv_we  = 1'b1;
            inv_set = wr_addr_r[11:5];
            inv_tag = wr_addr_r[31:12];
        end
    end

    // ---------------- write channel combinational outputs ----------------
    integer wi;
    always @(*) begin
        m_awready = 4'b0;
        m_wready  = 4'b0;
        m_bvalid  = 4'b0;
        m_bid     = 16'd0;
        m_bresp   = 8'd0;
        p_awvalid = 1'b0;
        p_awid    = 4'd0;
        p_awaddr  = 32'd0;
        p_awlen   = 4'd0;
        p_awsize  = 3'd0;
        p_wvalid  = 1'b0;
        p_wid     = 4'd0;
        p_wdata   = 32'd0;
        p_wstrb   = 4'd0;
        p_wlast   = 1'b0;
        p_bready  = 1'b0;

        for (wi = 0; wi < 4; wi = wi + 1) begin
            m_awready[wi] = !rst && (wr_state == WR_IDLE) && !wr_commit &&
                            wr_lock_v && (wr_lock_core == wi) && !w_aw_v[wi];
            m_wready[wi]  = !rst && (wr_state == WR_IDLE) && !wr_commit &&
                            wr_lock_v && (wr_lock_core == wi) && !w_w_v[wi];
        end

        case (wr_state)
            WR_DOWN_AW: begin
                p_awvalid = 1'b1;
                p_awid    = wr_id_r;
                p_awaddr  = wr_addr_r;
                p_awlen   = wr_len_r;
                p_awsize  = wr_size_r;
            end
            WR_DOWN_W: begin
                p_wvalid = 1'b1;
                p_wid    = wr_id_r;
                p_wdata  = wr_data_r;
                p_wstrb  = wr_strb_r;
                p_wlast  = 1'b1;
            end
            WR_DOWN_B: begin
                p_bready = 1'b1;
            end
            WR_CORE_B: begin
                m_bvalid[wr_sel] = 1'b1;
                m_bid[wr_sel*4 +: 4] = wr_id_r;
                // AXI exclusive write: EXOKAY on success (the core's SC
                // retires as successful), OKAY on a failed reservation.
                m_bresp[wr_sel*2 +: 2] = wr_exc_r ?
                    (wr_exc_fail ? 2'b00 : 2'b01) : 2'b00;
            end
            default: ;
        endcase
    end

    // ---------------- RAM inference ----------------
    always @(posedge clk) begin
        if (data_we)
            data_mem[data_waddr] <= data_wdata;
        else if (data_re)
            data_rdata <= data_mem[data_raddr];
    end

    integer vi, vj;
    always @(posedge clk) begin
        if (rst) begin
            for (vi = 0; vi < 128; vi = vi + 1) begin
                valid_mem[vi] <= 4'b0;
                repl_ptr[vi]  <= 2'b0;
            end
        end else begin
            if (fill_tag_we) begin
                tag_mem[{fill_set, fill_way}] <= fill_tag;
                valid_mem[fill_set][fill_way] <= 1'b1;
                repl_ptr[fill_set] <= repl_ptr[fill_set] + 2'd1;
            end
            if (inv_we) begin
                for (vj = 0; vj < 4; vj = vj + 1) begin
                    if (valid_mem[inv_set][vj] &&
                        (tag_mem[inv_set*4 + vj] == inv_tag))
                        valid_mem[inv_set][vj] <= 1'b0;
                end
            end
        end
    end

    // ---------------- write capture buffers ----------------
    integer ci;
    always @(posedge clk) begin
        if (rst) begin
            w_aw_v <= 4'b0;
            w_w_v  <= 4'b0;
            for (ci = 0; ci < 4; ci = ci + 1)
                w_awlock_b[ci] <= 1'b0;
        end else begin
            for (ci = 0; ci < 4; ci = ci + 1) begin
                if (m_awvalid[ci] && m_awready[ci]) begin
                    w_aw_v[ci]    <= 1'b1;
                    w_awaddr[ci]  <= m_awaddr[ci*32 +: 32];
                    w_awid[ci]    <= m_awid[ci*4 +: 4];
                    w_awlen[ci]   <= m_awlen[ci*4 +: 4];
                    w_awsize[ci]  <= m_awsize[ci*3 +: 3];
                    w_awlock_b[ci] <= m_awlock[ci*2];
                end
                if (m_wvalid[ci] && m_wready[ci]) begin
                    w_w_v[ci]    <= 1'b1;
                    w_wdata[ci]  <= m_wdata[ci*32 +: 32];
                    w_wstrb[ci]  <= m_wstrb[ci*4 +: 4];
                end
            end
            if (wr_start) begin
                // Do not drop a new AXI AW/W handshake that is captured on
                // the same cycle the previous transaction is launched.
                if (!(m_awvalid[wr_pick] && m_awready[wr_pick]))
                    w_aw_v[wr_pick] <= 1'b0;
                if (!(m_wvalid[wr_pick] && m_wready[wr_pick]))
                    w_w_v[wr_pick] <= 1'b0;
            end
        end
    end

    // ---------------- read channel FSM ----------------
    always @(posedge clk) begin
        if (rst) begin
            rd_state    <= RD_IDLE;
            rd_rr       <= 2'd0;
            rd_sel      <= 2'd0;
            rd_id_r     <= 4'd0;
            rd_addr_r   <= 32'd0;
            rd_len_r    <= 4'd0;
            rd_size_r   <= 3'd0;
            rd_set_r    <= 7'd0;
            rd_way_r    <= 2'd0;
            rd_beat_r   <= 4'd0;
            rd_word_r   <= 3'd0;
            miss_beat_r <= 3'd0;
            fbeat_r     <= 3'd0;
        end else begin
            case (rd_state)
                RD_IDLE: begin
                    if (rd_start) begin
                        rd_sel    <= rd_pick;
                        rd_id_r   <= m_arid[rd_pick*4 +: 4];
                        rd_addr_r <= m_araddr[rd_pick*32 +: 32];
                        rd_len_r  <= m_arlen[rd_pick*4 +: 4];
                        rd_size_r <= m_arsize[rd_pick*3 +: 3];
                        rd_set_r  <= m_araddr[rd_pick*32 + 5 +: 7];
                        rd_rr     <= rd_pick + 2'd1;
                        if (m_araddr[rd_pick*32 + 28 +: 4] == 4'h0)
                            rd_state <= RD_LOOKUP;
                        else
                            rd_state <= RD_DOWN_AR;
                    end
                end
                RD_LOOKUP: begin
                    rd_way_r  <= rd_hit_any ? rd_hit_way : rd_victim;
                    rd_beat_r <= 4'd0;
                    rd_word_r <= rd_addr_r[4:2];
                    if (rd_hit_any)
                        rd_state <= RD_CACHE_RD;
                    else
                        rd_state <= RD_MISS_AR;
                end
                RD_MISS_AR: begin
                    if (p_arready) begin
                        miss_beat_r <= 3'd0;
                        rd_state    <= RD_MISS_R;
                    end
                end
                RD_MISS_R: begin
                    if (p_rvalid) begin
                        fill_buf[miss_beat_r] <= p_rdata;
                        if (miss_beat_r == 3'd7 || p_rlast) begin
                            miss_beat_r <= 3'd0;
                            fbeat_r     <= 3'd0;
                            rd_state    <= RD_FILL_WR;
                        end else begin
                            miss_beat_r <= miss_beat_r + 3'd1;
                        end
                    end
                end
                RD_FILL_WR: begin
                    if (fbeat_r == 3'd7)
                        rd_state <= RD_FILL_TAG;
                    else
                        fbeat_r <= fbeat_r + 3'd1;
                end
                RD_FILL_TAG: begin
                    rd_beat_r <= 4'd0;
                    rd_word_r <= rd_addr_r[4:2];
                    rd_state  <= RD_CACHE_RD;
                end
                RD_CACHE_RD: begin
                    rd_state <= RD_CACHE_SEND;
                end
                RD_CACHE_SEND: begin
                    if (m_rready[rd_sel]) begin
                        if (rd_beat_r == rd_len_r) begin
                            rd_state <= RD_IDLE;
                        end else begin
                            rd_beat_r <= rd_beat_r + 4'd1;
                            rd_word_r <= rd_word_r + 3'd1;
                            rd_state  <= RD_CACHE_RD;
                        end
                    end
                end
                RD_DOWN_AR: begin
                    if (p_arready)
                        rd_state <= RD_DOWN_R;
                end
                RD_DOWN_R: begin
                    if (p_rvalid && p_rready && p_rlast)
                        rd_state <= RD_IDLE;
                end
                default: rd_state <= RD_IDLE;
            endcase
        end
    end

    // ---------------- write channel FSM ----------------
    always @(posedge clk) begin
        if (rst) begin
            wr_state      <= WR_IDLE;
            wr_rr         <= 2'd0;
            wr_sel        <= 2'd0;
            wr_addr_r     <= 32'd0;
            wr_id_r       <= 4'd0;
            wr_len_r      <= 4'd0;
            wr_size_r     <= 3'd0;
            wr_data_r     <= 32'd0;
            wr_strb_r     <= 4'd0;
            wr_exc_r      <= 1'b0;
            wr_exc_fail   <= 1'b0;
            snoop_pending <= 4'd0;
            wr_commit     <= 1'b0;
        end else begin
            case (wr_state)
                WR_IDLE: begin
                    if (wr_start) begin
                        wr_sel    <= wr_pick;
                        wr_addr_r <= w_awaddr[wr_pick];
                        wr_id_r   <= w_awid[wr_pick];
                        wr_len_r  <= w_awlen[wr_pick];
                        wr_size_r <= w_awsize[wr_pick];
                        wr_data_r <= w_wdata[wr_pick];
                        wr_strb_r <= w_wstrb[wr_pick];
                        wr_exc_r  <= w_awlock_b[wr_pick];
                        wr_rr     <= wr_pick + 2'd1;
                        wr_exc_fail <= w_awlock_b[wr_pick] && !core_ll_reserved[wr_pick];
                        if (w_awlock_b[wr_pick] && !core_ll_reserved[wr_pick]) begin
                            // Exclusive store from an SC whose LL reservation
                            // was broken: suppress the memory write, but
                            // self-snoop the originating core so its L1 drops
                            // the line that the store hit tentatively updated.
                            wr_commit <= 1'b0;
                            snoop_pending <= (4'b0001 << wr_pick);
                            wr_state  <= WR_SNOOP;
                        end else if (w_awaddr[wr_pick][31:28] == 4'h0) begin
                            snoop_pending <= w_awlock_b[wr_pick] ? core_active
                                          : (core_active & ~(4'b0001 << wr_pick));
                            wr_state <= WR_SNOOP;
                        end else begin
                            wr_commit <= 1'b1;
                            wr_state  <= WR_WAIT_RD;
                        end
                    end
                end
                WR_SNOOP: begin
                    snoop_pending <= snoop_pending & ~snoop_ack;
                    if ((snoop_pending & ~snoop_ack) == 4'b0) begin
                        if (wr_exc_fail) begin
                            wr_commit <= 1'b0;
                            wr_state  <= WR_CORE_B;
                        end else begin
                            wr_commit <= 1'b1;
                            wr_state  <= WR_WAIT_RD;
                        end
                    end
                end
                WR_WAIT_RD: begin
                    if (rd_state == RD_IDLE) begin
                        if (wr_addr_r[31:28] == 4'h0)
                            wr_state <= WR_INV;
                        else
                            wr_state <= WR_DOWN_AW;
                    end
                end
                WR_INV: begin
                    wr_state <= WR_DOWN_AW;
                end
                WR_DOWN_AW: begin
                    if (p_awready)
                        wr_state <= WR_DOWN_W;
                end
                WR_DOWN_W: begin
                    if (p_wready)
                        wr_state <= WR_DOWN_B;
                end
                WR_DOWN_B: begin
                    if (p_bvalid)
                        wr_state <= WR_CORE_B;
                end
                WR_CORE_B: begin
                    if (m_bready[wr_sel]) begin
                        wr_commit   <= 1'b0;
                        wr_exc_fail <= 1'b0;
                        wr_state    <= WR_IDLE;
                    end
                end
                default: wr_state <= WR_IDLE;
            endcase
        end
    end
endmodule
