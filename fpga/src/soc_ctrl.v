// 4-core ACG720 SoC control block: per-core reset/boot PC and inter-processor
// interrupt (IPI) controller.
//
// Register map (physical base 0x1fe0_2000, 12-bit byte offset, 32-bit regs):
//   0x000 CORE_RELEASE    RW  bit1..3 release core 1..3 (core 0 is always released)
//   0x004 CORE_BOOT_PC1   RW  reset vector of core 1
//   0x008 CORE_BOOT_PC2   RW  reset vector of core 2
//   0x00c CORE_BOOT_PC3   RW  reset vector of core 3
//   0x010 CORE_STATUS     RO  [3:0] release, [11:8] sleeping, [19:16] ipi_pending
//   0x020 IPI_SEND[0..3]  WO  write bit0 to set pending IPI on core i
//   0x030 IPI_STATUS[0..3] RO bit0 pending IPI on core i (aliases: 0x024 mask)
//   0x040 IPI_CLEAR[0..3] WO  write bit0 to clear pending IPI on core i
//
// A core can also acknowledge its own IPI through its CSR.ESTAT.IP[12] write,
// which produces ipi_clear[cpu] and clears the pending bit here.
module soc_ctrl(
    input  wire        clk,
    input  wire        rst,

    // simple register bus from interconnect
    input  wire        bus_req,
    input  wire        bus_we,
    input  wire [11:0] bus_addr,
    input  wire [31:0] bus_wdata,
    input  wire [3:0]  bus_wstrb,
    output wire [31:0] bus_rdata,

    // core status / control
    input  wire [3:0]  core_sleeping,
    output wire [3:0]  core_release,
    output wire [31:0] core_boot_pc1,
    output wire [31:0] core_boot_pc2,
    output wire [31:0] core_boot_pc3,

    // IPI interface to cores
    output wire [3:0]  ipi_pending,
    input  wire [3:0]  ipi_clear
);
    reg [3:1] rel_r;
    reg [31:0] boot_pc1_r, boot_pc2_r, boot_pc3_r;
    reg [3:0] ipi_r;

    assign core_release  = {rel_r[3:1], 1'b1};
    assign core_boot_pc1 = boot_pc1_r;
    assign core_boot_pc2 = boot_pc2_r;
    assign core_boot_pc3 = boot_pc3_r;
    assign ipi_pending   = ipi_r;

    wire [9:0] woff = bus_addr[11:2];

    // Byte-lane write helper
    function [31:0] merge_w;
        input [31:0] old;
        input [31:0] nw;
        input [3:0]  strb;
        begin
            merge_w[ 7: 0] = strb[0] ? nw[ 7: 0] : old[ 7: 0];
            merge_w[15: 8] = strb[1] ? nw[15: 8] : old[15: 8];
            merge_w[23:16] = strb[2] ? nw[23:16] : old[23:16];
            merge_w[31:24] = strb[3] ? nw[31:24] : old[31:24];
        end
    endfunction

    // Combinational read mux
    reg [31:0] rdata_r;
    always @(*) begin
        rdata_r = 32'd0;
        case (woff)
            10'h000: rdata_r = {28'd0, core_release};
            10'h001: rdata_r = boot_pc1_r;
            10'h002: rdata_r = boot_pc2_r;
            10'h003: rdata_r = boot_pc3_r;
            10'h004: rdata_r = {12'd0, ipi_r, 4'd0, core_sleeping, 4'd0, core_release};
            10'h008: rdata_r = {31'd0, ipi_r[0]};
            10'h009: rdata_r = {31'd0, ipi_r[1]};
            10'h00a: rdata_r = {31'd0, ipi_r[2]};
            10'h00b: rdata_r = {31'd0, ipi_r[3]};
            10'h00c: rdata_r = {31'd0, ipi_r[0]};
            10'h00d: rdata_r = {31'd0, ipi_r[1]};
            10'h00e: rdata_r = {31'd0, ipi_r[2]};
            10'h00f: rdata_r = {31'd0, ipi_r[3]};
            10'h010: rdata_r = {31'd0, ipi_r[0]};
            10'h011: rdata_r = {31'd0, ipi_r[1]};
            10'h012: rdata_r = {31'd0, ipi_r[2]};
            10'h013: rdata_r = {31'd0, ipi_r[3]};
            default: rdata_r = 32'd0;
        endcase
    end
    assign bus_rdata = rdata_r;

    always @(posedge clk) begin
        if (rst) begin
            rel_r      <= 3'd0;
            boot_pc1_r <= 32'd0;
            boot_pc2_r <= 32'd0;
            boot_pc3_r <= 32'd0;
            ipi_r      <= 4'd0;
        end else begin
            // Acknowledge from core CSR writes clears pending first; a new
            // write to IPI_SEND in the same cycle wins below.
            ipi_r <= ipi_r & ~ipi_clear;

            if (bus_req && bus_we) begin
                case (woff)
                    10'h000: begin
                        if (bus_wstrb[0])
                            rel_r <= bus_wdata[3:1];
                    end
                    10'h001: boot_pc1_r <= merge_w(boot_pc1_r, bus_wdata, bus_wstrb);
                    10'h002: boot_pc2_r <= merge_w(boot_pc2_r, bus_wdata, bus_wstrb);
                    10'h003: boot_pc3_r <= merge_w(boot_pc3_r, bus_wdata, bus_wstrb);
                    10'h008: if (bus_wstrb[0] && bus_wdata[0]) ipi_r[0] <= 1'b1;
                    10'h009: if (bus_wstrb[0] && bus_wdata[0]) ipi_r[1] <= 1'b1;
                    10'h00a: if (bus_wstrb[0] && bus_wdata[0]) ipi_r[2] <= 1'b1;
                    10'h00b: if (bus_wstrb[0] && bus_wdata[0]) ipi_r[3] <= 1'b1;
                    // mask style alias at 0x40: write 1 to clear selected cores
                    10'h010: begin
                        if (bus_wstrb[0] && bus_wdata[0]) ipi_r[0] <= 1'b0;
                    end
                    10'h011: begin
                        if (bus_wstrb[0] && bus_wdata[0]) ipi_r[1] <= 1'b0;
                    end
                    10'h012: begin
                        if (bus_wstrb[0] && bus_wdata[0]) ipi_r[2] <= 1'b0;
                    end
                    10'h013: begin
                        if (bus_wstrb[0] && bus_wdata[0]) ipi_r[3] <= 1'b0;
                    end
                    default: ;
                endcase
            end
        end
    end
endmodule
