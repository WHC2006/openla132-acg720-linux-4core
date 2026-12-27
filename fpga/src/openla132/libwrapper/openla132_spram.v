// ------------------------------------------------------------------------------------//
//  Copyright (c) 2026 Loongson Technology Corporation Limited.
//
//  OpenLACores is licensed under Mulan PSL v2.
// 
//  You can use this software according to the terms and conditions of the Mulan PSL v2.
//
//  You may obtain a copy of Mulan PSL v2 at:
//           http://license.coscl.org.cn/MulanPSL2
// 
//  THIS SOFTWARE IS PROVIDED ON AN "AS IS" BASIS, WITHOUT WARRANTIES OF ANY
//  KIND, EITHER EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO
//  NON-INFRINGEMENT, MERCHANTABILITY OR FIT FOR A PARTICULAR PURPOSE.
// 
//  See the Mulan PSL v2 for more details.
// ------------------------------------------------------------------------------------//

/***************************************************************
 * Notes:
 *   ACG720 / GW5AT adapter: map the OpenLA132 single-port SRAM to
 *   Gowin BSRAM (SP primitive) when the array depth is <= 512 words.
 *   Without this explicit mapping Gowin maps a shallow 32-word cache
 *   array (1KB direct-mapped L1) to FFs/LUTs instead of BSRAM.
 *
 ***************************************************************/

module openla132_spram #(
    parameter Words = 1024,
    parameter Bits  = 40
) (
    output wire [         Bits-1: 0]  Q,
    input  wire                       CLK,
    input  wire                       CEN,
    input  wire                       LS,
    input  wire                       WEN,
    input  wire [$clog2(Words)-1: 0]  A,
    input  wire [         Bits-1: 0]  D
);

`ifdef SIMULATION
//============================================================//
//                     Behavioral Model
//============================================================//

reg [Bits-1: 0] mem [Words-1: 0];
reg [Bits-1: 0] rdata_r;

always @ ( posedge CLK )
begin
    if(!CEN && !LS) begin
        if(!WEN) begin
            mem[A] <= D;
        end
        else begin
            rdata_r <= mem[A];
        end
    end
end

assign Q  =  rdata_r;
`else
//============================================================//
//            Gowin Single-Port BSRAM Mapping (SP)
//============================================================//
// SP supports up to 512 words for a 32-bit wide configuration.  The
// physical address pins used for BIT_WIDTH=32 are AD[13:5], so the
// logical address is zero-extended to 9 bits and placed in AD[13:5].

localparam NCHUNKS = (Bits + 31) / 32;
wire [8:0]  sp_word_addr = A;
wire [13:0] sp_ad        = {sp_word_addr, 5'b00000};
wire        sp_ce        = !CEN && !LS;
wire        sp_wre       = !WEN;
wire [32*NCHUNKS-1:0] q_all;
wire [32*NCHUNKS-1:0] d_all;

assign d_all = D;
assign Q     = q_all[Bits-1:0];

genvar c;
generate
for (c = 0; c < NCHUNKS; c = c + 1) begin : gen_sp32
    SP #(
        .READ_MODE  (1'b0      ),
        .WRITE_MODE (2'b00     ),
        .BIT_WIDTH  (32        ),
        .BLK_SEL    (3'b000    ),
        .RESET_MODE ("SYNC"    )
    ) x_sp (
        .DO     (q_all[c*32 +: 32] ),
        .CLK    (CLK               ),
        .CE     (sp_ce             ),
        .OCE    (1'b0              ),
        .RESET  (1'b0              ),
        .WRE    (sp_wre            ),
        .AD     (sp_ad             ),
        .DI     (d_all[c*32 +: 32] ),
        .BLKSEL (3'b000            )
    );
end
endgenerate
`endif

endmodule  // openla132_spram
