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
 *   ACG720 / GW5AT adapter: implement each byte lane with a Gowin
 *   SP BSRAM (BIT_WIDTH=8).  A single wide BSRAM cannot mask bytes
 *   on a per-byte-write cycle, so one SP per byte lane preserves the
 *   original byte-write semantics exactly.
 *
 ***************************************************************/

module openla132_spram_bytemask #(
    parameter Words = 1024,
    parameter Bits  = 64
) (
    output wire [         Bits-1: 0]  Q,
    input  wire                       CLK,
    input  wire                       CEN,
    input  wire                       LS,
    input  wire                       WEN,
    input  wire [   (Bits+7)/8-1: 0]  M,
    input  wire [$clog2(Words)-1: 0]  A,
    input  wire [         Bits-1: 0]  D
);

localparam BYTE_NUM = (Bits + 7) / 8;

`ifdef SIMULATION
//============================================================//
//                  Byte-Masked Behavioral Model
//============================================================//

genvar byte_idx;
generate
for(byte_idx = 0; byte_idx < BYTE_NUM; byte_idx = byte_idx + 1) begin : gen_byte
    localparam BYTE_BITS = ((byte_idx + 1) * 8 <= Bits)
                         ? 8 : Bits - byte_idx * 8;

    reg [BYTE_BITS-1: 0] mem [0:Words-1];
    reg [BYTE_BITS-1: 0] rdata_r;

    always @ ( posedge CLK )
    begin
        if(!CEN && !LS) begin
            if(!WEN) begin
                if(!M[byte_idx]) begin
                    mem[A] <= D[8*byte_idx +: BYTE_BITS];
                end
            end
            else begin
                rdata_r <= mem[A];
            end
        end
    end

    assign Q[8*byte_idx +: BYTE_BITS]  =  rdata_r;
end
endgenerate
`else
//============================================================//
//          Gowin Byte-Lane BSRAM Mapping (SP, 8-bit)
//============================================================//
// For BIT_WIDTH=8, SP uses address pins AD[13:3]; the logical
// address is zero-extended to the 11-bit word address field.

wire [10:0] sp_word_addr = A;

genvar byte_idx;
generate
for(byte_idx = 0; byte_idx < BYTE_NUM; byte_idx = byte_idx + 1) begin : gen_byte
    localparam BYTE_BITS = ((byte_idx + 1) * 8 <= Bits)
                         ? 8 : Bits - byte_idx * 8;

    wire [13:0] sp_ad   = {sp_word_addr, 3'b000};
    wire        sp_ce   = !CEN && !LS && (WEN || !M[byte_idx]);
    wire        sp_wre  = !WEN;
    wire [7:0]  sp_di;
    wire [7:0]  sp_do;

    assign sp_di = D[8*byte_idx +: BYTE_BITS];
    assign Q[8*byte_idx +: BYTE_BITS] = sp_do[BYTE_BITS-1:0];

    SP #(
        .READ_MODE  (1'b0      ),
        .WRITE_MODE (2'b00     ),
        .BIT_WIDTH  (8         ),
        .BLK_SEL    (3'b000    ),
        .RESET_MODE ("SYNC"    )
    ) x_sp (
        .DO     (sp_do    ),
        .CLK    (CLK      ),
        .CE     (sp_ce    ),
        .OCE    (1'b0     ),
        .RESET  (1'b0     ),
        .WRE    (sp_wre   ),
        .AD     (sp_ad    ),
        .DI     (sp_di    ),
        .BLKSEL (3'b000   )
    );
end
endgenerate
`endif

endmodule  // openla132_spram_bytemask
