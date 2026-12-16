// SPDX-License-Identifier: Apache-2.0
// Host SPI Control & Program Loading Slave (Mode 0: CPOL=0, CPHA=0, MSB-first).
// Synchronizes SCLK, MOSI, CS_N into the system `clk` domain cleanly.
//
// Commands (first byte after CS_N falling edge):
//   0x01: Burst Write IMEM    [0x01][core:8][addr:8][w3][w2][w1][w0]...
//   0x02: Burst Read  IMEM    [0x02][core:8][addr:8][dummy][r3][r2][r1][r0]...
//   0x03: Burst Write Bus     [0x03][addr_hi:8][addr_lo:8][w3][w2][w1][w0]...
//   0x04: Burst Read  Bus     [0x04][addr_hi:8][addr_lo:8][dummy][r3][r2][r1][r0]...
//         A burst reads consecutive shared SRAM words (0x000..0x1FF). At 0x200 and above, where a
//         read can pop a FIFO, each SPI frame does exactly one bus read: further bytes repeat the
//         last word.
//   0x05: Write Core CSR      [0x05][core:8][csr:8][w3][w2][w1][w0]
//   0x06: Read  Core CSR      [0x06][core:8][csr:8][dummy][r3][r2][r1][r0]
//   0x07: Quick Global Status [0x07][dummy][s3][s2][s1][s0]
//   0x08: Atomic Run/Reset    [0x08][run_mask:8]

`default_nettype none

`include "chronos4_defs.vh"

module host_spi (
    input  wire        clk,
    input  wire        rst_n,

    // Physical SPI Pins
    input  wire        spi_sclk,
    input  wire        spi_mosi,
    input  wire        spi_cs_n,
    output wire        spi_miso,

    // IMEM Master Port (only active when target core's run_en == 0)
    output reg         imem_wr_pulse,
    output reg         imem_rd_pulse,
    output reg  [1:0]  imem_core_sel,
    output reg  [7:0]  imem_addr,
    output reg  [31:0] imem_wdata,
    input  wire [31:0] imem_rdata,

    // Core CSR Master Port
    output reg         csr_wr_pulse,
    output reg  [1:0]  csr_core_sel,
    output reg  [3:0]  csr_addr,
    output reg  [31:0] csr_wdata,
    input  wire [31:0] csr_rdata,

    // Shared Bus Master Port
    output reg         bus_req,
    output reg         bus_we,
    output reg  [9:0]  bus_addr,
    output reg  [31:0] bus_wdata,
    output wire [3:0]  bus_wmask,
    input  wire        bus_gnt,
    input  wire        bus_rvalid,
    input  wire [31:0] bus_rdata,

    // Quick Status & Atomic Run Control
    input  wire [31:0] global_status,
    output reg         run_wr_pulse,
    output reg  [7:0]  run_wr_val
);

    assign bus_wmask = 4'b1111;

    // 2-FF Synchronizers on SPI inputs
    reg [2:0] sclk_sync;
    reg [1:0] mosi_sync;
    reg [1:0] cs_sync;

    always @(posedge clk) begin
        if (!rst_n) begin
            sclk_sync <= 3'b000;
            mosi_sync <= 2'b00;
            cs_sync   <= 2'b11;
        end else begin
            sclk_sync <= {sclk_sync[1:0], spi_sclk};
            mosi_sync <= {mosi_sync[0],   spi_mosi};
            cs_sync   <= {cs_sync[0],     spi_cs_n};
        end
    end

    wire cs_active = !cs_sync[1];
    wire sclk_rise = (sclk_sync[2:1] == 2'b01);
    wire sclk_fall = (sclk_sync[2:1] == 2'b10);
    wire mosi_bit  = mosi_sync[1];

    // SPI Byte-level Shift State
    reg [2:0]  bit_cnt;
    reg [6:0]  rx_shift;
    reg [7:0]  tx_shift;
    assign spi_miso = tx_shift[7];

    // Command FSM
    localparam ST_CMD      = 3'd0;
    localparam ST_ARG0     = 3'd1;
    localparam ST_ARG1     = 3'd2;
    localparam ST_WR_DATA  = 3'd3;
    localparam ST_RD_DUMMY = 3'd4;
    localparam ST_RD_DATA  = 3'd5;

    reg [2:0]  state;
    reg [7:0]  cmd;
    reg [1:0]  arg0_lo;
    reg [1:0]  byte_idx;
    reg [23:0] word_buf;
    reg [31:0] rd_word;
    reg        imem_rd_d1;

    wire [7:0] rx_byte = {rx_shift, mosi_bit};

    // Burst reads prefetch the next word, which is only allowed while it is still shared SRAM
    wire [9:0] bus_addr_next = bus_addr + 10'd1;
    wire       bus_prefetch  = !bus_addr[9] && !bus_addr_next[9];

    always @(posedge clk) begin
        if (!rst_n) begin
            bit_cnt       <= 3'd0;
            rx_shift      <= 7'd0;
            tx_shift      <= 8'd0;
            state         <= ST_CMD;
            cmd           <= 8'd0;
            arg0_lo       <= 2'd0;
            byte_idx      <= 2'd0;
            word_buf      <= 24'd0;
            rd_word       <= 32'd0;
            imem_wr_pulse <= 1'b0;
            imem_rd_pulse <= 1'b0;
            imem_rd_d1    <= 1'b0;
            imem_core_sel <= 2'd0;
            imem_addr     <= 8'd0;
            imem_wdata    <= 32'd0;
            csr_wr_pulse  <= 1'b0;
            csr_core_sel  <= 2'd0;
            csr_addr      <= 4'd0;
            csr_wdata     <= 32'd0;
            bus_req       <= 1'b0;
            bus_we        <= 1'b0;
            bus_addr      <= 10'd0;
            bus_wdata     <= 32'd0;
            run_wr_pulse  <= 1'b0;
            run_wr_val    <= 8'd0;
        end else begin
            // Clear 1-cycle strobes
            imem_wr_pulse <= 1'b0;
            imem_rd_pulse <= 1'b0;
            csr_wr_pulse  <= 1'b0;
            run_wr_pulse  <= 1'b0;

            // Capture IMEM read data 1 cycle after imem_rd_pulse
            imem_rd_d1 <= imem_rd_pulse;
            if (imem_rd_d1) begin
                rd_word <= imem_rdata;
            end

            // Shared bus request handshake
            if (bus_req && bus_gnt) begin
                bus_req <= 1'b0;
            end
            if (bus_rvalid) begin
                rd_word <= bus_rdata;
            end

            if (!cs_active) begin
                // Reset frame state when CS_N is high
                bit_cnt  <= 3'd0;
                state    <= ST_CMD;
                byte_idx <= 2'd0;
                tx_shift <= 8'd0;
            end else begin
                // Shift MISO out on falling SCLK edge (Mode 0)
                if (sclk_fall) begin
                    if (bit_cnt == 3'd0) begin
                        // Load next TX byte for read commands
                        if (state == ST_RD_DATA) begin
                            case (byte_idx)
                                2'd0: tx_shift <= rd_word[31:24];
                                2'd1: tx_shift <= rd_word[23:16];
                                2'd2: tx_shift <= rd_word[15:8];
                                2'd3: tx_shift <= rd_word[7:0];
                            endcase
                        end else begin
                            tx_shift <= 8'd0;
                        end
                    end else begin
                        tx_shift <= {tx_shift[6:0], 1'b0};
                    end
                end

                // Sample MOSI on rising SCLK edge (Mode 0)
                if (sclk_rise) begin
                    if (bit_cnt != 3'd7) begin
                        rx_shift <= {rx_shift[5:0], mosi_bit};
                        bit_cnt  <= bit_cnt + 3'd1;
                    end else begin
                        // Full byte received!
                        bit_cnt <= 3'd0;
                        case (state)
                            ST_CMD: begin
                                cmd      <= rx_byte;
                                byte_idx <= 2'd0;
                                if (rx_byte == `HCMD_STATUS) begin
                                    rd_word <= global_status;
                                    state   <= ST_RD_DUMMY;
                                end else begin
                                    state   <= ST_ARG0;
                                end
                            end

                            ST_ARG0: begin
                                arg0_lo <= rx_byte[1:0];
                                if (cmd == `HCMD_RUN_CTRL) begin
                                    run_wr_pulse <= 1'b1;
                                    run_wr_val   <= rx_byte;
                                    state        <= ST_CMD;
                                end else begin
                                    state <= ST_ARG1;
                                end
                            end

                            ST_ARG1: begin
                                byte_idx <= 2'd0;
                                case (cmd)
                                    `HCMD_IMEM_WR: begin
                                        imem_core_sel <= arg0_lo;
                                        imem_addr     <= rx_byte;
                                        state         <= ST_WR_DATA;
                                    end
                                    `HCMD_IMEM_RD: begin
                                        imem_core_sel <= arg0_lo;
                                        imem_addr     <= rx_byte;
                                        imem_rd_pulse <= 1'b1;
                                        state         <= ST_RD_DUMMY;
                                    end
                                    `HCMD_BUS_WR: begin
                                        bus_addr <= {arg0_lo, rx_byte};
                                        state    <= ST_WR_DATA;
                                    end
                                    `HCMD_BUS_RD: begin
                                        bus_addr <= {arg0_lo, rx_byte};
                                        bus_req  <= 1'b1;
                                        bus_we   <= 1'b0;
                                        state    <= ST_RD_DUMMY;
                                    end
                                    `HCMD_CSR_WR: begin
                                        csr_core_sel <= arg0_lo;
                                        csr_addr     <= rx_byte[3:0];
                                        state        <= ST_WR_DATA;
                                    end
                                    `HCMD_CSR_RD: begin
                                        csr_core_sel <= arg0_lo;
                                        csr_addr     <= rx_byte[3:0];
                                        state        <= ST_RD_DUMMY;
                                    end
                                    default: state <= ST_CMD;
                                endcase
                            end

                            ST_WR_DATA: begin
                                case (byte_idx)
                                    2'd0: begin
                                        word_buf[23:16] <= rx_byte;
                                        byte_idx        <= 2'd1;
                                    end
                                    2'd1: begin
                                        word_buf[15:8]  <= rx_byte;
                                        byte_idx        <= 2'd2;
                                    end
                                    2'd2: begin
                                        word_buf[7:0]   <= rx_byte;
                                        byte_idx        <= 2'd3;
                                    end
                                    2'd3: begin
                                        byte_idx <= 2'd0;
                                        case (cmd)
                                            `HCMD_IMEM_WR: begin
                                                imem_wdata    <= {word_buf, rx_byte};
                                                imem_wr_pulse <= 1'b1;
                                            end
                                            `HCMD_BUS_WR: begin
                                                bus_wdata <= {word_buf, rx_byte};
                                                bus_we    <= 1'b1;
                                                bus_req   <= 1'b1;
                                            end
                                            `HCMD_CSR_WR: begin
                                                csr_wdata    <= {word_buf, rx_byte};
                                                csr_wr_pulse <= 1'b1;
                                            end
                                            default: ;
                                        endcase
                                    end
                                endcase
                            end

                            ST_RD_DUMMY: begin
                                // On completion of dummy byte, latch CSR read if HCMD_CSR_RD
                                if (cmd == `HCMD_CSR_RD) begin
                                    rd_word <= csr_rdata;
                                end
                                byte_idx <= 2'd0;
                                state    <= ST_RD_DATA;
                            end

                            ST_RD_DATA: begin
                                if (byte_idx == 2'd3) begin
                                    byte_idx <= 2'd0;
                                    // Prefetch next word for burst read (never from a FIFO)
                                    if (cmd == `HCMD_IMEM_RD) begin
                                        imem_addr     <= imem_addr + 8'd1;
                                        imem_rd_pulse <= 1'b1;
                                    end else if ((cmd == `HCMD_BUS_RD) && bus_prefetch) begin
                                        bus_addr <= bus_addr_next;
                                        bus_we   <= 1'b0;
                                        bus_req  <= 1'b1;
                                    end
                                end else begin
                                    byte_idx <= byte_idx + 2'd1;
                                end
                            end

                            default: state <= ST_CMD;
                        endcase
                    end
                end

                // Auto-increment address 1 cycle AFTER IMEM or BUS write pulse!
                if (imem_wr_pulse) begin
                    imem_addr <= imem_addr + 8'd1;
                end
                if (bus_req && bus_we && bus_gnt) begin
                    // Do not auto-increment when streaming into a fixed FIFO mailbox (addr >= 0x200)
                    if (!bus_addr[9]) begin
                        bus_addr <= bus_addr_next;
                    end
                end
            end
        end
    end

endmodule
