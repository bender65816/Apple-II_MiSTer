//============================================================================
//  Shared 2-drive 5.25" WOZ floppy controller -- track streaming & write-back
//
//  Copyright (c) 2026 Alan Steremberg
//
//  This program is free software; you can redistribute it and/or modify it
//  under the terms of the GNU General Public License as published by the Free
//  Software Foundation; either version 3 of the License, or (at your option)
//  any later version.
//
//  This program is distributed in the hope that it will be useful, but WITHOUT
//  ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
//  FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
//  more details.
//
//  You should have received a copy of the GNU General Public License along
//  with this program. If not, see <https://www.gnu.org/licenses/>.
//============================================================================
//
// Single shared WOZ 1.0 / 2.1 header scanner, metadata cache, track loader,
// and dirty-track writeback engine serving both 5.25" Disk II drives on
// continuous CLK_14M. Each drive retains its own 16 KB reset-free synchronous
// M10K track buffer; TMAP, TRKS, and FLUX maps for both drives reside in one
// shared 4 KB synchronous M10K indexed by {drive_id, meta_offset[10:0]}.
//
// Reference: WOZ 1.0 and WOZ 2.1 Disk Image Reference specifications.

module woz_floppy_controller #(
    parameter BRAM_ADDR_WIDTH = 14  // 16 KB (16,384 bytes = 131,072 bits) per drive
) (
    input  wire        clk,
    input  wire        disk_ce,
    input  wire        reset,

    // Per-drive SD Block Device Interfaces (Slot 0 = Drive 0, Slot 1 = Drive 1)
    output wire [31:0] sd_lba0,
    output wire        sd_rd0,
    output wire        sd_wr0,
    input  wire        sd_ack0,
    output wire [7:0]  sd_buff_din0,
    output wire [5:0]  sd_blk_cnt0,

    output wire [31:0] sd_lba1,
    output wire        sd_rd1,
    output wire        sd_wr1,
    input  wire        sd_ack1,
    output wire [7:0]  sd_buff_din1,
    output wire [5:0]  sd_blk_cnt1,

    // Shared HPS SD buffer write bus
    input  wire [8:0]  sd_buff_addr,
    input  wire [4:0]  sd_buff_blk,
    input  wire [7:0]  sd_buff_dout,
    input  wire        sd_buff_wr,

    // Mount status from HPS
    input  wire        img_mounted0,
    input  wire        img_mounted1,
    input  wire        img_readonly,
    input  wire [63:0] img_size,

    // Currently selected drive (prioritizes active drive when both seek)
    input  wire        prefer_drv1,

    // Drive 0 track interface
    input  wire [7:0]  track_id0,
    input  wire        active0,
    output wire        disk_mounted0,
    output wire [31:0] bit_count0,
    input  wire [13:0] bit_addr0,
    output wire [7:0]  bit_data0,
    input  wire [7:0]  bit_data_in0,
    input  wire        bit_we0,
    input  wire [13:0] bit_wr_addr0,
    output reg         track_load_complete0,
    output wire        is_flux_track0,
    output wire [31:0] flux_data_size0,
    output wire        disk_write_protected0,
    output wire [7:0]  optimal_bit_timing0,

    // Drive 1 track interface
    input  wire [7:0]  track_id1,
    input  wire        active1,
    output wire        disk_mounted1,
    output wire [31:0] bit_count1,
    input  wire [13:0] bit_addr1,
    output wire [7:0]  bit_data1,
    input  wire [7:0]  bit_data_in1,
    input  wire        bit_we1,
    input  wire [13:0] bit_wr_addr1,
    output reg         track_load_complete1,
    output wire        is_flux_track1,
    output wire [31:0] flux_data_size1,
    output wire        disk_write_protected1,
    output wire [7:0]  optimal_bit_timing1
);

    localparam [10:0] META_TMAP_BASE    = 11'd0;
    localparam [10:0] META_TRKS_BASE    = 11'd256;
    localparam [10:0] META_FLUX_BASE    = 11'd1536;
    localparam [15:0] SETTLE_525        = 16'd50000;     // ~3.5 ms head settle at 14.318 MHz
    localparam [23:0] DIRTY_FLUSH_DELAY = 24'd7000000;   // ~500 ms post-write flush delay
    localparam [15:0] SCAN_BLOCK_LIMIT  = 16'd16000;     // ~8 MB header/FLUX scan ceiling
    localparam [31:0] SCAN_BIT_COUNT    = 32'd40000;     // Nominal GCR length during header scan
    localparam [7:0]  SCAN_FLUX_BYTE    = 8'h96;         // Transition-rich byte during header scan

    // Controller FSM states
    localparam [2:0] S_IDLE        = 3'd0;
    localparam [2:0] S_DETECT      = 3'd1;
    localparam [2:0] S_SCAN_WOZ    = 3'd2;
    localparam [2:0] S_SEEK_LOOKUP = 3'd3;
    localparam [2:0] S_READ_TRACK  = 3'd4;
    localparam [2:0] S_SAVE_TRACK  = 3'd5;

    // Metadata lookup sub-states
    localparam [2:0] LU_START     = 3'd0;
    localparam [2:0] LU_FLUX_WAIT = 3'd1;
    localparam [2:0] LU_FLUX_CHK  = 3'd2;
    localparam [2:0] LU_TMAP_WAIT = 3'd3;
    localparam [2:0] LU_TMAP_CHK  = 3'd4;
    localparam [2:0] LU_TRK_WAIT  = 3'd5;
    localparam [2:0] LU_TRK_BYTE  = 3'd6;
    localparam [2:0] LU_LAUNCH    = 3'd7;

    reg [2:0]  state;
    reg [2:0]  lu_state;
    reg [2:0]  lu_byte_idx;
    reg        cur_drv;

    // Per-drive persistent media state (survives core DD_RESET while HPS holds image)
    reg        mounted_d     [0:1];
    reg        mounted_d2    [0:1];
    reg        media_present [0:1];
    reg        pending_ro    [0:1];
    reg        latched_ro    [0:1];
    reg        reset_d;

    // Per-drive parsed WOZ & cached track state
    reg        mount_pending [0:1];
    reg        flush_pending [0:1];
    reg        woz_valid     [0:1];
    reg        scan_failed   [0:1];
    reg        is_woz_v1     [0:1];
    reg        wp            [0:1];
    reg        have_flux     [0:1];
    reg [7:0]  opt_timing    [0:1];
    reg [15:0] trks_base_blk [0:1];
    reg [8:0]  trks_byte_off [0:1];
    reg [7:0]  loaded_qtrack [0:1];
    reg [31:0] trk_bits_drv  [0:1];
    reg        trk_flux_drv  [0:1];
    reg [15:0] trk_sblk_drv  [0:1];
    reg [5:0]  trk_bcnt_drv  [0:1];
    reg        track_dirty   [0:1];
    reg [6:0]  last_phys_trk [0:1];
    reg [15:0] settle_cnt    [0:1];
    reg        prev_active   [0:1];

    // Shared transient SD / parser / lookup registers
    reg [15:0] sd_lba_reg;
    reg        sd_rd_reg;
    reg        sd_wr_reg;
    reg        old_ack;
    reg        transfer_active;
    reg        request_issued;
    reg [23:0] dirty_flush_timer;

    reg        have_info;
    reg        have_tmap;
    reg        have_trks;
    reg        cur_have_flux;
    reg [7:0]  info_version;
    reg [15:0] info_flux_block;
    reg [15:0] scan_blocks;
    reg [15:0] scan_skip_target;
    reg        scan_skip_active;
    reg        scan_skip_discard;
    reg [3:0]  hdr_pos;
    reg [2:0]  chunk_hdr_pos;
    reg [31:0] chunk_id;
    reg [31:0] chunk_size_acc;
    reg [31:0] chunk_left;
    reg [31:0] chunk_index;

    reg [7:0]  pending_track_id;
    reg        pending_is_flux;
    reg [15:0] trk_start_block;
    reg [5:0]  trk_block_count;
    reg [15:0] raw_trk_blk_cnt;
    reg [31:0] trk_bit_count;
    reg [15:0] v1_bit_count;
    reg [5:0]  blocks_processed;
    reg [4:0]  rd_last_blk;
    reg        save_is_flush;

    reg [11:0] meta_addr;
    reg        meta_we;
    reg [7:0]  meta_din;
    reg [11:0] meta_read_addr;
    wire [7:0] meta_read_data;
    wire [7:0] meta_unused_qa;

    reg [13:0] track_load_addr;
    reg        track_load_we;
    reg [7:0]  track_load_data;

    integer init_i;
    initial begin
        state                = S_IDLE;
        lu_state             = LU_START;
        lu_byte_idx          = 3'd0;
        cur_drv              = 1'b0;
        reset_d              = 1'b0;
        track_load_complete0 = 1'b0;
        track_load_complete1 = 1'b0;
        for (init_i = 0; init_i < 2; init_i = init_i + 1) begin
            mounted_d[init_i]     = 1'b0;
            mounted_d2[init_i]    = 1'b0;
            media_present[init_i] = 1'b0;
            pending_ro[init_i]    = 1'b0;
            latched_ro[init_i]    = 1'b0;
            mount_pending[init_i] = 1'b0;
            flush_pending[init_i] = 1'b0;
            woz_valid[init_i]     = 1'b0;
            scan_failed[init_i]   = 1'b0;
            is_woz_v1[init_i]     = 1'b0;
            wp[init_i]            = 1'b0;
            have_flux[init_i]     = 1'b0;
            opt_timing[init_i]    = 8'd0;
            trks_base_blk[init_i] = 16'd0;
            trks_byte_off[init_i] = 9'd0;
            loaded_qtrack[init_i] = 8'hFF;
            trk_bits_drv[init_i]  = 32'd0;
            trk_flux_drv[init_i]  = 1'b0;
            trk_sblk_drv[init_i]  = 16'd0;
            trk_bcnt_drv[init_i]  = 6'd0;
            track_dirty[init_i]   = 1'b0;
            last_phys_trk[init_i] = 7'h7F;
            settle_cnt[init_i]    = 16'd0;
            prev_active[init_i]   = 1'b0;
        end
        sd_lba_reg        = 16'd0;
        sd_rd_reg         = 1'b0;
        sd_wr_reg         = 1'b0;
        old_ack           = 1'b0;
        transfer_active   = 1'b0;
        request_issued    = 1'b0;
        dirty_flush_timer = 24'd0;
        have_info         = 1'b0;
        have_tmap         = 1'b0;
        have_trks         = 1'b0;
        cur_have_flux     = 1'b0;
        info_version      = 8'd0;
        info_flux_block   = 16'd0;
        scan_blocks       = 16'd0;
        scan_skip_target  = 16'd0;
        scan_skip_active  = 1'b0;
        scan_skip_discard = 1'b0;
        hdr_pos           = 4'd0;
        chunk_hdr_pos     = 3'd0;
        chunk_id          = 32'd0;
        chunk_size_acc    = 32'd0;
        chunk_left        = 32'd0;
        chunk_index       = 32'd0;
        pending_track_id  = 8'd0;
        pending_is_flux   = 1'b0;
        trk_start_block   = 16'd0;
        trk_block_count   = 6'd0;
        raw_trk_blk_cnt   = 16'd0;
        trk_bit_count     = 32'd0;
        v1_bit_count      = 16'd0;
        blocks_processed  = 6'd0;
        rd_last_blk       = 5'd0;
        save_is_flush     = 1'b0;
        meta_addr         = 12'd0;
        meta_we           = 1'b0;
        meta_din          = 8'd0;
        meta_read_addr    = 12'd0;
        track_load_addr   = 14'd0;
        track_load_we     = 1'b0;
        track_load_data   = 8'd0;
    end

    //=========================================================================
    // Shared 4 KB Metadata M10K ({drive_id, offset[10:0]}: TMAP + TRKS + FLUX)
    //=========================================================================
    woz_bram #(
        .width_a        (8),
        .widthad_a      (12),
        .TRUE_DUAL_PORT (0)
    ) meta_ram (
        .clock_a   (clk),
        .wren_a    (meta_we),
        .address_a (meta_addr),
        .data_a    (meta_din),
        .q_a       (meta_unused_qa),
        .clock_b   (clk),
        .wren_b    (1'b0),
        .address_b (meta_read_addr),
        .data_b    (8'h00),
        .q_b       (meta_read_data)
    );

    //=========================================================================
    // Per-Drive 16 KB Reset-Free Synchronous M10K Track Buffers
    //=========================================================================
    wire        saving_active  = (state == S_SAVE_TRACK);
    wire [15:0] raw_save_off   = {1'b0, blocks_processed, sd_buff_addr};
    wire [15:0] v1_off_cur     = {7'd0, trks_byte_off[cur_drv]};
    wire [15:0] v1_save_sub    = raw_save_off - v1_off_cur;
    wire [15:0] v1_save_mapped = (raw_save_off < v1_off_cur)   ? (16'd6656 + raw_save_off) :
                                 (v1_save_sub < 16'd6656)      ? v1_save_sub : raw_save_off;
    wire [BRAM_ADDR_WIDTH-1:0] save_bram_addr = is_woz_v1[cur_drv]
        ? v1_save_mapped[BRAM_ADDR_WIDTH-1:0]
        : {blocks_processed[BRAM_ADDR_WIDTH-10:0], sd_buff_addr};

    wire [BRAM_ADDR_WIDTH-1:0] bram_addr_a0 = (saving_active && !cur_drv) ? save_bram_addr : track_load_addr;
    wire [BRAM_ADDR_WIDTH-1:0] bram_addr_a1 = (saving_active &&  cur_drv) ? save_bram_addr : track_load_addr;
    wire                       bram_we_a0   = track_load_we && !cur_drv;
    wire                       bram_we_a1   = track_load_we &&  cur_drv;

    wire track_in_map0 = (track_id0 < 8'd160);
    wire track_in_map1 = (track_id1 < 8'd160);
    wire write_blk0    = latched_ro[0] || wp[0] || trk_flux_drv[0];
    wire write_blk1    = latched_ro[1] || wp[1] || trk_flux_drv[1];
    wire mapped_we0    = bit_we0 && track_in_map0 && woz_valid[0] && !write_blk0 && (loaded_qtrack[0] == track_id0);
    wire mapped_we1    = bit_we1 && track_in_map1 && woz_valid[1] && !write_blk1 && (loaded_qtrack[1] == track_id1);

    wire [BRAM_ADDR_WIDTH-1:0] bram_addr_b0 = mapped_we0 ? bit_wr_addr0 : bit_addr0;
    wire [BRAM_ADDR_WIDTH-1:0] bram_addr_b1 = mapped_we1 ? bit_wr_addr1 : bit_addr1;

    wire [7:0] track_ram_dout0;
    wire [7:0] track_ram_dout1;
    wire [7:0] raw_bit_data0;
    wire [7:0] raw_bit_data1;

    woz_bram #(
        .width_a        (8),
        .widthad_a      (BRAM_ADDR_WIDTH),
        .TRUE_DUAL_PORT (1)
    ) track_ram_d0 (
        .clock_a   (clk),
        .wren_a    (bram_we_a0),
        .address_a (bram_addr_a0),
        .data_a    (track_load_data),
        .q_a       (track_ram_dout0),
        .clock_b   (clk),
        .wren_b    (mapped_we0),
        .address_b (bram_addr_b0),
        .data_b    (bit_data_in0),
        .q_b       (raw_bit_data0)
    );

    woz_bram #(
        .width_a        (8),
        .widthad_a      (BRAM_ADDR_WIDTH),
        .TRUE_DUAL_PORT (1)
    ) track_ram_d1 (
        .clock_a   (clk),
        .wren_a    (bram_we_a1),
        .address_a (bram_addr_a1),
        .data_a    (track_load_data),
        .q_a       (track_ram_dout1),
        .clock_b   (clk),
        .wren_b    (mapped_we1),
        .address_b (bram_addr_b1),
        .data_b    (bit_data_in1),
        .q_b       (raw_bit_data1)
    );

    //=========================================================================
    // Output Routing & Scan-Window Fallback
    //=========================================================================
    wire [5:0] rd_blocks_left = trk_block_count - blocks_processed;
    wire [5:0] rd_chunk_m1    = (rd_blocks_left > 6'd32) ? 6'd31 :
                                (rd_blocks_left == 6'd0) ? 6'd0  : (rd_blocks_left - 6'd1);
    wire [5:0] sd_blk_cnt     = (state == S_READ_TRACK) ? rd_chunk_m1 : 6'd0;

    assign sd_lba0      = {16'd0, sd_lba_reg};
    assign sd_lba1      = {16'd0, sd_lba_reg};
    assign sd_rd0       = !cur_drv ? sd_rd_reg : 1'b0;
    assign sd_rd1       =  cur_drv ? sd_rd_reg : 1'b0;
    assign sd_wr0       = !cur_drv ? sd_wr_reg : 1'b0;
    assign sd_wr1       =  cur_drv ? sd_wr_reg : 1'b0;
    assign sd_blk_cnt0  = !cur_drv ? sd_blk_cnt : 6'd0;
    assign sd_blk_cnt1  =  cur_drv ? sd_blk_cnt : 6'd0;
    // Direct 1-cycle synchronous M10K registered outputs for SD sector writeback
    assign sd_buff_din0 = track_ram_dout0;
    assign sd_buff_din1 = track_ram_dout1;

    wire scan_win0    = media_present[0] && !scan_failed[0] && !woz_valid[0];
    wire scan_win1    = media_present[1] && !scan_failed[1] && !woz_valid[1];
    wire is_loading   = (state == S_READ_TRACK);
    wire loading_drv0 = is_loading && !cur_drv;
    wire loading_drv1 = is_loading &&  cur_drv;
    wire match0       = (loaded_qtrack[0] == track_id0);
    wire match1       = (loaded_qtrack[1] == track_id1);

    assign disk_mounted0 = media_present[0] && !scan_failed[0];
    assign disk_mounted1 = media_present[1] && !scan_failed[1];

    assign bit_data0 = scan_win0 ? SCAN_FLUX_BYTE : raw_bit_data0;
    assign bit_data1 = scan_win1 ? SCAN_FLUX_BYTE : raw_bit_data1;

    assign bit_count0 = woz_valid[0]
        ? (match0 ? trk_bits_drv[0] : ((loading_drv0 && (trk_bit_count != 32'd0)) ? trk_bit_count : trk_bits_drv[0]))
        : (scan_win0 ? SCAN_BIT_COUNT : 32'd0);
    assign bit_count1 = woz_valid[1]
        ? (match1 ? trk_bits_drv[1] : ((loading_drv1 && (trk_bit_count != 32'd0)) ? trk_bit_count : trk_bits_drv[1]))
        : (scan_win1 ? SCAN_BIT_COUNT : 32'd0);

    assign is_flux_track0 = woz_valid[0] ? (match0 ? trk_flux_drv[0] : (loading_drv0 ? pending_is_flux : trk_flux_drv[0])) : 1'b0;
    assign is_flux_track1 = woz_valid[1] ? (match1 ? trk_flux_drv[1] : (loading_drv1 ? pending_is_flux : trk_flux_drv[1])) : 1'b0;

    assign flux_data_size0 = is_flux_track0 ? bit_count0 : 32'd0;
    assign flux_data_size1 = is_flux_track1 ? bit_count1 : 32'd0;

    assign disk_write_protected0 = woz_valid[0] && write_blk0;
    assign disk_write_protected1 = woz_valid[1] && write_blk1;
    assign optimal_bit_timing0   = woz_valid[0] ? opt_timing[0] : 8'd0;
    assign optimal_bit_timing1   = woz_valid[1] ? opt_timing[1] : 8'd0;

    //=========================================================================
    // Helper Signals for Active Drive, Arbitration & WOZ Parsing
    //=========================================================================
    wire        sd_ack         = cur_drv ? sd_ack1 : sd_ack0;
    wire [6:0]  cur_phys_track = cur_drv ? track_id1[7:1] : track_id0[7:1];
    wire        need_flux    = (info_version >= 8'd3) && (info_flux_block != 16'd0);
    wire        parser_done  = have_info && have_tmap && have_trks && (!need_flux || cur_have_flux);
    wire [5:0]  rd_chunk     = {1'b0, rd_last_blk} + 6'd1;
    wire [5:0]  rd_blk_index = blocks_processed + {1'b0, sd_buff_blk};

    wire        need_load0   = woz_valid[0] && track_in_map0 && !match0 && (settle_cnt[0] >= SETTLE_525);
    wire        need_load1   = woz_valid[1] && track_in_map1 && !match1 && (settle_cnt[1] >= SETTLE_525);
    wire        img_nz       = (img_size != 64'd0);

    wire        in_mounted   [0:1];
    wire [7:0]  in_track_id  [0:1];
    wire        in_active    [0:1];
    assign in_mounted[0]  = img_mounted0;
    assign in_mounted[1]  = img_mounted1;
    assign in_track_id[0] = track_id0;
    assign in_track_id[1] = track_id1;
    assign in_active[0]   = active0;
    assign in_active[1]   = active1;

    wire unused_ok = &{1'b0, meta_unused_qa, v1_save_mapped[15:14]};

    //=========================================================================
    // Main Controller FSM & SD DMA Engine (Continuous CLK_14M)
    //=========================================================================
    always @(posedge clk) begin : ctrl_blk
        integer d;
        reg     pick_valid;
        reg     pick_drv;
        reg [1:0] pick_op; // 0: mount/remount scan, 1: dirty flush, 2: track seek/load

        mounted_d[0]  <= img_mounted0;
        mounted_d[1]  <= img_mounted1;
        mounted_d2[0] <= mounted_d[0];
        mounted_d2[1] <= mounted_d[1];
        reset_d       <= reset;
        old_ack       <= sd_ack;

        // Latch mount / hot-swap / unmount events on continuous CLK_14M even during reset
        // Supports both 1-cycle hps_io img_mounted pulses and held disk_mount levels.
        for (d = 0; d < 2; d = d + 1) begin
            if (!mounted_d[d] && in_mounted[d]) begin
                media_present[d] <= img_nz;
                if (img_nz) begin
                    pending_ro[d]    <= img_readonly;
                    mount_pending[d] <= 1'b1;
                end else begin
                    mount_pending[d] <= 1'b0;
                    flush_pending[d] <= 1'b0;
                    woz_valid[d]     <= 1'b0;
                    scan_failed[d]   <= 1'b0;
                    track_dirty[d]   <= 1'b0;
                    loaded_qtrack[d] <= 8'hFF;
                    trk_bits_drv[d]  <= 32'd0;
                    trk_flux_drv[d]  <= 1'b0;
                    trk_bcnt_drv[d]  <= 6'd0;
                end
            end else if (mounted_d2[d] && mounted_d[d] && !in_mounted[d] && !img_nz) begin
                media_present[d] <= 1'b0;
                mount_pending[d] <= 1'b0;
                flush_pending[d] <= 1'b0;
                woz_valid[d]     <= 1'b0;
                scan_failed[d]   <= 1'b0;
                track_dirty[d]   <= 1'b0;
                loaded_qtrack[d] <= 8'hFF;
                trk_bits_drv[d]  <= 32'd0;
                trk_flux_drv[d]  <= 1'b0;
                trk_bcnt_drv[d]  <= 6'd0;
            end
        end

        if (!old_ack && sd_ack && (request_issued || sd_rd_reg || sd_wr_reg)) begin
            transfer_active <= 1'b1;
            request_issued  <= 1'b0;
        end
        if (old_ack && !sd_ack)
            transfer_active <= 1'b0;
        if ((sd_rd_reg || sd_wr_reg) && !sd_ack && !transfer_active && !request_issued)
            request_issued <= 1'b1;

        if (reset) begin
            state                <= S_IDLE;
            lu_state             <= LU_START;
            lu_byte_idx          <= 3'd0;
            cur_drv              <= 1'b0;
            sd_rd_reg            <= 1'b0;
            sd_wr_reg            <= 1'b0;
            old_ack              <= 1'b0;
            transfer_active      <= 1'b0;
            request_issued       <= 1'b0;
            dirty_flush_timer    <= 24'd0;
            meta_we              <= 1'b0;
            track_load_we        <= 1'b0;
            track_load_complete0 <= 1'b0;
            track_load_complete1 <= 1'b0;
            save_is_flush        <= 1'b0;
            for (d = 0; d < 2; d = d + 1) begin
                mount_pending[d] <= 1'b0;
                flush_pending[d] <= 1'b0;
                woz_valid[d]     <= 1'b0;
                scan_failed[d]   <= 1'b0;
                is_woz_v1[d]     <= 1'b0;
                wp[d]            <= 1'b0;
                have_flux[d]     <= 1'b0;
                opt_timing[d]    <= 8'd0;
                trks_base_blk[d] <= 16'd0;
                trks_byte_off[d] <= 9'd0;
                loaded_qtrack[d] <= 8'hFF;
                trk_bits_drv[d]  <= 32'd0;
                trk_flux_drv[d]  <= 1'b0;
                trk_sblk_drv[d]  <= 16'd0;
                trk_bcnt_drv[d]  <= 6'd0;
                track_dirty[d]   <= 1'b0;
                last_phys_trk[d] <= 7'h7F;
                settle_cnt[d]    <= 16'd0;
                prev_active[d]   <= 1'b0;
            end
        end else begin
            meta_we              <= 1'b0;
            track_load_we        <= 1'b0;
            track_load_complete0 <= 1'b0;
            track_load_complete1 <= 1'b0;
            sd_rd_reg            <= 1'b0;
            sd_wr_reg            <= 1'b0;

            // Re-trigger header scan on exit from cold DD_RESET for still-present disks
            if (reset_d) begin
                for (d = 0; d < 2; d = d + 1) begin
                    if (media_present[d])
                        mount_pending[d] <= 1'b1;
                end
            end

            // Track dirty flags, motor-off flush triggers, and head-settle timers for both drives
            if (mapped_we0 && (trk_bcnt_drv[0] != 6'd0))
                track_dirty[0] <= 1'b1;
            if (mapped_we1 && (trk_bcnt_drv[1] != 6'd0))
                track_dirty[1] <= 1'b1;

            if (mapped_we0 || mapped_we1) begin
                dirty_flush_timer <= DIRTY_FLUSH_DELAY;
            end else if (disk_ce && (dirty_flush_timer != 24'd0)) begin
                dirty_flush_timer <= dirty_flush_timer - 24'd1;
                if (dirty_flush_timer == 24'd1) begin
                    if (track_dirty[0] && woz_valid[0]) flush_pending[0] <= 1'b1;
                    if (track_dirty[1] && woz_valid[1]) flush_pending[1] <= 1'b1;
                end
            end

            for (d = 0; d < 2; d = d + 1) begin
                prev_active[d] <= in_active[d];
                if (prev_active[d] && !in_active[d] && track_dirty[d] && woz_valid[d])
                    flush_pending[d] <= 1'b1;

                if (in_track_id[d][7:1] != last_phys_trk[d]) begin
                    last_phys_trk[d] <= in_track_id[d][7:1];
                    settle_cnt[d]    <= 16'd0;
                end else if (disk_ce && (settle_cnt[d] < SETTLE_525)) begin
                    settle_cnt[d] <= settle_cnt[d] + 16'd1;
                end
            end

            case (state)
                //-------------------------------------------------------------
                // S_IDLE: Arbitrate mounts, dirty flushes, and track seeks
                //-------------------------------------------------------------
                S_IDLE: begin
                    pick_valid = 1'b0;
                    pick_drv   = 1'b0;
                    pick_op    = 2'd0;

                    if (mount_pending[0]) begin
                        pick_valid = 1'b1; pick_drv = 1'b0; pick_op = 2'd0;
                    end else if (mount_pending[1]) begin
                        pick_valid = 1'b1; pick_drv = 1'b1; pick_op = 2'd0;
                    end else if (flush_pending[0]) begin
                        pick_valid = 1'b1; pick_drv = 1'b0; pick_op = 2'd1;
                    end else if (flush_pending[1]) begin
                        pick_valid = 1'b1; pick_drv = 1'b1; pick_op = 2'd1;
                    end else if (prefer_drv1 && need_load1) begin
                        pick_valid = 1'b1; pick_drv = 1'b1; pick_op = 2'd2;
                    end else if (need_load0) begin
                        pick_valid = 1'b1; pick_drv = 1'b0; pick_op = 2'd2;
                    end else if (need_load1) begin
                        pick_valid = 1'b1; pick_drv = 1'b1; pick_op = 2'd2;
                    end

                    if (pick_valid) begin
                        cur_drv         <= pick_drv;
                        old_ack         <= pick_drv ? sd_ack1 : sd_ack0;
                        transfer_active <= 1'b0;
                        request_issued  <= 1'b0;

                        if (pick_op == 2'd0) begin
                            // Flush any dirty track on this drive before re-mounting
                            if (track_dirty[pick_drv] && woz_valid[pick_drv] && (trk_bcnt_drv[pick_drv] != 6'd0)) begin
                                flush_pending[pick_drv] <= 1'b0;
                                save_is_flush           <= 1'b1;
                                sd_lba_reg              <= trk_sblk_drv[pick_drv];
                                trk_block_count         <= trk_bcnt_drv[pick_drv];
                                blocks_processed        <= 6'd0;
                                state                   <= S_SAVE_TRACK;
                                if (!(pick_drv ? sd_ack1 : sd_ack0)) sd_wr_reg <= 1'b1;
                            end else begin
                                mount_pending[pick_drv] <= 1'b0;
                                flush_pending[pick_drv] <= 1'b0;
                                latched_ro[pick_drv]    <= pending_ro[pick_drv];
                                woz_valid[pick_drv]     <= 1'b0;
                                scan_failed[pick_drv]   <= 1'b0;
                                is_woz_v1[pick_drv]     <= 1'b0;
                                wp[pick_drv]            <= 1'b0;
                                have_flux[pick_drv]     <= 1'b0;
                                opt_timing[pick_drv]    <= 8'd0;
                                trks_base_blk[pick_drv] <= 16'd0;
                                trks_byte_off[pick_drv] <= 9'd0;
                                loaded_qtrack[pick_drv] <= 8'hFF;
                                trk_bits_drv[pick_drv]  <= 32'd0;
                                trk_flux_drv[pick_drv]  <= 1'b0;
                                trk_sblk_drv[pick_drv]  <= 16'd0;
                                trk_bcnt_drv[pick_drv]  <= 6'd0;
                                track_dirty[pick_drv]   <= 1'b0;
                                have_info               <= 1'b0;
                                have_tmap               <= 1'b0;
                                have_trks               <= 1'b0;
                                cur_have_flux           <= 1'b0;
                                info_version            <= 8'd0;
                                info_flux_block         <= 16'd0;
                                hdr_pos                 <= 4'd0;
                                chunk_hdr_pos           <= 3'd0;
                                chunk_id                <= 32'd0;
                                chunk_size_acc          <= 32'd0;
                                chunk_left              <= 32'd0;
                                chunk_index             <= 32'd0;
                                state                   <= S_DETECT;
                            end
                        end else if (pick_op == 2'd1) begin
                            flush_pending[pick_drv] <= 1'b0;
                            if (track_dirty[pick_drv] && woz_valid[pick_drv] && (trk_bcnt_drv[pick_drv] != 6'd0)) begin
                                save_is_flush    <= 1'b1;
                                sd_lba_reg       <= trk_sblk_drv[pick_drv];
                                trk_block_count  <= trk_bcnt_drv[pick_drv];
                                blocks_processed <= 6'd0;
                                state            <= S_SAVE_TRACK;
                                if (!(pick_drv ? sd_ack1 : sd_ack0)) sd_wr_reg <= 1'b1;
                            end
                        end else begin
                            pending_track_id        <= in_track_id[pick_drv];
                            flush_pending[pick_drv] <= 1'b0;
                            if (track_dirty[pick_drv] && (trk_bcnt_drv[pick_drv] != 6'd0)) begin
                                save_is_flush    <= 1'b0;
                                sd_lba_reg       <= trk_sblk_drv[pick_drv];
                                trk_block_count  <= trk_bcnt_drv[pick_drv];
                                blocks_processed <= 6'd0;
                                state            <= S_SAVE_TRACK;
                                if (!(pick_drv ? sd_ack1 : sd_ack0)) sd_wr_reg <= 1'b1;
                            end else begin
                                lu_state <= LU_START;
                                state    <= S_SEEK_LOOKUP;
                            end
                        end
                    end
                end

                //-------------------------------------------------------------
                // S_DETECT -> S_SCAN_WOZ: Stream WOZ1 / WOZ2 / WOZ3 chunks
                //-------------------------------------------------------------
                S_DETECT: begin
                    if (!media_present[cur_drv]) begin
                        state <= S_IDLE;
                    end else begin
                        state             <= S_SCAN_WOZ;
                        sd_lba_reg        <= 16'd0;
                        scan_blocks       <= 16'd0;
                        scan_skip_target  <= 16'd0;
                        scan_skip_active  <= 1'b0;
                        scan_skip_discard <= 1'b0;
                        if (!sd_ack) sd_rd_reg <= 1'b1;
                    end
                end

                S_SCAN_WOZ: begin
                    if (!media_present[cur_drv]) begin
                        if (!sd_ack) state <= S_IDLE;
                    end else begin
                        if (!sd_ack && !(old_ack && transfer_active))
                            sd_rd_reg <= 1'b1;

                        if (scan_skip_active) begin
                            sd_lba_reg        <= scan_skip_target - 16'd1;
                            scan_blocks       <= scan_skip_target - 16'd1;
                            scan_skip_active  <= 1'b0;
                            scan_skip_discard <= 1'b1;
                            chunk_id          <= 32'd0;
                            chunk_hdr_pos     <= 3'd0;
                            chunk_size_acc    <= 32'd0;
                            chunk_left        <= 32'd0;
                            chunk_index       <= 32'd0;
                        end else if (old_ack && !sd_ack && transfer_active) begin
                            scan_blocks       <= scan_blocks + 16'd1;
                            scan_skip_discard <= 1'b0;
                            if (mount_pending[cur_drv]) begin
                                // A new mount arrived mid-scan; return to IDLE to restart
                                state <= S_IDLE;
                            end else if (parser_done) begin
                                woz_valid[cur_drv]     <= 1'b1;
                                have_flux[cur_drv]     <= cur_have_flux;
                                last_phys_trk[cur_drv] <= cur_phys_track;
                                settle_cnt[cur_drv]    <= SETTLE_525;
                                state                  <= S_IDLE;
                            end else if (scan_blocks >= SCAN_BLOCK_LIMIT) begin
                                woz_valid[cur_drv]   <= 1'b0;
                                scan_failed[cur_drv] <= 1'b1;
                                state                <= S_IDLE;
                            end else begin
                                sd_lba_reg <= sd_lba_reg + 16'd1;
                            end
                        end
                    end
                end

                //-------------------------------------------------------------
                // S_SEEK_LOOKUP: Lookup FLUX/TMAP & TRKS in shared 4 KB M10K
                //-------------------------------------------------------------
                S_SEEK_LOOKUP: begin
                    case (lu_state)
                        LU_START: begin
                            pending_is_flux <= 1'b0;
                            if (have_flux[cur_drv]) begin
                                meta_read_addr <= {cur_drv, META_FLUX_BASE + {3'b000, pending_track_id}};
                                lu_state       <= LU_FLUX_WAIT;
                            end else begin
                                meta_read_addr <= {cur_drv, META_TMAP_BASE + {3'b000, pending_track_id}};
                                lu_state       <= LU_TMAP_WAIT;
                            end
                        end

                        LU_FLUX_WAIT: lu_state <= LU_FLUX_CHK;

                        LU_FLUX_CHK: begin
                            if (meta_read_data != 8'hFF) begin
                                pending_is_flux <= 1'b1;
                                meta_read_addr  <= {cur_drv, META_TRKS_BASE + {meta_read_data, 3'b000}};
                                lu_byte_idx     <= 3'd0;
                                lu_state        <= LU_TRK_WAIT;
                            end else begin
                                meta_read_addr <= {cur_drv, META_TMAP_BASE + {3'b000, pending_track_id}};
                                lu_state       <= LU_TMAP_WAIT;
                            end
                        end

                        LU_TMAP_WAIT: lu_state <= LU_TMAP_CHK;

                        LU_TMAP_CHK: begin
                            pending_is_flux <= 1'b0;
                            if (meta_read_data == 8'hFF) begin
                                loaded_qtrack[cur_drv] <= pending_track_id;
                                trk_bits_drv[cur_drv]  <= 32'd0;
                                trk_flux_drv[cur_drv]  <= 1'b0;
                                trk_sblk_drv[cur_drv]  <= 16'd0;
                                trk_bcnt_drv[cur_drv]  <= 6'd0;
                                track_dirty[cur_drv]   <= 1'b0;
                                trk_block_count        <= 6'd0;
                                trk_bit_count          <= 32'd0;
                                state                  <= S_IDLE;
                            end else if (is_woz_v1[cur_drv]) begin
                                trk_start_block <= trks_base_blk[cur_drv]
                                                 + ({8'd0, meta_read_data} << 3)
                                                 + ({8'd0, meta_read_data} << 2)
                                                 + {8'd0, meta_read_data};
                                raw_trk_blk_cnt <= (trks_byte_off[cur_drv] != 9'd0) ? 16'd14 : 16'd13;
                                trk_bit_count   <= 32'd51200;
                                v1_bit_count    <= 16'd0;
                                lu_state        <= LU_LAUNCH;
                            end else begin
                                meta_read_addr <= {cur_drv, META_TRKS_BASE + {meta_read_data, 3'b000}};
                                lu_byte_idx    <= 3'd0;
                                lu_state       <= LU_TRK_WAIT;
                            end
                        end

                        LU_TRK_WAIT: lu_state <= LU_TRK_BYTE;

                        LU_TRK_BYTE: begin
                            case (lu_byte_idx)
                                3'd0: trk_start_block[7:0]  <= meta_read_data;
                                3'd1: trk_start_block[15:8] <= meta_read_data;
                                3'd2: raw_trk_blk_cnt[7:0]  <= meta_read_data;
                                3'd3: raw_trk_blk_cnt[15:8] <= meta_read_data;
                                3'd4: trk_bit_count[7:0]    <= meta_read_data;
                                3'd5: trk_bit_count[15:8]   <= meta_read_data;
                                3'd6: trk_bit_count[23:16]  <= meta_read_data;
                                3'd7: trk_bit_count[31:24]  <= meta_read_data;
                            endcase
                            if (lu_byte_idx == 3'd7) begin
                                lu_state <= LU_LAUNCH;
                            end else begin
                                meta_read_addr <= meta_read_addr + 12'd1;
                                lu_byte_idx    <= lu_byte_idx + 3'd1;
                                lu_state       <= LU_TRK_WAIT;
                            end
                        end

                        LU_LAUNCH: begin
                            if (raw_trk_blk_cnt == 16'd0) begin
                                loaded_qtrack[cur_drv] <= pending_track_id;
                                trk_bits_drv[cur_drv]  <= 32'd0;
                                trk_flux_drv[cur_drv]  <= 1'b0;
                                trk_sblk_drv[cur_drv]  <= 16'd0;
                                trk_bcnt_drv[cur_drv]  <= 6'd0;
                                track_dirty[cur_drv]   <= 1'b0;
                                trk_block_count        <= 6'd0;
                                trk_bit_count          <= 32'd0;
                                state                  <= S_IDLE;
                            end else begin
                                // Clamp track buffer footprint to 16 KB (32 blocks = 131,072 bits)
                                trk_block_count <= (raw_trk_blk_cnt > 16'd32) ? 6'd32 : raw_trk_blk_cnt[5:0];
                                if (pending_is_flux) begin
                                    if (trk_bit_count > 32'd16384)
                                        trk_bit_count <= 32'd16384;
                                end else begin
                                    if (trk_bit_count > 32'd131072)
                                        trk_bit_count <= 32'd131072;
                                end
                                sd_lba_reg       <= trk_start_block;
                                blocks_processed <= 6'd0;
                                rd_last_blk      <= 5'd0;
                                old_ack          <= sd_ack;
                                transfer_active  <= 1'b0;
                                request_issued   <= 1'b0;
                                state            <= S_READ_TRACK;
                                if (!sd_ack) sd_rd_reg <= 1'b1;
                            end
                        end
                    endcase
                end

                //-------------------------------------------------------------
                // S_READ_TRACK: Multi-block SD -> 16 KB M10K DMA
                //-------------------------------------------------------------
                S_READ_TRACK: begin
                    if (!media_present[cur_drv]) begin
                        if (!sd_ack) state <= S_IDLE;
                    end else begin
                        if (!sd_ack && !(old_ack && transfer_active))
                            sd_rd_reg <= 1'b1;

                        if (old_ack && !sd_ack && transfer_active) begin
                            blocks_processed <= blocks_processed + rd_chunk;
                            if (mount_pending[cur_drv]) begin
                                state <= S_IDLE;
                            end else if ((blocks_processed + rd_chunk) >= trk_block_count) begin
                                loaded_qtrack[cur_drv] <= pending_track_id;
                                trk_bits_drv[cur_drv]  <= is_woz_v1[cur_drv] ? {16'd0, v1_bit_count} : trk_bit_count;
                                trk_flux_drv[cur_drv]  <= pending_is_flux;
                                trk_sblk_drv[cur_drv]  <= trk_start_block;
                                trk_bcnt_drv[cur_drv]  <= trk_block_count;
                                track_dirty[cur_drv]   <= 1'b0;
                                if (cur_drv)
                                    track_load_complete1 <= 1'b1;
                                else
                                    track_load_complete0 <= 1'b1;
                                state <= S_IDLE;
                            end else begin
                                sd_lba_reg  <= sd_lba_reg + {10'd0, rd_chunk};
                                rd_last_blk <= 5'd0;
                            end
                        end
                    end
                end

                //-------------------------------------------------------------
                // S_SAVE_TRACK: Single-block 16 KB M10K -> SD Writeback
                //-------------------------------------------------------------
                S_SAVE_TRACK: begin
                    if (!sd_ack && !(old_ack && transfer_active))
                        sd_wr_reg <= 1'b1;

                    if (old_ack && !sd_ack && transfer_active) begin
                        blocks_processed <= blocks_processed + 6'd1;
                        if ((blocks_processed + 6'd1) >= trk_block_count) begin
                            track_dirty[cur_drv] <= 1'b0;
                            if (save_is_flush || mount_pending[cur_drv] || !media_present[cur_drv]) begin
                                save_is_flush <= 1'b0;
                                state         <= S_IDLE;
                            end else begin
                                lu_state <= LU_START;
                                state    <= S_SEEK_LOOKUP;
                            end
                        end else begin
                            sd_lba_reg <= sd_lba_reg + 16'd1;
                        end
                    end
                end

                default: state <= S_IDLE;
            endcase

            //-----------------------------------------------------------------
            // Streaming SD -> BRAM Write Path (Header Scan & Track Load)
            //-----------------------------------------------------------------
            if (sd_ack && sd_buff_wr && (transfer_active || (!old_ack && sd_ack))) begin
                if ((state == S_SCAN_WOZ) && !scan_skip_discard && !scan_skip_active) begin
                    if (hdr_pos < 4'd12) begin
                        if (hdr_pos == 4'd3)
                            is_woz_v1[cur_drv] <= (sd_buff_dout == "1");
                        hdr_pos <= hdr_pos + 4'd1;
                    end else if (chunk_left == 32'd0) begin
                        if (chunk_hdr_pos < 3'd4) begin
                            chunk_id      <= {chunk_id[23:0], sd_buff_dout};
                            chunk_hdr_pos <= chunk_hdr_pos + 3'd1;
                        end else begin
                            chunk_size_acc <= chunk_size_acc | ({24'd0, sd_buff_dout} << ((chunk_hdr_pos - 3'd4) * 8));
                            chunk_hdr_pos  <= chunk_hdr_pos + 3'd1;
                            if (chunk_hdr_pos == 3'd7) begin
                                chunk_left     <= chunk_size_acc | ({24'd0, sd_buff_dout} << 24);
                                chunk_index    <= 32'd0;
                                chunk_hdr_pos  <= 3'd0;
                                chunk_size_acc <= 32'd0;
                            end
                        end
                    end else begin
                        if (chunk_id == "INFO") begin
                            if (chunk_index == 32'd0) begin
                                info_version       <= sd_buff_dout;
                                have_info          <= 1'b1;
                                is_woz_v1[cur_drv] <= (sd_buff_dout == 8'd1);
                            end
                            if (chunk_index == 32'd2)  wp[cur_drv]         <= (sd_buff_dout != 8'd0);
                            if (chunk_index == 32'd39) opt_timing[cur_drv] <= sd_buff_dout;
                            if (chunk_index == 32'd46) info_flux_block[7:0]  <= sd_buff_dout;
                            if (chunk_index == 32'd47) info_flux_block[15:8] <= sd_buff_dout;
                        end else if (chunk_id == "FLUX") begin
                            if (chunk_index < 32'd160) begin
                                meta_addr <= {cur_drv, META_FLUX_BASE + chunk_index[10:0]};
                                meta_din  <= sd_buff_dout;
                                meta_we   <= 1'b1;
                                if (chunk_index == 32'd159)
                                    cur_have_flux <= 1'b1;
                            end
                        end else if (chunk_id == "TMAP") begin
                            if (chunk_index < 32'd160) begin
                                meta_addr <= {cur_drv, META_TMAP_BASE + chunk_index[10:0]};
                                meta_din  <= sd_buff_dout;
                                meta_we   <= 1'b1;
                                if (chunk_index == 32'd159)
                                    have_tmap <= 1'b1;
                            end
                        end else if (chunk_id == "TRKS") begin
                            if (is_woz_v1[cur_drv]) begin
                                if (chunk_index == 32'd0) begin
                                    trks_base_blk[cur_drv] <= scan_blocks;
                                    trks_byte_off[cur_drv] <= sd_buff_addr;
                                    have_trks              <= 1'b1;
                                end
                            end else if (chunk_index < 32'd1280) begin
                                meta_addr <= {cur_drv, META_TRKS_BASE + chunk_index[10:0]};
                                meta_din  <= sd_buff_dout;
                                meta_we   <= 1'b1;
                                if (chunk_index == 32'd1279)
                                    have_trks <= 1'b1;
                            end
                        end

                        chunk_index <= chunk_index + 32'd1;
                        chunk_left  <= chunk_left - 32'd1;

                        if ((chunk_id == "TRKS") && (chunk_index == 32'd1280) &&
                            (chunk_left > 32'd512) && need_flux && !scan_skip_active) begin
                            scan_skip_target <= 16'd3 + chunk_left[24:9];
                            scan_skip_active <= 1'b1;
                        end

                        if (chunk_left == 32'd1) begin
                            chunk_id       <= 32'd0;
                            chunk_hdr_pos  <= 3'd0;
                            chunk_size_acc <= 32'd0;
                        end
                    end
                end else if (state == S_READ_TRACK) begin
                    rd_last_blk <= sd_buff_blk;
                    if (is_woz_v1[cur_drv]) begin
                        // Stash WOZ1 block prefix [0..trks_byte_off-1] at [6656..6656+off-1]
                        // and suffix [off+6656..7167] at [off+6656..7167] so 14-block saves
                        // preserve the WOZ1 header/TMAP and neighboring tracks untouched.
                        reg [15:0] v1_raw_addr;
                        reg [15:0] v1_trk_byte;
                        v1_raw_addr = {1'b0, rd_blk_index, sd_buff_addr};
                        v1_trk_byte = v1_raw_addr - v1_off_cur;

                        if (v1_raw_addr < v1_off_cur) begin
                            track_load_addr <= 14'd6656 + v1_raw_addr[13:0];
                            track_load_data <= sd_buff_dout;
                            track_load_we   <= 1'b1;
                        end else if (v1_trk_byte < 16'd6656) begin
                            track_load_addr <= v1_trk_byte[13:0];
                            track_load_data <= sd_buff_dout;
                            track_load_we   <= 1'b1;
                        end else if (v1_raw_addr < 16'd7168) begin
                            track_load_addr <= v1_raw_addr[13:0];
                            track_load_data <= sd_buff_dout;
                            track_load_we   <= 1'b1;
                        end

                        if (v1_raw_addr == (v1_off_cur + 16'd6648))
                            v1_bit_count[7:0] <= sd_buff_dout;
                        if (v1_raw_addr == (v1_off_cur + 16'd6649))
                            v1_bit_count[15:8] <= sd_buff_dout;
                    end else if (rd_blk_index < 6'd32) begin
                        track_load_addr <= {rd_blk_index[4:0], sd_buff_addr};
                        track_load_data <= sd_buff_dout;
                        track_load_we   <= 1'b1;
                    end
                end
            end
        end
    end

endmodule
