`timescale 1ns/1ps

// Run with Icarus and rtl/se30_{flp_loader,flp_encoder,fdhd,flp_sdwriter,flp_dkmux}.v.
// +ar_capture=<file> uses the local 75080-cell Alternate Reality capture.
module tb_se30_flp_moof;
  localparam [23:0] BASE = 24'h800000;
  localparam integer FILE_MAX = 700000;
  reg clk = 0;
  always #5 clk = !clk;
  reg reset_n = 0;
  reg fclk = 0;
  always @(posedge clk) fclk <= !fclk;

  reg mounted = 0;
  reg host_readonly = 0;
  reg [63:0] size = 0;
  wire sd_rd;
  wire [31:0] lba;
  reg sd_ack = 0, sd_wr = 0;
  reg [7:0] sd_word = 0;
  reg [15:0] sd_data = 0;
  wire ld_req, en_req;
  wire [23:0] ld_addr, en_addr;
  wire [15:0] ld_data;
  wire ld_ack, en_ack;
  wire [15:0] en_data;
  wire disk_in, img_ds, img_800k, img_tags, img_mfm, img_hd, readonly, loading;
  wire [22:0] moof_bytes, moof_period;
  wire [13:0] file_blks;
  wire eject, arc_done, save_req, commit, commit_ready, writer_busy;
  wire [23:0] save_addr, writer_addr;
  wire [15:0] save_data, writer_data;
  wire [12:0] save_lba;
  wire writer_req, card_write;
  wire [31:0] card_lba;
  wire save_ack, writer_ack;
  wire [15:0] writer_rdata;
  wire dk_req, dk_we;
  wire [23:0] dk_addr;
  wire [15:0] dk_wdata;
  reg dk_ack = 0;
  reg stall_save = 0;
  reg [15:0] dk_rdata;

  se30_flp_loader loader (
    .clk(clk), .reset_n(reset_n),
    .img_mounted(mounted), .img_size(size), .img_readonly(host_readonly),
    .sd_lba(lba), .sd_rd(sd_rd), .sd_ack(sd_ack),
    .sd_buff_addr(sd_word), .sd_buff_dout(sd_data), .sd_buff_wr(sd_wr),
    .mem_req(ld_req), .mem_addr(ld_addr), .mem_wdata(ld_data), .mem_ack(ld_ack),
    .eject(eject), .mac_reset_n(1'b1), .hdr_addr(6'd0), .file_blks(file_blks),
    .disk_in(disk_in), .img_ds(img_ds), .img_800k(img_800k), .img_tags(img_tags),
    .img_mfm(img_mfm), .img_hd(img_hd), .readonly(readonly), .loading(loading),
    .moof_bytes(moof_bytes), .moof_period(moof_period)
  );

  reg side = 0;
  reg [3:0] ph = 0;
  reg wrreq_n = 1;
  reg wrdata = 0;
  wire [6:0] cyl, buffered_cyl;
  wire valid, track_bit, trk_we, trk_wbit, trk_side, sense;
  wire [17:0] addr, moof_cells, revolution;
  se30_flp_encoder encoder (
    .clk(clk), .reset_n(reset_n), .disk_in(disk_in),
    .img_ds(img_ds), .img_tags(img_tags), .img_800k(img_800k),
    .img_mfm(img_mfm), .img_hd(img_hd), .moof_bytes(moof_bytes),
    .cyl(cyl), .trk_cyl(buffered_cyl), .trk_valid(valid),
    .trk_addr(addr), .trk_side(trk_side), .trk_bit(track_bit), .moof_cells(moof_cells),
    .trk_we(trk_we), .trk_wbit(trk_wbit), .hold(1'b0), .dec_addr(19'd0),
    .arc_done(arc_done), .moof_cancel(mounted || loading || readonly),
    .moof_wr_req(save_req), .moof_wr_addr(save_addr), .moof_wr_data(save_data), .moof_wr_ack(save_ack),
    .moof_commit(commit), .moof_lba(save_lba), .moof_ready(commit_ready),
    .mem_req(en_req), .mem_addr(en_addr), .mem_rdata(en_data), .mem_ack(en_ack)
  );
  se30_fdhd drive (
    .clk(clk), .c16_en(fclk), .reset_n(reset_n),
    .enbl_n(1'b0), .ph(ph), .sel(side), .sense(sense), .disk_in(disk_in), .eject(eject),
    .cyl(cyl), .trk_cyl(buffered_cyl), .trk_valid(valid),
    .trk_addr(addr), .trk_bit(track_bit), .moof_cells(moof_cells), .moof_period(moof_period),
    .hd(img_hd), .wprot(readonly), .wrreq_n(wrreq_n), .wrdata(wrdata),
    .trk_we(trk_we), .trk_wbit(trk_wbit), .trk_side(trk_side), .trk_cells(revolution), .arc_done(arc_done)
  );
  se30_flp_sdwriter writer (
    .clk(clk), .reset_n(reset_n), .img_mounted(mounted), .loading(loading),
    .write_ok(!readonly), .dc42(1'b0), .img_tags(img_tags), .img_800k(img_800k),
    .moof(moof_bytes != 0), .file_blks(file_blks),
    .cm_done(commit), .cm_blk(save_lba), .cm_ready(commit_ready), .flush_req(eject),
    .hdr_data(16'd0), .mem_req(writer_req), .mem_addr(writer_addr), .mem_rdata(writer_rdata),
    .mem_ack(writer_ack), .sd_lba(card_lba), .sd_wr(card_write), .sd_ack(sd_ack),
    .sd_buff_addr(sd_word), .sd_buff_din(writer_data), .busy(writer_busy)
  );
  se30_flp_dkmux dkmux (
    .clk(clk), .reset_n(reset_n),
    .ld0_req(ld_req), .ld0_addr(ld_addr), .ld0_wdata(ld_data), .ld0_ack(ld_ack),
    .en0_req(en_req), .en0_addr(en_addr), .en0_rdata(en_data), .en0_ack(en_ack),
    .de0_req(save_req), .de0_addr(save_addr), .de0_wdata(save_data), .de0_ack(save_ack),
    .wr0_req(writer_req), .wr0_addr(writer_addr), .wr0_rdata(writer_rdata), .wr0_ack(writer_ack),
    .ld1_req(1'b0), .ld1_addr(24'd0), .ld1_wdata(16'd0),
    .en1_req(1'b0), .en1_addr(24'd0),
    .de1_req(1'b0), .de1_addr(24'd0), .de1_wdata(16'd0),
    .wr1_req(1'b0), .wr1_addr(24'd0),
    .dk_req(dk_req), .dk_we(dk_we), .dk_addr(dk_addr), .dk_wdata(dk_wdata),
    .dk_ack(dk_ack), .dk_rdata(dk_rdata)
  );

  reg [7:0] image [0:FILE_MAX-1];
  reg [7:0] expected_image [0:FILE_MAX-1];
  reg [15:0] ram [0:FILE_MAX/2-1];
  integer sector, word_index;
  integer expected_block = -1, recorded = 0, block_writes = 0;
  reg [15:0] card_word;
  always begin
    @(negedge clk);
    if (sd_rd) begin
      sector = lba * 512;
      sd_ack = 1;
      for (word_index = 0; word_index < 256; word_index = word_index + 1) begin
        sd_word = word_index;
        sd_data = {image[sector + 2*word_index + 1], image[sector + 2*word_index]};
        sd_wr = 1;
        @(negedge clk);
      end
      sd_ack = 0;
      sd_wr = 0;
    end else if (card_write) begin
      sector = card_lba * 512;
      if (block_writes == 0 && card_lba != 0) $fatal(1, "track block preceded the CRC update");
      block_writes = block_writes + 1;
      sd_ack = 1;
      for (word_index = 0; word_index < 256; word_index = word_index + 1) begin
        sd_word = word_index;
        @(negedge clk);
        card_word = writer_data;
        if (sector + 2*word_index < size) image[sector + 2*word_index] = card_word[7:0];
        if (sector + 2*word_index + 1 < size) image[sector + 2*word_index + 1] = card_word[15:8];
      end
      sd_ack = 0;
    end
  end
  always @(posedge clk) begin
    dk_ack <= dk_req && !(stall_save && save_req && dk_we);
    if (dk_req && !dk_ack && !(stall_save && save_req && dk_we)) begin
      if (dk_we) ram[dk_addr-BASE] <= dk_wdata;
      else dk_rdata <= ram[dk_addr-BASE];
    end
    if (trk_we) begin
      if (expected_block < 0) $fatal(1, "unexpected cell write");
      expected_image[expected_block*512 + (addr >> 3)][7 - (addr & 7)] = trk_wbit;
      recorded = recorded + 1;
    end
  end

  task mount(input integer length);
    begin
      @(negedge clk);
      size = length;
      mounted = 1;
      @(negedge clk);
      mounted = 0;
      wait (!loading);
      @(negedge clk);
    end
  endtask

  task strobe(input [2:0] command);
    begin
      @(negedge clk); ph = {1'b0, command};
      @(negedge clk); ph = {1'b1, command};
      @(negedge clk); ph = 0;
    end
  endtask

  task check_track(input integer block, input integer count);
    integer transitions, i, cell_pos;
    reg expected;
    begin
      @(negedge clk);
      if (revolution !== count[17:0]) $fatal(1, "expected %0d cells, got %0d", count, revolution);
      // Start near the end so this check does not simulate an entire revolution.
      drive.pos = count - 3;
      wait (addr == count - 2);
      transitions = 0;
      for (i = 0; i < 20; i = i + 1) begin
        cell_pos = addr;
        expected = image[block*512 + (cell_pos >> 3)][7 - (cell_pos & 7)];
        repeat (2) @(posedge clk);
        @(negedge clk);
        if (track_bit !== expected) $fatal(1, "track bit %0d", cell_pos);
        if (sense !== !expected) $fatal(1, "RDDATA pulse at cell %0d", cell_pos);
        wait (addr != cell_pos);
        @(negedge clk);
        if (addr !== ((cell_pos + 1 == count) ? 18'd0 : cell_pos[17:0] + 1'b1))
          $fatal(1, "rotation skipped a cell");
        transitions = transitions + expected;
      end
      if (transitions == 0 || transitions == 20) $fatal(1, "fixture did not exercise both bit values");
    end
  endtask

  task descriptor(input integer index, input integer block, input integer blocks, input integer bits);
    integer offset;
    begin
      offset = 256 + 8*index;
      {image[offset+1], image[offset]} = block[15:0];
      {image[offset+3], image[offset+2]} = blocks[15:0];
      {image[offset+7], image[offset+6], image[offset+5], image[offset+4]} = bits[31:0];
    end
  endtask

  task record_cells(input integer start);
    begin
      @(negedge clk);
      drive.pos = start;
      drive.acc = 0;
      wrreq_n = 0;
      repeat (4) @(negedge clk);
      wrdata = !wrdata;
      repeat (113) @(negedge clk);
      wrdata = !wrdata;
      repeat (146) @(negedge clk);
      wrreq_n = 1;
    end
  endtask

  task write_and_remount(input integer block, input integer count, input integer start,
                         input integer min_writes);
    integer byte_index, changes;
    begin
      for (byte_index = 0; byte_index < length; byte_index = byte_index + 1)
        expected_image[byte_index] = image[byte_index];
      {expected_image[8], expected_image[9], expected_image[10], expected_image[11]} = 0;
      expected_block = block;
      recorded = 0;
      block_writes = 0;
      record_cells(start);
      // Eject while writeback is still in progress.
      side = 0;
      strobe(3'b111);
      @(negedge clk);
      if (disk_in) $fatal(1, "eject did not clear disk-in");
      while (encoder.save_busy || encoder.dirty_blocks != 0 || commit || writer_busy)
        @(negedge clk);
      expected_block = -1;
      if (recorded < 3 || block_writes < min_writes)
        $fatal(1, "recorded %0d cells, saved %0d blocks", recorded, block_writes);
      changes = 0;
      for (byte_index = 0; byte_index < length; byte_index = byte_index + 1) begin
        if (image[byte_index] !== expected_image[byte_index])
          $fatal(1, "writeback byte %0d: got %h expected %h", byte_index, image[byte_index], expected_image[byte_index]);
        if (byte_index >= block*512 && byte_index < block*512 + (count+7)/8 &&
            image[byte_index] != 8'hA5) changes = changes + 1;
      end
      if (changes == 0) $fatal(1, "fixture did not change any track bytes");
      mount(length);
      wait (valid);
      ph = 4;
      $display("saved and remounted %0d cells on type %0d", count, image[21]);
    end
  endtask

  integer i, fd, length, fclks, cell_pos;
  reg [2047:0] path;
  reg use_capture;
  initial begin
    for (i = 0; i < 27136; i = i + 1) image[i] = 0;
    {image[0], image[1], image[2], image[3], image[4], image[5], image[6], image[7]} = 64'h4D4F4F46FF0A0D0A;
    {image[12], image[13], image[14], image[15]} = "INFO";
    {image[80], image[81], image[82], image[83]} = "TMAP";
    {image[248], image[249], image[250], image[251]} = "TRKS";
    image[16] = 60;
    image[20] = 1;
    image[21] = 3;
    image[24] = 8;
    image[84] = 160;
    for (i = 88; i < 248; i = i + 1) image[i] = 8'hFF;
    image[88] = 7;
    image[89] = 2;
    image[90] = 5;
    descriptor(7, 3, 49, 200003);
    descriptor(2, 52, 1, 29);
    descriptor(5, 53, 1, 4097); // larger than its block and outside the file
    for (i = 1536; i < 27136; i = i + 1) image[i] = 8'hA5;
    length = 27136;
    use_capture = $value$plusargs("ar_capture=%s", path);
    if (use_capture) begin
      host_readonly = 1;
      fd = $fopen(path, "rb");
      if (!fd) $fatal(1, "cannot open GCR fixture");
      length = $fread(image, fd);
      $fclose(fd);
    end

    #1 reset_n = 0;
    repeat (3) @(negedge clk);
    reset_n = 1;
    mount(length);
    if (!disk_in || !readonly || moof_bytes !== length[22:0] || img_tags || img_800k)
      $fatal(1, "MOOF geometry or write protection");
    $display("mounted %0d bytes", length);
    wait (valid);
    strobe(3'b010); // motor on
    ph = 4; // RDDATA for the selected side
    if (!use_capture) begin
      if (!img_ds || !img_mfm || !img_hd || moof_period != 156672) $fatal(1, "HD INFO values");
      check_track(3, 200003);
      side = 1;
      @(negedge clk);
      check_track(52, 29);
      side = 0;
      strobe(3'b001); // step inward
      wait (valid && buffered_cyl == 1);
      if (moof_cells !== 0) $fatal(1, "out-of-range descriptor accepted");

      mount(0);
      image[21] = 2;
      image[24] = 16;
      image[90] = 7;
      image[91] = 2;
      descriptor(7, 3, 49, 257);
      mount(length);
      wait (valid && buffered_cyl == 1);
      if (!img_ds || img_mfm || img_hd || readonly || moof_period != 313344) $fatal(1, "GCR INFO values");
      ph = 4;
      check_track(3, 257);
      side = 1;
      @(negedge clk);
      write_and_remount(52, 29, 26, 2); // side 1, across index and into a partial word
      side = 1;
      check_track(52, 29);
      side = 0;
      mount(0);
      image[21] = 1;
      image[8] = 8'hAB;
      image[11] = 8'hCD;
      descriptor(7, 3, 49, 4111);
      mount(length);
      wait (valid);
      write_and_remount(3, 4111, 4093, 3); // across the 512-byte boundary
      check_track(3, 4111);

      // A host unmount can cancel the old image while an SDRAM write is
      // in flight. Let that request retire without queuing an SD write.
      expected_block = 3;
      block_writes = 0;
      stall_save = 1;
      record_cells(0);
      wait (save_req);
      mount(0);
      repeat (4) @(negedge clk);
      stall_save = 0;
      wait (!save_req);
      expected_block = -1;
      if (writer_busy || block_writes != 0) $fatal(1, "host unmount queued a write");

      host_readonly = 1;
      mount(length);
      wait (valid);
      if (!readonly) $fatal(1, "host read-only ignored");
      wrreq_n = 0;
      repeat (128) @(negedge clk);
      wrreq_n = 1;
      mount(0);
      host_readonly = 0;
      image[22] = 1;
      mount(length);
      wait (valid);
      if (!readonly) $fatal(1, "INFO write protection ignored");
    end else begin
      if (img_ds || img_mfm || img_hd || moof_period != 313344) $fatal(1, "GCR INFO values");
      check_track(3, 75080);
      cell_pos = addr;
      fclks = 0;
      while (addr == cell_pos) begin
        @(negedge clk);
        if (fclk) fclks = fclks + 1;
      end
      if (fclks < 30 || fclks > 32) $fatal(1, "GCR cell timing: %0d FCLKs", fclks);
      side = 1;
      @(negedge clk);
      if (moof_cells !== 0) $fatal(1, "unmapped side");
    end
    wrreq_n = 0;
    repeat (128) @(negedge clk);
    mount(0);
    if (disk_in || moof_bytes != 0 || moof_period != 0) $fatal(1, "unmount left MOOF metadata");
    image[21] = 4; // Twiggy
    mount(length);
    if (disk_in || moof_bytes != 0) $fatal(1, "unsupported disk type mounted");
    mount(4194305);
    if (disk_in || sd_rd) $fatal(1, "oversize image loaded");
    $display("==== PASS: MOOF loader, track buffer and drive");
    $finish;
  end
  initial #50000000 $fatal(1, "MOOF test timed out");
endmodule
