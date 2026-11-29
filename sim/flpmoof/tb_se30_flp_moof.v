`timescale 1ns/1ps

// Run with Icarus and rtl/se30_{flp_loader,flp_encoder,fdhd}.v.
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
  reg [63:0] size = 0;
  wire sd_rd;
  wire [31:0] lba;
  reg sd_ack = 0, sd_wr = 0;
  reg [7:0] sd_word = 0;
  reg [15:0] sd_data = 0;
  wire ld_req, en_req;
  wire [23:0] ld_addr, en_addr;
  wire [15:0] ld_data;
  reg ld_ack = 0, en_ack = 0;
  reg [15:0] en_data;
  wire disk_in, img_ds, img_800k, img_tags, img_mfm, img_hd, readonly, loading;
  wire [22:0] moof_bytes, moof_period;

  se30_flp_loader loader (
    .clk(clk), .reset_n(reset_n),
    .img_mounted(mounted), .img_size(size), .img_readonly(1'b0),
    .sd_lba(lba), .sd_rd(sd_rd), .sd_ack(sd_ack),
    .sd_buff_addr(sd_word), .sd_buff_dout(sd_data), .sd_buff_wr(sd_wr),
    .mem_req(ld_req), .mem_addr(ld_addr), .mem_wdata(ld_data), .mem_ack(ld_ack),
    .eject(1'b0), .mac_reset_n(1'b1), .hdr_addr(6'd0),
    .disk_in(disk_in), .img_ds(img_ds), .img_800k(img_800k), .img_tags(img_tags),
    .img_mfm(img_mfm), .img_hd(img_hd), .readonly(readonly), .loading(loading),
    .moof_bytes(moof_bytes), .moof_period(moof_period)
  );

  reg side = 0;
  reg [3:0] ph = 0;
  reg wrreq_n = 1;
  wire [6:0] cyl, buffered_cyl;
  wire valid, track_bit, trk_we, trk_wbit, sense;
  wire [17:0] addr, moof_cells, revolution;
  se30_flp_encoder encoder (
    .clk(clk), .reset_n(reset_n), .disk_in(disk_in),
    .img_ds(img_ds), .img_tags(img_tags), .img_800k(img_800k),
    .img_mfm(img_mfm), .img_hd(img_hd), .moof_bytes(moof_bytes),
    .cyl(cyl), .trk_cyl(buffered_cyl), .trk_valid(valid),
    .trk_addr(addr), .trk_side(side), .trk_bit(track_bit), .moof_cells(moof_cells),
    .trk_we(trk_we), .trk_wbit(trk_wbit), .hold(1'b0), .dec_addr(19'd0),
    .mem_req(en_req), .mem_addr(en_addr), .mem_rdata(en_data), .mem_ack(en_ack)
  );
  se30_fdhd drive (
    .clk(clk), .c16_en(fclk), .reset_n(reset_n),
    .enbl_n(1'b0), .ph(ph), .sel(side), .sense(sense), .disk_in(disk_in),
    .cyl(cyl), .trk_cyl(buffered_cyl), .trk_valid(valid),
    .trk_addr(addr), .trk_bit(track_bit), .moof_cells(moof_cells), .moof_period(moof_period),
    .hd(img_hd), .wprot(readonly), .wrreq_n(wrreq_n), .wrdata(1'b0),
    .trk_we(trk_we), .trk_wbit(trk_wbit), .trk_cells(revolution)
  );

  reg [7:0] image [0:FILE_MAX-1];
  reg [15:0] ram [0:FILE_MAX/2-1];
  integer sector, word_index;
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
    end
  end
  always @(posedge clk) begin
    ld_ack <= ld_req;
    en_ack <= en_req;
    if (ld_req && !ld_ack) ram[ld_addr-BASE] <= ld_data;
    if (en_req && !en_ack) en_data <= ram[en_addr-BASE];
    if (trk_we) $fatal(1, "write to a MOOF track");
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
      if (!img_ds || img_mfm || img_hd || moof_period != 313344) $fatal(1, "GCR INFO values");
      ph = 4;
      check_track(3, 257);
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
