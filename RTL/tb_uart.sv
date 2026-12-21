`timescale 1ns/1ps
module tb_uart;
  logic        pclk = 0, presetn = 0, psel = 0, penable = 0, pwrite = 0;
  logic [7:0]  paddr = 0;
  logic [31:0] pwdata = 0, prdata;
  logic        pready, pslverr, irq;
  logic        rx_pin = 1;
  wire         tx_pin;

  uart_top dut (.pclk(pclk), .presetn(presetn), .psel(psel), .penable(penable),
                .pwrite(pwrite), .paddr(paddr), .pwdata(pwdata), .prdata(prdata),
                .pready(pready), .pslverr(pslverr), .irq(irq),
                .rx(rx_pin), .tx(tx_pin));

  always #5 pclk = ~pclk;

  localparam int DIV    = 2;
  localparam int BIT_NS = DIV * 16 * 10;          // one UART bit time in ns

  task apb_write(input [7:0] addr, input [31:0] data);
    @(posedge pclk); psel <= 1; pwrite <= 1; paddr <= addr; pwdata <= data; penable <= 0;
    @(posedge pclk); penable <= 1;
    @(posedge pclk); psel <= 0; penable <= 0;
  endtask

  task apb_read(input [7:0] addr, output [31:0] data);
    @(posedge pclk); psel <= 1; pwrite <= 0; paddr <= addr; penable <= 0;
    @(posedge pclk); penable <= 1;
    @(posedge pclk); data = prdata; psel <= 0; penable <= 0;
  endtask

  logic [31:0] rd;
  int errors = 0;
  int tid    = 0;

  task check(input [31:0] got, input [31:0] exp);
    tid++;
    if (got !== exp) begin errors++; $display("FAIL check %0d: got %h exp %h", tid, got, exp); end
    else $display("PASS check %0d: %h", tid, got);
  endtask

  // {loopback, stop2, parity_odd, parity_en, bits_code}
  task cfg(input [1:0] bits_code, input par_en, input par_odd, input stop2, input loop);
    apb_write(8'h10, {26'b0, loop, stop2, par_odd, par_en, bits_code});
  endtask

  task send_recv(input [7:0] d, input [7:0] e);
    apb_write(8'h00, {24'b0, d});
    do apb_read(8'h08, rd); while (rd[3]);          // wait until RX FIFO not empty
    apb_read(8'h04, rd);
    check({24'b0, rd[7:0]}, {24'b0, e});
  endtask

  // Drive a serial frame into the rx pin (for error injection)
  task drive_frame(input [7:0] d, input integer nb, input par_en, input par_odd,
                   input bad_par, input bad_stop);
    integer k;
    logic   p;
    begin
      p = ^(d & (8'hFF >> (8 - nb)));
      if (par_odd) p = ~p;
      if (bad_par) p = ~p;
      rx_pin = 0; #(BIT_NS);
      for (k = 0; k < nb; k++) begin rx_pin = d[k]; #(BIT_NS); end
      if (par_en) begin rx_pin = p; #(BIT_NS); end
      rx_pin = bad_stop ? 1'b0 : 1'b1; #(BIT_NS);
      rx_pin = 1; #(BIT_NS);
    end
  endtask

  initial begin
    $dumpfile("dump.vcd"); $dumpvars(0, tb_uart);
    repeat (5) @(posedge pclk); presetn = 1; repeat (2) @(posedge pclk);
    apb_write(8'h0C, DIV);

    // 1) 8N1 loopback
    $display("--- 8N1 loopback");
    cfg(2'd3, 0, 0, 0, 1);
    send_recv(8'hA5, 8'hA5);

    // 2) 7E1 loopback (data masked to 7 bits)
    $display("--- 7E1 loopback");
    cfg(2'd2, 1, 0, 0, 1);
    send_recv(8'h55, 8'h55);
    send_recv(8'hFF, 8'h7F);

    // 3) 5O2 loopback (data masked to 5 bits, 2 stop bits)
    $display("--- 5O2 loopback");
    cfg(2'd0, 1, 1, 1, 1);
    send_recv(8'hFF, 8'h1F);
    send_recv(8'hA3, 8'h03);

    // 4) 8O1 loopback
    $display("--- 8O1 loopback");
    cfg(2'd3, 1, 1, 0, 1);
    send_recv(8'h3C, 8'h3C);

    // 5) Error injection from the serial pin (8E1, loopback off)
    $display("--- parity / framing error injection");
    cfg(2'd3, 1, 0, 0, 0);
    drive_frame(8'h96, 8, 1, 0, 1, 0);              // bad parity
    apb_read(8'h08, rd);  check({31'b0, rd[4]}, 32'h1);  check({31'b0, rd[5]}, 32'h0);
    apb_read(8'h04, rd);                             // pop the byte
    apb_write(8'h08, 32'h70);                        // clear error flags
    drive_frame(8'h96, 8, 1, 0, 0, 1);              // bad stop bit
    apb_read(8'h08, rd);  check({31'b0, rd[5]}, 32'h1);  check({31'b0, rd[4]}, 32'h0);
    apb_read(8'h04, rd);
    apb_write(8'h08, 32'h70);

    // 6) Overrun: send 17 bytes, never read
    $display("--- overrun");
    cfg(2'd3, 0, 0, 0, 1);
    for (int i = 0; i < 16; i++) apb_write(8'h00, i);
    do apb_read(8'h08, rd); while (!rd[2]);          // wait until RX FIFO full
    apb_write(8'h00, 32'hEE);                        // 17th byte
    repeat (600) @(posedge pclk);
    apb_read(8'h08, rd);  check({31'b0, rd[6]}, 32'h1);
    for (int i = 0; i < 16; i++) begin
      apb_read(8'h04, rd);
      if (i == 0 || i == 15) check({24'b0, rd[7:0]}, i);
    end
    apb_read(8'h08, rd);  check({31'b0, rd[3]}, 32'h1);    // RX FIFO empty again
    apb_write(8'h08, 32'h70);

    // 7) Interrupt on RX threshold
    $display("--- interrupt");
    apb_write(8'h14, 32'h2);                         // INT_EN: rx threshold
    apb_write(8'h18, 32'd2);                         // RX_THR = 2
    apb_write(8'h00, 32'h11);
    apb_write(8'h00, 32'h22);
    repeat (1000) @(posedge pclk);
    check({31'b0, irq}, 32'h1);
    apb_read(8'h04, rd); apb_read(8'h04, rd);
    repeat (2) @(posedge pclk);
    check({31'b0, irq}, 32'h0);
    apb_write(8'h14, 32'h0);

    if (errors == 0) $display("ALL TESTS PASSED (%0d checks)", tid);
    else             $display("TESTS FAILED: %0d errors", errors);
    $finish;
  end

  initial begin #5_000_000; $display("TIMEOUT"); $finish; end
endmodule
